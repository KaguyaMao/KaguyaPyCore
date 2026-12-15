#pragma once

#include "inertia_snapshot.h"
#include "material_span_hull.h"
#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "BulletDynamics/Dynamics/btRigidBody.h"
#include "BulletCollision/CollisionShapes/btConvexHullShape.h"
#include "internal_face_contacts.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <optional>
#include <vector>

#include <unordered_map>

namespace material_surface {

// A detached geometry prediction at one fixed-step endpoint. The current
// solve still owns the velocity and the installed hull. These endpoints
// bound the straight-line vertex paths used for nearby-pair discovery.
inline std::unique_ptr<btMultiBody> materialFreeEndpoint(const btMultiBody& tree,
                                                         btScalar seconds) {
    auto end = articulation::dynamicsSnapshot(tree);
    btAlignedObjectArray<btScalar> scalars;
    btAlignedObjectArray<btVector3> vectors;
    btAlignedObjectArray<btMatrix3x3> matrices;
    end->computeAccelerationsArticulatedBodyAlgorithmMultiDof(
        seconds, scalars, vectors, matrices, false, false, false);
    end->stepPositionsMultiDof(seconds);
    btAlignedObjectArray<btQuaternion> rotations;
    end->forwardKinematics(rotations, vectors);
    return end;
}

// Restrict detached closest-pair queries to candidate static boxes. Use the
// same filters as the trial broadphase, including the source pair's masks.
inline const btRigidBody* staticBox(const btCollisionObject* object) {
    const auto* rigid = btRigidBody::upcast(object);
    if (!rigid || !rigid->isStaticObject() || rigid->isKinematicObject() ||
        !dynamic_cast<const btBoxShape*>(rigid->getCollisionShape())) {
        return nullptr;
    }
    return rigid;
}

// Restrict detached closest-pair queries to candidate static boxes. Use the
// same filters as the trial broadphase, including the source pair's masks.
class MaterialNearbyBoxes final : public btBroadphaseAabbCallback {
    btCollisionWorld& world;
    btCollisionObject& carrier;

  public:
    std::vector<btCollisionObject*> supports;

    MaterialNearbyBoxes(btCollisionWorld& world, btCollisionObject& carrier)
        : world(world), carrier(carrier) {}

    bool process(const btBroadphaseProxy* proxy) override {
        auto* object = static_cast<btCollisionObject*>(proxy->m_clientObject);
        const auto* body = staticBox(object);
        if (body && world.getDispatcher()->needsResponse(&carrier, body) &&
            world.getPairCache()->needsBroadphaseCollision(carrier.getBroadphaseHandle(),
                                                           const_cast<btBroadphaseProxy*>(proxy))) {
            supports.push_back(object);
        }
        return true;
    }
};

// A predicted contact carried back to the current pose. `material` is the hull point now, `ground`
// the point on the box face, `normal` points from the box to the hull, `gap` > 0 is the current
// distance along the normal (m), and `endDepth` the penetration the free end pose would reach (m).
struct PredictedEntry {
    btVector3 material;
    btVector3 ground;
    btVector3 normal;
    btScalar gap;
    btScalar endDepth;
};

// Hull vertices in SpanHull::vertices order: index = 4 * e + 2 * k + j with fraction 1 - e,
// height sign k (0: -, 1: +) and width sign j. SpanFrame::point is bilinear in (fraction, height)
// and linear in width, so trilinear interpolation of the eight vertices reproduces it exactly; a
// straight interpolation of two poses' vertices is therefore also such a hull.
using HullVertices = std::array<btVector3, 8>;

inline HullVertices lerpVertices(const HullVertices& from, const HullVertices& to, btScalar t) {
    HullVertices result;
    for (size_t index = 0; index < result.size(); ++index) {
        result[index] = from[index].lerp(to[index], t);
    }
    return result;
}

// Point at unit coordinates c = (fraction, (height + h) / 2h, (width + w) / 2w).
inline btVector3 trilinear(const HullVertices& v, const btVector3& c) {
    btVector3 result(0, 0, 0);
    for (int e = 0; e < 2; ++e) {
        const btScalar fraction = e == 0 ? c.x() : 1 - c.x();
        for (int k = 0; k < 2; ++k) {
            const btScalar height = k == 1 ? c.y() : 1 - c.y();
            for (int j = 0; j < 2; ++j) {
                const btScalar width = j == 1 ? c.z() : 1 - c.z();
                result += fraction * height * width * v[size_t(4 * e + 2 * k + j)];
            }
        }
    }
    return result;
}

// Unit coordinates of a point on or near the hull, by Newton iteration from the parallelepiped
// guess. Returns nothing when the point lies outside the unit cube by more than `tolerance`
// (a clipped point on the fold face beyond this span belongs to the neighbouring span).
inline std::optional<btVector3>
unitCoordinates(const HullVertices& v, const btVector3& point, btScalar tolerance) {
    btVector3 c(0.5, 0.5, 0.5);
    for (int iteration = 0; iteration < 8; ++iteration) {
        const btScalar step = 1e-7;
        btMatrix3x3 jacobian;
        for (int axis = 0; axis < 3; ++axis) {
            btVector3 plus = c;
            btVector3 minus = c;
            plus[axis] += step;
            minus[axis] -= step;
            const auto column = (trilinear(v, plus) - trilinear(v, minus)) / (2 * step);
            for (int row = 0; row < 3; ++row) {
                jacobian[row][axis] = column[row];
            }
        }
        c -= jacobian.inverse() * (trilinear(v, c) - point);
    }
    for (int axis = 0; axis < 3; ++axis) {
        if (c[axis] < -tolerance || c[axis] > 1 + tolerance) {
            return std::nullopt;
        }
        c[axis] = btMax(btScalar(0), btMin(btScalar(1), c[axis]));
    }
    return c;
}

// Contact points between a hull given by its vertices and a box, from Bullet's narrow phase with
// polyhedral clipping. `threshold` admits separated points closer than it.
class HullBoxPoints final : public btCollisionWorld::ContactResultCallback {
    const btCollisionObject& hull;

  public:
    struct Point {
        btVector3 material;
        btVector3 ground;
        btVector3 normal;
        btScalar distance;
    };
    std::vector<Point> points;

    HullBoxPoints(const btCollisionObject& hull, btScalar threshold) : hull(hull) {
        m_closestDistanceThreshold = threshold;
    }

    btScalar addSingleResult(btManifoldPoint& point,
                             const btCollisionObjectWrapper* first,
                             int,
                             int,
                             const btCollisionObjectWrapper*,
                             int,
                             int) override {
        const bool hullFirst = first->getCollisionObject() == &hull;
        points.push_back({hullFirst ? point.getPositionWorldOnA() : point.getPositionWorldOnB(),
                          hullFirst ? point.getPositionWorldOnB() : point.getPositionWorldOnA(),
                          hullFirst ? point.m_normalWorldOnB : -point.m_normalWorldOnB,
                          point.getDistance()});
        return 0;
    }
};

inline std::vector<HullBoxPoints::Point> hullBoxPoints(btCollisionWorld& world,
                                                       const HullVertices& vertices,
                                                       btCollisionObject& ground,
                                                       btScalar threshold) {
    btConvexHullShape shape(&vertices[0].x(), int(vertices.size()), sizeof(btVector3));
    shape.setMargin(0);
    shape.initializePolyhedralFeatures();
    btCollisionObject probe;
    probe.setCollisionShape(&shape);
    probe.setWorldTransform(btTransform::getIdentity());
    HullBoxPoints query(probe, threshold);
    world.contactPairTest(&probe, &ground, query);
    return query.points;
}

// Signed distance (m) between the hull and the box: the smallest reported point distance, or
// `beyond` when no point lies closer than it.
inline btScalar hullBoxDistance(btCollisionWorld& world,
                                const HullVertices& vertices,
                                btCollisionObject& ground,
                                btScalar beyond) {
    btScalar distance = beyond;
    for (const auto& point : hullBoxPoints(world, vertices, ground, beyond)) {
        distance = btMin(distance, point.distance);
    }
    return distance;
}

// Contacts of a moving hull with a static box at the first touch along the step (decision D8-A).
// The hull vertices move on straight lines from `startVertices` to their free end positions. The
// time of first touch is bracketed by regula falsi (Illinois) until the penetrating side of the
// bracket is no deeper than `touchToleranceM`. Bullet clips polyhedra only when they overlap, so
// the contact is taken at that shallow overlap: the narrow phase then reports the true contact
// normal and several points for face and edge contacts. Deep end-pose penetration is never used for
// normals, because through a thin feature it would pick a side face. Each touch point is carried to
// the current pose through its material coordinates and kept when its current gap is positive and
// its face lies on the terrain union boundary (decision D8-B).
constexpr btScalar touchToleranceM = 1e-4;
constexpr int touchIterations = 16;

inline std::vector<PredictedEntry>
touchEntries(btCollisionWorld& world,
             const btCollisionObject& support,
             const SpanFrame& start,
             btScalar halfHeight,
             btScalar halfWidth,
             const HullVertices& startVertices,
             const HullVertices& endVertices,
             btScalar reach,
             const std::vector<const btCollisionObject*>& neighbours) {
    const auto* box = static_cast<const btBoxShape*>(support.getCollisionShape());
    btBoxShape groundShape(box->getHalfExtentsWithMargin());
    groundShape.setMargin(0);
    groundShape.initializePolyhedralFeatures();
    btCollisionObject ground;
    ground.setCollisionShape(&groundShape);
    ground.setWorldTransform(support.getWorldTransform());
    const btScalar beyond = 2 * reach + 1;
    btScalar low = 0;
    btScalar high = 1;
    btScalar lowDistance = hullBoxDistance(world, startVertices, ground, beyond);
    btScalar highDistance = hullBoxDistance(world, endVertices, ground, beyond);
    // Already touching (ordinary contact) or not reached within the step.
    if (!(lowDistance > 0) || !(highDistance <= 0)) {
        return {};
    }
    // `lowValue`/`highValue` are the Illinois-scaled values; `highDistance` keeps the true
    // distance.
    btScalar lowValue = lowDistance;
    btScalar highValue = highDistance;
    int retained = 0;
    for (int iteration = 0; iteration < touchIterations && highDistance < -touchToleranceM;
         ++iteration) {
        btScalar t = low + (high - low) * lowValue / (lowValue - highValue);
        t = btMax(low + (high - low) * btScalar(1e-3),
                  btMin(high - (high - low) * btScalar(1e-3), t));
        const btScalar distance =
            hullBoxDistance(world, lerpVertices(startVertices, endVertices, t), ground, beyond);
        if (distance > 0) {
            low = t;
            lowValue = distance;
            retained = retained < 0 ? 1 : retained + 1;
            if (retained >= 2) {
                highValue /= 2;
            }
        } else {
            high = t;
            highValue = distance;
            highDistance = distance;
            retained = retained > 0 ? -1 : retained - 1;
            if (retained <= -2) {
                lowValue /= 2;
            }
        }
    }
    if (highDistance < -touchToleranceM) {
        return {};
    }
    // A face-to-face approach can land exactly on d = 0, where the polyhedra do not overlap and the
    // narrow phase returns a single arbitrary point. Advance into a definite shallow overlap in
    // [touchToleranceM / 4, touchToleranceM], using the step's mean closing rate per unit t.
    const btScalar closingRate = lowDistance - hullBoxDistance(world, endVertices, ground, beyond);
    for (int adjustment = 0; adjustment < 8 && highDistance > -touchToleranceM / 4; ++adjustment) {
        // Distance still to close to reach a depth of touchToleranceM / 2.
        const btScalar deeper = highDistance + touchToleranceM / 2;
        const btScalar t = btMin(btScalar(1), high + deeper / closingRate);
        const btScalar distance =
            hullBoxDistance(world, lerpVertices(startVertices, endVertices, t), ground, beyond);
        if (distance < -touchToleranceM) {
            break;
        }
        high = t;
        highDistance = distance;
    }
    const auto touch = lerpVertices(startVertices, endVertices, high);
    std::vector<PredictedEntry> entries;
    for (const auto& contact : hullBoxPoints(world, touch, ground, touchToleranceM)) {
        const auto unit = unitCoordinates(touch, contact.material, 1e-6);
        if (!unit) {
            continue;
        }
        // Rebuild the current point through the current frame, the same arithmetic that the
        // installed span uses to locate witnesses, so a point on an end face stays on it.
        const Coordinates coordinates{
            unit->x(), (2 * unit->y() - 1) * halfHeight, (2 * unit->z() - 1) * halfWidth};
        const auto material = start.point(coordinates);
        const btScalar gap = (material - contact.ground).dot(contact.normal);
        if (!(gap > 0)) {
            continue;
        }
        if (articulation::internal_face::coveredFace(
                support, contact.ground, contact.normal, neighbours)) {
            continue;
        }
        const btScalar endDepth =
            -(trilinear(endVertices, *unit) - contact.ground).dot(contact.normal);
        entries.push_back({material, contact.ground, contact.normal, gap, endDepth});
    }
    return entries;
}

// A hull vertex whose straight path from its current position to its free end position enters a
// static box through a face on the box union's boundary. `gap` is the vertex's distance outside
// that face now (m, > 0); `endDepth` how far the free end lies past the face plane (m, > 0 when the
// vertex would cross it within the step). The ground point is the vertex projected on the face
// plane; for oblique paths it may lie outside the face rectangle, which only fixes the plane.
struct VertexEntry {
    btVector3 material;
    btVector3 ground;
    btVector3 normal;
    btScalar gap;
    btScalar endDepth;
};

inline std::optional<VertexEntry>
vertexEntry(const btCollisionObject& box,
            const btVector3& start,
            const btVector3& end,
            const std::vector<const btCollisionObject*>& neighbours) {
    const auto& transform = box.getWorldTransform();
    const auto half =
        static_cast<const btBoxShape*>(box.getCollisionShape())->getHalfExtentsWithMargin();
    const auto from = transform.invXform(start);
    const auto to = transform.invXform(end);
    const auto delta = to - from;
    btScalar entry = 0;
    btScalar exit = 1;
    int entryAxis = -1;
    btScalar entrySide = 0;
    for (int axis = 0; axis < 3; ++axis) {
        if (delta[axis] == 0) {
            if (btFabs(from[axis]) > half[axis]) {
                return std::nullopt;
            }
            continue;
        }
        const btScalar near = (-half[axis] - from[axis]) / delta[axis];
        const btScalar far = (half[axis] - from[axis]) / delta[axis];
        const btScalar first = btMin(near, far);
        if (first > entry) {
            entry = first;
            entryAxis = axis;
            // Moving towards +axis enters through the -axis face.
            entrySide = delta[axis] > 0 ? -1 : 1;
        }
        exit = btMin(exit, btMax(near, far));
    }
    // No entry within the step, or the vertex already lies inside (an ordinary contact).
    if (entryAxis < 0 || entry > exit) {
        return std::nullopt;
    }
    const btScalar gap = entrySide * from[entryAxis] - half[entryAxis];
    if (!(gap > 0)) {
        return std::nullopt;
    }
    auto local = from;
    local[entryAxis] = entrySide * half[entryAxis];
    btVector3 localNormal(0, 0, 0);
    localNormal[entryAxis] = entrySide;
    VertexEntry result{start,
                       transform(local),
                       transform.getBasis() * localNormal,
                       gap,
                       half[entryAxis] - entrySide * to[entryAxis]};
    // Coverage is decided where the path actually crosses the face: for an
    // oblique path the start vertex's projection can lie in another region of the face. A face
    // shared with another box there is inside the terrain union (decision D8-B).
    auto crossing = from + entry * delta;
    crossing[entryAxis] = entrySide * half[entryAxis];
    // The ground witness is the actual crossing: it lies in the same face
    // plane as the start projection, so the normal gap is unchanged, and every later face filter
    // classifies the point where the path really meets the terrain.
    result.ground = transform(crossing);
    if (articulation::internal_face::coveredFace(box, result.ground, result.normal, neighbours)) {
        return std::nullopt;
    }
    return result;
}

inline void clearSeparatedMaterialFriction(btCollisionWorld& world) {
    auto& dispatcher = *world.getDispatcher();
    for (int index = 0; index < dispatcher.getNumManifolds(); ++index) {
        auto* manifold = dispatcher.getManifoldByIndexInternal(index);
        const auto* carrier = manifold->getBody0();
        const auto* support = manifold->getBody1();
        if (staticBox(carrier)) {
            std::swap(carrier, support);
        }
        if (!btMultiBodyLinkCollider::upcast(carrier) ||
            !dynamic_cast<const MaterialHullOwner*>(carrier->getCollisionShape()) ||
            !staticBox(support)) {
            continue;
        }
        for (int pointIndex = 0; pointIndex < manifold->getNumContacts(); ++pointIndex) {
            auto& contact = manifold->getContactPoint(pointIndex);
            if (contact.getDistance() > 0) {
                // A positive gap may supply a speculative normal. It has
                // no present contact area for traction or a cached tangent impulse.
                contact.m_combinedFriction = 0;
                contact.m_combinedRollingFriction = 0;
                contact.m_combinedSpinningFriction = 0;
                contact.m_appliedImpulseLateral1 = 0;
                contact.m_appliedImpulseLateral2 = 0;
            }
        }
    }
}

// Free closing speed of one predicted point (m/s): the distance it would close over the step
// without contact, gap plus predicted depth, divided by the step. Published as the contact's
// closing speed. The point is identified by its material-side local position, which moves with it
// when Bullet refills a removed slot with the last point.
struct PredictedClosing {
    const btPersistentManifold* manifold;
    btVector3 localMaterial;
    btScalar speed;
};

inline void predictMaterialBoxContacts(btCollisionWorld& world,
                                       btScalar seconds,
                                       btAlignedObjectArray<btPersistentManifold*>& predicted,
                                       std::vector<PredictedClosing>* closings = nullptr) {
    std::unordered_map<const btMultiBody*, std::unique_ptr<btMultiBody>> endpoints;
    auto& dispatcher = *world.getDispatcher();
    const int ordinaryCount = dispatcher.getNumManifolds();
    const auto& objects = world.getCollisionObjectArray();
    for (int index = 0; index < objects.size(); ++index) {
        auto* object = objects[index];
        auto* carrier = btMultiBodyLinkCollider::upcast(object);
        if (!carrier || carrier->m_multiBody->isUsingRK4Integration()) {
            continue;
        }
        auto* shape = dynamic_cast<MaterialHullOwner*>(carrier->getCollisionShape());
        const auto* map = ContactCollider::lookup(*carrier->m_multiBody, carrier->m_link);
        if (!shape || !map || map->collapsed(*carrier->m_multiBody)) {
            continue;
        }
        auto& endpoint = endpoints[carrier->m_multiBody];
        if (!endpoint) {
            endpoint = materialFreeEndpoint(*carrier->m_multiBody, seconds);
        }
        if (map->collapsed(*endpoint)) {
            continue;
        }
        const auto start = map->frame(*carrier->m_multiBody, btTransform::getIdentity());
        const auto end = map->frame(*endpoint, btTransform::getIdentity());
        const auto& hull = shape->spanHull();
        const auto startVertices = hull.vertices(start);
        const auto endVertices = hull.vertices(end);
        auto minimum = startVertices.front();
        auto maximum = startVertices.front();
        btScalar reachSquared = 0;
        for (size_t index = 0; index < startVertices.size(); ++index) {
            minimum.setMin(startVertices[index]);
            minimum.setMin(endVertices[index]);
            maximum.setMax(startVertices[index]);
            maximum.setMax(endVertices[index]);
            reachSquared = btMax(reachSquared, startVertices[index].distance2(endVertices[index]));
        }
        if (reachSquared == 0) {
            continue;
        }
        MaterialNearbyBoxes near(world, *carrier);
        world.getBroadphase()->aabbTest(minimum, maximum, near);
        std::sort(near.supports.begin(), near.supports.end(), [](const auto* a, const auto* b) {
            return a->getWorldArrayIndex() < b->getWorldArrayIndex();
        });
        const std::vector<const btCollisionObject*> neighbours(near.supports.begin(),
                                                               near.supports.end());
        for (auto* support : near.supports) {
            bool alreadyContacting = false;
            for (int index = 0; index < ordinaryCount && !alreadyContacting; ++index) {
                const auto* manifold = dispatcher.getManifoldByIndexInternal(index);
                const auto* a = manifold->getBody0();
                const auto* b = manifold->getBody1();
                alreadyContacting =
                    manifold->getNumContacts() > 0 &&
                    ((a == carrier && b == support) || (a == support && b == carrier));
            }
            // Hull vertices whose free path enters the box within the step become positive-gap
            // points, for every pair: a span that first touches at one place can still swing
            // another end into the box later in the same step (99A: one end touching, the other
            // 21-27 mm deep a step later).
            std::vector<PredictedEntry> entries;
            for (size_t vertex = 0; vertex < startVertices.size(); ++vertex) {
                if (auto entry = vertexEntry(
                        *support, startVertices[vertex], endVertices[vertex], neighbours)) {
                    entries.push_back({entry->material,
                                       entry->ground,
                                       entry->normal,
                                       entry->gap,
                                       entry->endDepth});
                }
            }
            // A pair not yet in contact also gets its first-touch points, which cover a box edge or
            // corner meeting a hull face without any vertex entering the box. A pair in contact
            // keeps its ordinary points for the region already touching.
            if (!alreadyContacting) {
                const auto touches = touchEntries(world,
                                                  *support,
                                                  start,
                                                  hull.sectionHalfHeight(),
                                                  hull.sectionHalfWidth(),
                                                  startVertices,
                                                  endVertices,
                                                  btSqrt(reachSquared),
                                                  neighbours);
                entries.insert(entries.end(), touches.begin(), touches.end());
            }
            if (entries.empty()) {
                continue;
            }
            // Keep every distinct clipped point: a manifold holds four, and choosing four of more
            // would depend on the clipping order and break mirror symmetry. Further points go to
            // another manifold of the same pair. Points closer than 1 um coincide.
            std::vector<PredictedEntry> distinct;
            for (const auto& entry : entries) {
                const bool repeated =
                    std::any_of(distinct.begin(), distinct.end(), [&](const auto& kept) {
                        return kept.material.distance2(entry.material) < btScalar(1e-12);
                    });
                if (!repeated) {
                    distinct.push_back(entry);
                }
            }
            btPersistentManifold* manifold = nullptr;
            for (const auto& entry : distinct) {
                if (!manifold || manifold->getNumContacts() == MANIFOLD_CACHE_SIZE) {
                    manifold = dispatcher.getNewManifold(carrier, support);
                    manifold->setContactProcessingThreshold(btSqrt(reachSquared));
                    predicted.push_back(manifold);
                }
                btManifoldPoint point(carrier->getWorldTransform().invXform(entry.material),
                                      support->getWorldTransform().invXform(entry.ground),
                                      entry.normal,
                                      entry.gap,
                                      true,
                                      false);
                point.m_positionWorldOnA = entry.material;
                point.m_positionWorldOnB = entry.ground;
                manifold->addManifoldPoint(point, true);
                if (closings) {
                    closings->push_back(
                        {manifold, point.m_localPointA, (entry.gap + entry.endDepth) / seconds});
                }
            }
        }
    }
}

} // namespace material_surface
