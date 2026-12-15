#pragma once

#include "BulletCollision/CollisionDispatch/btCollisionWorld.h"
#include "BulletCollision/CollisionShapes/btConvexHullShape.h"
#include "BulletCollision/CollisionShapes/btCompoundShape.h"
#include "BulletCollision/CollisionShapes/btEmptyShape.h"
#include "material_contact_collider.h"
#include "material_face_patch.h"
#include <array>
#include <limits>
#include <optional>
#include <unordered_map>

namespace material_surface {
// Endpoints and carrier must come from the same configuration. Integration
// updates joint coordinates before Bullet refreshes its cached link world pose.
inline btTransform spanCarrierPose(const btMultiBody& tree, int link) {
    if (link < 0) {
        return tree.getBaseWorldTransform();
    }
    const auto basis = tree.localFrameToWorld(link, btMatrix3x3::getIdentity());
    const auto origin = tree.localPosToWorld(link, btVector3(0, 0, 0));
    return btTransform(basis, origin);
}

class SpanHull;
// RTTI on the installed shape ties discovery to the collider's current shape
// generation. Removing or replacing a shape also removes its association.
struct MaterialHullOwner {
    virtual SpanHull& spanHull() = 0;
};

// One owned hull. Carrier-local vertices change with the two material owners.
class SpanHull {
    template<class Shape>
    class OwnedShape final : public Shape, public MaterialHullOwner {
        SpanHull& owner;
    public:
        explicit OwnedShape(SpanHull& span) : owner(span) {}
        SpanHull& spanHull() override { return owner; }
    };
    OwnedShape<btConvexHullShape> hull{*this};
    OwnedShape<btEmptyShape> empty{*this};
    btMultiBodyLinkCollider& carrier;
    const ContactMap& mapping;
    btCompoundShape* container;
    btScalar halfHeight;
    btScalar halfWidth;
    std::optional<SpanFrame> installed;

    struct WitnessUpdate {
        btPersistentManifold* manifold;
        int index;
        bool expired;
        btVector3 localA;
        btVector3 localB;
    };

public:
    // The generation frame of the installed hull, in carrier-local coordinates.
    const std::optional<SpanFrame>& installedFrame() const { return installed; }
    btScalar sectionRadius() const { return std::hypot(halfHeight, halfWidth); }
    btScalar sectionHalfHeight() const { return halfHeight; }
    btScalar sectionHalfWidth() const { return halfWidth; }

    SpanHull(ContactCollider& collider, btScalar height, btScalar width)
        : SpanHull(collider, collider.mapping(), height, width, nullptr) {}

    SpanHull(ContactCollider& trial, const SpanHull& source)
        : SpanHull(trial, source.halfHeight, source.halfWidth) {}

    SpanHull(btMultiBodyLinkCollider& collider, const ContactMap& material, btScalar height, btScalar width,
             btCompoundShape* stableShape)
        : carrier(collider), mapping(material), container(stableShape), halfHeight(height), halfWidth(width) {
        if (!(height > 0 && width > 0) || !std::isfinite(height) || !std::isfinite(width)) {
            throw std::invalid_argument("Expected finite positive half section dimensions");
        }
        hull.setMargin(0);
        for (int i = 0; i < 8; ++i) hull.addPoint(btVector3(0, 0, 0), false);
    }

    // The candidate tree has the carrier's topology and FK at the proposed
    // configuration. Callers can check a detached trial before installing q.
    std::optional<SpanFrame> preflight(btCollisionWorld& world, const btMultiBody& trial,
                                      const std::vector<const btCollisionObject*>& transferredSupports = {}) const {
        if (!mapping.collapsed(trial)) {
            const auto pose = spanCarrierPose(trial, carrier.m_link);
            const auto frame = mapping.frame(trial, pose.inverse());
            if (!(frame.axialExtent(-halfHeight) > 0 && frame.axialExtent(halfHeight) > 0)) {
                throw std::domain_error("Fold face crosses the opposite end");
            }
            return frame;
        }
        auto* dispatcher = world.getDispatcher();
        for (int i = 0; i < dispatcher->getNumManifolds(); ++i) {
            auto* manifold = dispatcher->getManifoldByIndexInternal(i);
            const auto* a = manifold->getBody0();
            const auto* b = manifold->getBody1();
            if (a != &carrier && b != &carrier) {
                continue;
            }
            const auto* support = a == &carrier ? b : a;
            if (std::find(transferredSupports.begin(), transferredSupports.end(), support) != transferredSupports.end()) {
                continue;
            }
            for (int j = 0; j < manifold->getNumContacts(); ++j) {
                const auto& point = manifold->getContactPoint(j);
                if (point.m_appliedImpulse || point.m_appliedImpulseLateral1 || point.m_appliedImpulseLateral2) {
                    throw std::domain_error("Loaded span collapse requires a coupled load transfer");
                }
            }
        }
        return std::nullopt;
    }

private:
    struct Plan {
        SpanHull& owner;
        std::optional<SpanFrame> frame;
        std::array<btVector3, 8> vertices;
        const std::vector<const btCollisionObject*>* transferredSupports;

        bool transferred(const btCollisionObject* object) const {
            return transferredSupports &&
                   std::find(transferredSupports->begin(), transferredSupports->end(), object) !=
                           transferredSupports->end();
        }

        bool transport(btVector3& local, const btVector3& world) const {
            if (!owner.installed || !frame || frame->hasSameCoordinates(*owner.installed)) {
                // This witness already has the required carrier-local coordinates.
                return false;
            }
            local = frame->point(owner.installed->locateCachedWitness(local, world));
            requireFinite(local);
            return true;
        }
    };

public:
    // Eight collision vertices expressed in the supplied material frame.
    std::array<btVector3, 8> vertices(const SpanFrame& frame) const {
        std::array<btVector3, 8> points;
        size_t index = 0;
        for (btScalar end : {1, 0}) {
            for (btScalar height : {-halfHeight, halfHeight}) {
                for (btScalar width : {-halfWidth, halfWidth}) {
                    auto& vertex = points[index++];
                    vertex = frame.point({end, height, width});
                    requireFinite(vertex);
                }
            }
        }
        return points;
    }

private:
    Plan prepare(btCollisionWorld& world, const std::vector<const btCollisionObject*>* transferredSupports = nullptr) {
        const auto frame = transferredSupports ? preflight(world, *carrier.m_multiBody, *transferredSupports) :
                                                 preflight(world, *carrier.m_multiBody);
        Plan plan{*this, frame, {}, transferredSupports};
        if (plan.frame) {
            plan.vertices = vertices(*plan.frame);
        }
        return plan;
    }

    void install(btCollisionWorld& world, const Plan& plan) {
        if (!plan.frame) {
            if (container && container->getNumChildShapes()) {
                container->removeChildShape(&hull);
                if (carrier.getCollisionShape() == container) world.refreshBroadphaseProxy(&carrier);
            } else if (!container && carrier.getCollisionShape() != &empty) {
                carrier.setCollisionShape(&empty);
                world.refreshBroadphaseProxy(&carrier);
            }
            installed.reset();
            return;
        }
        for (size_t i = 0; i < plan.vertices.size(); ++i) hull.getUnscaledPoints()[i] = plan.vertices[i];
        hull.recalcLocalAabb();
        if (container) {
            if (!container->getNumChildShapes()) {
                container->addChildShape(btTransform::getIdentity(), &hull);
            } else {
                container->updateChildTransform(0, btTransform::getIdentity());
            }
        } else if (!installed) {
            carrier.setCollisionShape(&hull);
            world.refreshBroadphaseProxy(&carrier);
        }
        installed = plan.frame;
        if (carrier.getBroadphaseHandle() && (!container || carrier.getCollisionShape() == container)) {
            world.updateSingleAabb(&carrier);
        }
    }

    // Validate the transported witnesses before writing any hull. Process
    // each manifold once, including contacts between two changing carriers.
    static void commit(btCollisionWorld& world, const Plan* plans, size_t count) {
        auto planFor = [&](const btCollisionObject* object) -> const Plan* {
            const auto end = plans + count;
            const auto match = std::find_if(plans, end, [&](const auto& plan) {
                return &plan.owner.carrier == object;
            });
            return match == end ? nullptr : match;
        };
        std::vector<WitnessUpdate> witnesses;
        auto* dispatcher = world.getDispatcher();
        for (int i = 0; i < dispatcher->getNumManifolds(); ++i) {
            auto* manifold = dispatcher->getManifoldByIndexInternal(i);
            const auto* objectA = manifold->getBody0();
            const auto* objectB = manifold->getBody1();
            const auto* a = planFor(objectA);
            const auto* b = planFor(objectB);
            if (!a && !b) continue;
            const bool replaceContact = (a && a->transferred(objectB)) || (b && b->transferred(objectA));
            for (int j = manifold->getNumContacts() - 1; j >= 0; --j) {
                const auto& point = manifold->getContactPoint(j);
                auto localA = point.m_localPointA;
                auto localB = point.m_localPointB;
                if (replaceContact) {
                    witnesses.push_back({manifold, j, true, localA, localB});
                    continue;
                }
                const bool movedA = a && a->transport(localA, point.getPositionWorldOnA());
                const bool movedB = b && b->transport(localB, point.getPositionWorldOnB());
                if (!movedA && !movedB) continue;
                const auto delta = manifold->getBody0()->getWorldTransform() * localA
                                 - manifold->getBody1()->getWorldTransform() * localB;
                const auto separation = delta.dot(point.m_normalWorldOnB);
                const auto drift = delta - separation * point.m_normalWorldOnB;
                const auto threshold = manifold->getContactBreakingThreshold();
                const bool expired = separation > threshold || drift.length2() > threshold * threshold;
                witnesses.push_back({manifold, j, expired, localA, localB});
            }
        }
        // Proxy replacement can release a manifold. Finish witness writes first.
        for (const auto& update : witnesses) {
            if (update.expired) {
                update.manifold->removeContactPoint(update.index);
            } else {
                auto& point = update.manifold->getContactPoint(update.index);
                point.m_localPointA = update.localA;
                point.m_localPointB = update.localB;
            }
        }
        for (size_t i = 0; i < count; ++i) {
            plans[i].owner.install(world, plans[i]);
        }
    }

public:
    // Signed Euclidean distance in metres, using only the live collision
    // shape and pose. An empty span has no surface to measure.
    std::optional<btScalar> pointSeparation(const btVector3& worldPoint, btScalar radius) const {
        const auto* shape = carrier.getCollisionShape();
        auto pose = carrier.getWorldTransform();
        if (container && shape == container) {
            if (container->getNumChildShapes() == 0) {
                return std::nullopt;
            }
            if (container->getNumChildShapes() != 1 || container->getChildShape(0) != &hull) {
                throw std::logic_error("Unexpected material span child");
            }
            pose *= container->getChildTransform(0);
        } else if (!container && shape == &empty) {
            return std::nullopt;
        } else if (shape != &hull) {
            throw std::logic_error("Expected the installed material hull");
        }

        const auto point = pose.invXform(worldPoint);
        std::array<btVector3, 8> corners;
        for (size_t i = 0; i < corners.size(); ++i) {
            corners[i] = hull.getScaledPoint(i);
        }
        // Each quad follows the end/height/width vertex order in vertices().
        constexpr std::array<std::array<int, 4>, 6> faces{{
            {0, 1, 3, 2}, {4, 5, 7, 6},
            {0, 1, 5, 4}, {2, 3, 7, 6},
            {0, 2, 6, 4}, {1, 3, 7, 5}
        }};
        const auto interior = corners[0] + (corners[7] - corners[0]) * btScalar(.5);
        auto maxPlaneDistance = -std::numeric_limits<btScalar>::infinity();
        auto nearestBoundary = std::numeric_limits<btScalar>::infinity();
        for (const auto& face : faces) {
            const auto& origin = corners[face[0]];
            auto normal = (corners[face[1]] - origin).cross(corners[face[3]] - origin);
            const auto length = normal.length();
            if (!(length > 0) || !std::isfinite(length)) {
                throw std::domain_error("Degenerate installed material face");
            }
            normal /= length;
            const auto planeDistance = normal.dot(point - origin);
            const auto outwardDistance = normal.dot(interior - origin) > 0 ? -planeDistance : planeDistance;
            maxPlaneDistance = btMax(maxPlaneDistance, outwardDistance);
            const auto projection = point - normal * planeDistance;
            bool onFace = true;
            for (size_t i = 0; i < face.size(); ++i) {
                const auto& a = corners[face[i]];
                const auto edge = corners[face[(i + 1) % face.size()]] - a;
                const auto edgeLength = edge.length();
                if (!(edgeLength > 0) || !std::isfinite(edgeLength)) {
                    throw std::domain_error("Degenerate installed material edge");
                }
                const auto direction = edge / edgeLength;
                if (direction.cross(projection - a).dot(normal) < 0) {
                    onFace = false;
                }
                const auto along = btClamped(direction.dot(point - a), btScalar(0), edgeLength);
                const auto offset = point - a - direction * along;
                nearestBoundary = btMin(nearestBoundary, std::hypot(offset.x(), offset.y(), offset.z()));
            }
            if (onFace) {
                nearestBoundary = btMin(nearestBoundary, btFabs(planeDistance));
            }
        }
        // The greatest outward plane distance gives interior depth. Outside,
        // the nearest boundary lies on a face projection or a clamped edge.
        const auto distance = maxPlaneDistance <= 0 ? maxPlaneDistance : nearestBoundary;
        const auto separation = distance - hull.getMargin() - radius;
        if (!std::isfinite(separation)) {
            throw std::domain_error("Non-finite material point separation");
        }
        return separation;
    }

private:
    template<class Patch, class Intersect>
    std::optional<Patch> patchAt(const btMultiBody& trial, Intersect intersect) const {
        if (mapping.collapsed(trial)) {
            return std::nullopt;
        }
        const auto pose = spanCarrierPose(trial, carrier.m_link);
        const auto points = vertices(mapping.frame(trial, pose.inverse()));
        btConvexHullShape sample;
        sample.setMargin(0);
        for (const auto& p : points) {
            sample.addPoint(p, false);
        }
        btCollisionObject object;
        object.setCollisionShape(&sample);
        object.setWorldTransform(pose);
        return intersect(object);
    }

public:
    // Clip the candidate hull in its own carrier pose without touching the
    // installed hull, broadphase or manifold cache of the observed world.
    std::optional<FacePatch> faceAt(const btMultiBody& trial, const btCollisionObject& support,
                                    const btVector3& normal) const {
        return patchAt<FacePatch>(trial, [&](const auto& plate) {
            return materialFacePatch(plate, support, normal);
        });
    }

    std::optional<FacePatch> faceAt(const btMultiBody& trial, const SpanHull& peer,
            const btMultiBody& peerTrial, const btVector3& normal) const {
        return peer.patchAt<FacePatch>(peerTrial, [&](const auto& support) {
            return faceAt(trial, support, normal);
        });
    }

    std::optional<EdgePatch> edgeAt(const btMultiBody& trial, const SupportEdge& edge,
                                    const btVector3& normal) const {
        return patchAt<EdgePatch>(trial, [&](const auto& plate) {
            return materialEdgePatch(plate, edge, normal);
        });
    }

    void refresh(btCollisionWorld& world) {
        const auto plan = prepare(world);
        commit(world, &plan, 1);
    }

    void refreshPair(btCollisionWorld& world, SpanHull& other) {
        const std::array<Plan, 2> plans{prepare(world), other.prepare(world)};
        commit(world, plans.data(), plans.size());
    }

    using TransferredSupports = std::unordered_map<const btMultiBody*, std::vector<const btCollisionObject*>>;

    static void refreshAll(btCollisionWorld& world, const std::vector<SpanHull*>& hulls,
                           const TransferredSupports& transferredSupports = {}) {
        if (hulls.empty()) {
            return;
        }
        std::vector<Plan> plans;
        plans.reserve(hulls.size());
        for (auto* hull : hulls) {
            const auto support = transferredSupports.find(hull->carrier.m_multiBody);
            plans.push_back(hull->prepare(world, support == transferredSupports.end() ? nullptr : &support->second));
        }
        commit(world, plans.data(), plans.size());
    }

    // The island has already applied the interval's loads against support.
    // Retire only those witnesses. They carry the previous step's impulses.
    void commitTransferredPair(btCollisionWorld& world, SpanHull& other,
                               const std::vector<const btCollisionObject*>& supports) {
        const std::array<Plan, 2> plans{prepare(world, &supports), other.prepare(world, &supports)};
        commit(world, plans.data(), plans.size());
    }

};
}
