#pragma once

#include "BulletCollision/CollisionDispatch/btCollisionObject.h"
#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"

#include <utility>
#include <vector>

// Contacts on faces inside a union of static boxes (SuperbWarfare decision D8).
//
// Terrain is a union of non-overlapping static boxes, and merged boxes share faces that are not part
// of the union boundary. When a body penetrates deeply next to such a shared face, the narrow phase
// can report that face as the shortest exit: at the 99A first contact a belt corner reached 61 mm
// past the shared face z = -3 while lying 73 mm below the top, and the box beyond the seam reported
// normal (0, 0, 1). Persistent manifolds then keep that normal while the point survives.
//
// A face is covered at a contact when the ray that leaves the face outward, from the box's witness
// point projected onto the face, starts inside another static box that the same body touches in the
// same solve group: that box's interval along the ray satisfies entry <= 0 < exit. A body that crosses
// a covered face below the top necessarily overlaps the covering box, so that box reports its own
// contacts on the real union boundary. Covered-face contacts are removed; contacts on edges or
// vertices, on faces separated from every neighbour by a real gap (however thin, Core keeps gaps of
// 1e-10 m), on faces whose outside is empty and on non-box or dynamic objects are kept. No normal,
// depth or impulse is altered.
//
// Units: metres. Boundaries are compared exactly as installed (centre +/- half extent), with no
// allowance: Minecraft collision boundaries are dyadic (multiples of 1/16 m and finer powers of two),
// for which these sums and differences are exact, so a closed seam gives entry == 0 and a real gap,
// even 2^-48 m at 6 m (Codex review, exchange messages 0005/0007), gives entry > 0. Limitation: for
// non-dyadic boundaries the rebuilt faces may differ by rounding; a seam that rounds open keeps its
// contacts (the behaviour before D8), and only a gap below that rounding could read as covered.
namespace articulation {
namespace internal_face {
// A box witness lies on a face when its distance from the face plane is at most this.
constexpr btScalar planeToleranceM = 1e-4;
// A contact normal is a face normal when its cosine with the face axis is at least this
// (an angle of about 4.5e-5 rad). Edge and vertex normals of a box fall far outside it.
constexpr btScalar faceCosine = 1 - 1e-9;
// A ray direction component at most this is treated as parallel to that slab.
constexpr btScalar parallelComponent = 1e-12;

// Terrain boxes are static rigid bodies (Core installs them as zero-mass PhysicsRigidBody). Other
// objects, multibody link colliders included, may carry the default static flag of
// btCollisionObject, so the internal type is checked as well.
inline const btBoxShape* staticBox(const btCollisionObject* object) {
    if (object->getInternalType() != btCollisionObject::CO_RIGID_BODY || !object->isStaticObject() ||
        object->getCollisionShape()->getShapeType() != BOX_SHAPE_PROXYTYPE) {
        return nullptr;
    }
    return static_cast<const btBoxShape*>(object->getCollisionShape());
}

// True when the ray `facePoint + t * outward` (t >= 0) starts inside `neighbour`: its slab interval
// satisfies entry <= 0 < exit. Rays along a slab use the closed slab.
inline bool startsInside(const btCollisionObject& neighbour, const btVector3& facePoint, const btVector3& outward) {
    const auto& transform = neighbour.getWorldTransform();
    const auto half = staticBox(&neighbour)->getHalfExtentsWithMargin();
    const auto origin = transform.invXform(facePoint);
    const auto direction = transform.getBasis().transpose() * outward;
    btScalar entry = -BT_LARGE_FLOAT;
    btScalar exit = BT_LARGE_FLOAT;
    for (int axis = 0; axis < 3; ++axis) {
        if (btFabs(direction[axis]) <= parallelComponent) {
            if (btFabs(origin[axis]) > half[axis]) {
                return false;
            }
            continue;
        }
        const btScalar near = (-half[axis] - origin[axis]) / direction[axis];
        const btScalar far = (half[axis] - origin[axis]) / direction[axis];
        entry = btMax(entry, btMin(near, far));
        exit = btMin(exit, btMax(near, far));
    }
    return entry <= 0 && exit > 0;
}

// True when the face of `box` through `witness` with outward contact normal `normal` is covered by
// one of `neighbours`. `witness` is the contact point on the box surface. The ray uses the box's
// exact face axis, not the contact normal, so a slightly tilted narrow-phase normal cannot shift it.
inline bool coveredFace(const btCollisionObject& box, const btVector3& witness, const btVector3& normal,
                        const std::vector<const btCollisionObject*>& neighbours) {
    const auto& transform = box.getWorldTransform();
    const auto localNormal = transform.getBasis().transpose() * normal;
    const int axis = localNormal.closestAxis();
    if (btFabs(localNormal[axis]) < faceCosine * localNormal.length()) {
        return false;
    }
    const btScalar side = localNormal[axis] > 0 ? 1 : -1;
    const auto half = staticBox(&box)->getHalfExtentsWithMargin();
    auto local = transform.invXform(witness);
    if (btFabs(local[axis] - side * half[axis]) > planeToleranceM) {
        return false;
    }
    local[axis] = side * half[axis];
    btVector3 localAxis(0, 0, 0);
    localAxis[axis] = side;
    const auto facePoint = transform(local);
    const auto outward = transform.getBasis() * localAxis;
    for (const auto* neighbour : neighbours) {
        if (startsInside(*neighbour, facePoint, outward)) {
            return true;
        }
    }
    return false;
}
} // namespace internal_face

// Removes contact points that lie on covered faces of static boxes (see above) from the manifolds
// of one solve group and returns how many were removed. Repeated calls remove nothing further.
inline int removeInternalFaceContacts(btPersistentManifold* const* manifolds, int manifoldCount) {
    using internal_face::staticBox;
    // (body, static box) for every manifold that pairs a non-static-box body with a static box.
    std::vector<std::pair<const btCollisionObject*, const btCollisionObject*>> touches;
    for (int index = 0; index < manifoldCount; ++index) {
        const auto* first = manifolds[index]->getBody0();
        const auto* second = manifolds[index]->getBody1();
        if (staticBox(second) && !staticBox(first)) {
            touches.emplace_back(first, second);
        } else if (staticBox(first) && !staticBox(second)) {
            touches.emplace_back(second, first);
        }
    }
    if (touches.size() < 2) {
        return 0;
    }
    int removed = 0;
    std::vector<const btCollisionObject*> neighbours;
    for (int index = 0; index < manifoldCount; ++index) {
        auto* manifold = manifolds[index];
        const auto* first = manifold->getBody0();
        const auto* second = manifold->getBody1();
        const bool boxFirst = staticBox(first) && !staticBox(second);
        const bool boxSecond = staticBox(second) && !staticBox(first);
        if (!boxFirst && !boxSecond) {
            continue;
        }
        const auto* box = boxFirst ? first : second;
        const auto* body = boxFirst ? second : first;
        neighbours.clear();
        for (const auto& [toucher, other] : touches) {
            if (toucher == body && other != box) {
                neighbours.push_back(other);
            }
        }
        if (neighbours.empty()) {
            continue;
        }
        for (int point = manifold->getNumContacts() - 1; point >= 0; --point) {
            const auto& contact = manifold->getContactPoint(point);
            // m_normalWorldOnB points from body 1 towards body 0.
            const auto outward = boxFirst ? -contact.m_normalWorldOnB : contact.m_normalWorldOnB;
            const auto& witness = boxFirst ? contact.m_positionWorldOnA : contact.m_positionWorldOnB;
            if (internal_face::coveredFace(*box, witness, outward, neighbours)) {
                manifold->removeContactPoint(point);
                ++removed;
            }
        }
    }
    return removed;
}
} // namespace articulation
