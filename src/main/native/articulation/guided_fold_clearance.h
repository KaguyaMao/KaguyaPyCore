#pragma once

#include <unordered_set>

#include "BulletCollision/BroadphaseCollision/btDbvt.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "material_span_hull.h"

namespace material_surface {
// The supported guide stays straight and its two outer points are stationary.
// Bound the entire interval: either section may occupy the full guide after
// a stop. The support box translates without rotation between authored poses.
inline btDbvtAabbMm guidedSweep(const btVector3& start, const btVector3& end, btScalar sectionRadius,
                                const btRigidBody& support, const btTransform& initial,
                                const btVector3& displacement) {
    auto bounds = btDbvtAabbMm::FromMM(start, start);
    bounds.SignedExpand(end - start);
    bounds.Expand(btVector3(sectionRadius, sectionRadius, sectionRadius));
    btVector3 low, high;
    support.getCollisionShape()->getAabb(initial, low, high);
    auto movingBox = btDbvtAabbMm::FromMM(low, high);
    movingBox.SignedExpand(displacement);
    btDbvtAabbMm combined;
    Merge(bounds, movingBox, combined);
    return combined;
}

// Unconstrained rigid body before its first collision. The enclosing sphere
// covers every orientation. |v| h + |a| h² bounds Bullet's end-rate transport
// including external force and gravity in m; damping can only reduce travel.
inline btDbvtAabbMm freeRigidSweep(const btRigidBody& body, btScalar dt) {
    const auto radius = body.getCollisionShape()->getAngularMotionDisc();
    const auto acceleration = body.getTotalForce().absolute() * body.getInvMass()
                            + (body.getGravity() * body.getLinearFactor()).absolute();
    const auto speed = body.getLinearVelocity().absolute() + body.getPushVelocity().absolute();
    const auto center = body.getCenterOfMassPosition();
    auto bounds = btDbvtAabbMm::FromMM(center, center);
    bounds.Expand(btVector3(radius, radius, radius) + dt * (speed + dt * acceleration));
    return bounds;
}

inline bool independentFreeBodies(btMultiBodyDynamicsWorld& world, const btMultiBodyLinkCollider& left,
                                  const btMultiBodyLinkCollider& right, const std::vector<const btCollisionObject*>& supports,
                                  const btDbvtAabbMm& guide, btScalar dt,
                                  std::unordered_set<const btCollisionObject*>& isolatedTerrain) {
    const btVector3 padding(gContactBreakingThreshold, gContactBreakingThreshold, gContactBreakingThreshold);
    std::vector<btDbvtAabbMm> occupied{guide};
    occupied.front().Expand(padding);
    for (int i = 0; i < world.getNumCollisionObjects(); ++i) {
        const auto* object = world.getCollisionObjectArray()[i];
        if (object == &left || object == &right ||
            std::find(supports.begin(), supports.end(), object) != supports.end()) {
            continue;
        }
        const auto* body = btRigidBody::upcast(object);
        if (!body) {
            // Admitted suspension links have empty collision shapes. Their
            // constraints and impulses are checked by GuidedFoldSuspension.
            const auto* link = btMultiBodyLinkCollider::upcast(object);
            if (link && object->getCollisionShape()->getShapeType() == EMPTY_SHAPE_PROXYTYPE &&
                link->m_multiBody != left.m_multiBody) {
                continue;
            }
            return false;
        }
        if (body->isStaticObject() && !body->isKinematicObject()) {
            isolatedTerrain.insert(body);
            continue;
        }
        if (body->isKinematicObject()) {
            return false;
        }
        auto swept = freeRigidSweep(*body, dt);
        swept.Expand(padding);
        requireFinite(swept.Mins());
        requireFinite(swept.Maxs());
        for (const auto& prior : occupied) {
            if (Intersect(swept, prior)) {
                return false;
            }
        }
        occupied.push_back(swept);
    }
    // Static objects can touch each other. Only a possible interaction with
    // the guide or a moving body invalidates the isolation proof.
    for (const auto* terrain : isolatedTerrain) {
        btVector3 low, high;
        terrain->getCollisionShape()->getAabb(terrain->getWorldTransform(), low, high);
        requireFinite(low);
        requireFinite(high);
        auto bounds = btDbvtAabbMm::FromMM(low - padding, high + padding);
        for (const auto& moving : occupied) {
            if (Intersect(bounds, moving)) {
                return false;
            }
        }
    }
    return true;
}
} // namespace material_surface
