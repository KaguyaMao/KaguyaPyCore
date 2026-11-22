#pragma once

#include "btBulletDynamicsCommon.h"
#include "BulletCollision/CollisionShapes/btConvexHullShape.h"
#include <vector>

namespace material_surface {
inline std::vector<double> foldSurfaceState(btDispatcher& dispatcher, const btCollisionObject& left,
                                            const btCollisionObject& right) {
    std::vector<double> result;
    auto append = [&](const btVector3& v) {
        result.insert(result.end(), {v.x(), v.y(), v.z()});
    };
    for (const auto* collider : {&left, &right}) {
        const auto* shape = collider->getCollisionShape();
        if (const auto* compound = dynamic_cast<const btCompoundShape*>(shape)) {
            if (compound->getNumChildShapes() > 1) {
                throw std::logic_error("Expected one material hull per compound");
            }
            shape = compound->getNumChildShapes() ? compound->getChildShape(0) : nullptr;
        }
        if (shape) {
            const auto* hull = dynamic_cast<const btConvexHullShape*>(shape);
            if (!hull) {
                throw std::logic_error("Expected installed finite hull");
            }
            for (int i = 0; i < hull->getNumPoints(); ++i) {
                append(hull->getUnscaledPoints()[i]);
            }
        }
        append(collider->getBroadphaseHandle()->m_aabbMin);
        append(collider->getBroadphaseHandle()->m_aabbMax);
    }
    for (int i = 0; i < dispatcher.getNumManifolds(); ++i) {
        const auto* manifold = dispatcher.getManifoldByIndexInternal(i);
        result.push_back(manifold->getNumContacts());
        for (int j = 0; j < manifold->getNumContacts(); ++j) {
            const auto& p = manifold->getContactPoint(j);
            append(p.m_localPointA);
            append(p.m_localPointB);
            append(p.m_normalWorldOnB);
            result.insert(result.end(), {p.getDistance(), p.m_appliedImpulse, p.m_appliedImpulseLateral1,
                                          p.m_appliedImpulseLateral2, double(p.getLifeTime())});
        }
    }
    return result;
}
} // namespace material_surface
