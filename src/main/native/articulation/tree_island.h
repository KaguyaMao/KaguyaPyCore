#pragma once
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"

namespace articulation {
// Bullet unites the dynamic colliders of each articulated tree before it
// assigns constraint islands. A material owner may have no collider itself.
inline int treeIsland(int original, const btMultiBody* tree) {
    if (original >= 0 || !tree) return original;
    for (int link = -1; link < tree->getNumLinks(); ++link) {
        const auto* collider = link < 0 ? tree->getBaseCollider() : tree->getLinkCollider(link);
        if (collider && !collider->isStaticOrKinematicObject() && collider->getIslandTag() >= 0) {
            return collider->getIslandTag();
        }
    }
    return original;
}
}
