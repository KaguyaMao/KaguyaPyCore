#pragma once

#include "BulletDynamics/Featherstone/btMultiBody.h"
#include <vector>

namespace material_surface {
struct SliderBodyMotion {
    btVector3 position;
    btVector3 velocity;
    btVector3 spin; // Angular momentum about this body's own COM, in world axes.
    double mass;
};

inline std::vector<SliderBodyMotion> sliderBodies(const btMultiBody& tree) {
    std::vector<btVector3> omega(tree.getNumLinks() + 1);
    std::vector<btVector3> velocity(omega.size());
    tree.compTreeLinkVelocities(omega.data(), velocity.data());
    std::vector<SliderBodyMotion> result;
    for (int link = -1; link < tree.getNumLinks(); ++link) {
        const auto inertia = link < 0 ? tree.getBaseInertia() : tree.getLinkInertia(link);
        const auto mass = link < 0 ? tree.getBaseMass() : tree.getLinkMass(link);
        const auto spin = tree.localDirToWorld(link, inertia * omega[link + 1]);
        result.push_back({tree.localPosToWorld(link, btVector3(0, 0, 0)),
                          tree.localDirToWorld(link, velocity[link + 1]), spin, mass});
    }
    return result;
}

// The first six entries are angular and linear momentum about a common
// fixed origin. Each independent slider carries its wheel's axial momentum.
inline std::vector<double> sliderMomentum(const btMultiBody& tree, const btVector3& origin) {
    const auto bodies = sliderBodies(tree);
    std::vector<double> result(6 + tree.getNumDofs());
    for (size_t i = 0; i < bodies.size(); ++i) {
        const auto linear = bodies[i].mass * bodies[i].velocity;
        const auto angular = bodies[i].spin + (bodies[i].position - origin).cross(linear);
        for (int axis = 0; axis < 3; ++axis) {
            result[axis] += angular[axis];
            result[3 + axis] += linear[axis];
        }
        if (i > 0 && tree.getLink(int(i) - 1).m_dofCount) {
            const int link = int(i) - 1;
            const auto& slider = tree.getLink(link);
            result[6 + slider.m_dofOffset] = tree.localDirToWorld(link, slider.getAxisBottom(0)).dot(linear);
        }
    }
    return result;
}
} // namespace material_surface
