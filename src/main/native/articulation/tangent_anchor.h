#pragma once

#include "BulletDynamics/Featherstone/btMultiBody.h"
#include "tangent_junction.h"
#include <vector>

namespace articulation {
struct TangentAnchor {
    int frameLink;
    std::array<int, 3> centerLinks;
    std::array<btScalar, 3> radii;

    struct State {
        btTransform frame;
        std::array<btVector3, 3> centers;
        TangentJunction junction;

        btVector3 position() const { return frame * junction.point; }

        // Conservation of moment about the frame origin gives the extra
        // frame couple. A wheel receives force at its centre, hence no spin torque.
        template<class Apply>
        void transpose(const TangentAnchor& anchor, const btVector3& worldForce, Apply apply) const {
            const auto local = frame.getBasis().transpose() * worldForce;
            const auto forces = junction.reaction(local);
            auto moment = junction.point.cross(local);
            for (int i = 0; i < 3; ++i) {
                apply(anchor.centerLinks[i], frame * centers[i], frame.getBasis() * forces[i], btVector3(0, 0, 0));
                moment -= centers[i].cross(forces[i]);
            }
            apply(anchor.frameLink, frame.getOrigin(), btVector3(0, 0, 0), frame.getBasis() * moment);
        }
    };

    State evaluate(const btMultiBody& tree) const {
        const btVector3 zero(0, 0, 0);
        const btTransform frame(tree.localFrameToWorld(frameLink, btMatrix3x3::getIdentity()),
                                tree.localPosToWorld(frameLink, zero));
        std::array<btVector3, 3> centers;
        for (int i = 0; i < 3; ++i) {
            centers[i] = frame.invXform(tree.localPosToWorld(centerLinks[i], zero));
        }
        return {frame, centers, TangentJunction::evaluate(centers, radii)};
    }

    std::vector<btScalar> row(btMultiBody& tree, const State& state, const btVector3& direction,
                              btMultiBodyJacobianData& data) const {
        const int count = 6 + tree.getNumDofs();
        std::vector<btScalar> result(count, 0);
        std::vector<btScalar> part(count);
        state.transpose(*this, direction, [&](int link, const auto& point, const auto& force, const auto& torque) {
            tree.fillConstraintJacobianMultiDof(link, point, torque, force, part.data(),
                                                data.scratch_r, data.scratch_v, data.scratch_m);
            // Pinned Bullet omits the angular wrench on planar ancestors.
            // Only the frame couple has a torque, and its linear force is zero.
            if (torque.length2() > 0) {
                for (int ancestor = link; ancestor >= 0; ancestor = tree.getParent(ancestor)) {
                    const auto& joint = tree.getLink(ancestor);
                    if (joint.m_jointType == btMultibodyLink::ePlanar) {
                        part[6 + joint.m_dofOffset] = tree.localDirToWorld(ancestor, joint.getAxisTop(0)).dot(torque);
                    }
                }
            }
            for (int i = 0; i < count; ++i) result[i] += part[i];
        });
        return result;
    }
};
}
