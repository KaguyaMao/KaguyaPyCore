#pragma once

#include "floating_slider_phase.h"
#include "material_island_step.h"

namespace material_surface {
// One independent prismatic tree sharing the fixed guide's closed normal row.
// The phase tree is detached until its entire trajectory and limit are accepted.
class FloatingFoldSuspension {
    btMultiBody& source;
    std::unique_ptr<btMultiBody> trial;
    std::vector<SliderCapture> captures;
    std::vector<SliderSpring> springs;
    std::vector<int> captureRows;
    std::vector<int> springRows;
    std::vector<int> captureSigns;
    std::vector<double> integrated;
    const btVector3 origin;

    void forward() {
        btAlignedObjectArray<btQuaternion> rotations;
        btAlignedObjectArray<btVector3> origins;
        trial->forwardKinematics(rotations, origins);
    }

public:
    explicit FloatingFoldSuspension(btMultiBody& tree)
        : source(tree), trial(articulation::inertiaSnapshot(tree)),
          integrated(sliderMomentum(tree, tree.getBasePos())), origin(tree.getBasePos()) {
        // inertiaSnapshot copies inertial coordinates. This detached tree also
        // supplies the physical inputs checked by the finite-duration solver.
        trial->setLinearDamping(tree.getLinearDamping());
        trial->setAngularDamping(tree.getAngularDamping());
        trial->addBaseForce(tree.getBaseForce());
        trial->addBaseTorque(tree.getBaseTorque());
        trial->useRK4Integration(tree.isUsingRK4Integration());
    }

    void capture(int index, FiniteCapture& row, btMultiBody& guide) {
        const bool guideFirst = row.getMultiBodyA() == &guide;
        const auto anchor = guide.localPosToWorld(0, guideFirst ? row.pivotA() : row.getPivotInB());
        captures.push_back({guideFirst ? row.getLinkB() : row.getLinkA(),
                            guideFirst ? row.getPivotInB() : row.pivotA(), anchor,
                            row.stiffness, row.damping, row.getMaxAppliedImpulse(), row.tangentAnchor()});
        captureRows.push_back(index);
        captureSigns.push_back(guideFirst ? 1 : -1);
    }

    void spring(int index, const ImplicitSpring& row) {
        if (!row.restPosition) {
            throw std::domain_error("Floating suspension requires the spring rest coordinate");
        }
        springs.push_back({row.getLinkA(), *row.restPosition, row.stiffness, row.damping, row.maxForce});
        springRows.push_back(index);
    }

    SliderPhaseResult advance(const btVector3& gravity, const btVector3& normal, double guideWeight,
                              double interval, int budget, std::optional<SlidingArrival> arrival,
                              AttachmentResult& feedback) {
        forward();
        FloatingSliderPhase solver(*trial, captures, springs, gravity, normal, guideWeight);
        auto phase = solver.solve(interval, budget, arrival);
        const auto before = sliderBodies(*trial);
        std::vector<btVector3> loads;
        std::vector<btVector3> axes;
        btVector3 torque(0, 0, 0);
        for (const auto& body : before) {
            loads.push_back(body.mass * phase.duration * gravity);
        }
        for (int link = 0; link < trial->getNumLinks(); ++link) {
            axes.push_back(trial->localDirToWorld(link, trial->getLink(link).getAxisBottom(0)));
        }
        for (size_t i = 0; i < captures.size(); ++i) {
            const auto& row = captures[i];
            row.distribute(*trial, phase.captures[i], [&](int owner, const auto& at, const auto& load, const auto& couple) {
                loads[owner + 1] += load;
                torque += (at - before[owner + 1].position).cross(load) + couple;
            });
            const auto applied = captureSigns[i] * phase.captures[i];
            feedback.impulses.push_back({captureRows[i], {applied.x(), applied.y(), applied.z()}});
        }
        for (size_t i = 0; i < springs.size(); ++i) {
            integrated[6 + trial->getLink(springs[i].link).m_dofOffset] += phase.springs[i];
            feedback.impulses.push_back({springRows[i], {phase.springs[i]}});
        }
        phase.state.apply(*trial);
        forward();
        const auto after = sliderBodies(*trial);
        for (size_t i = 0; i < before.size(); ++i) {
            for (int axis = 0; axis < 3; ++axis) {
                integrated[3 + axis] += loads[i][axis];
            }
            torque += (before[i].position - origin).cross(loads[i]);
            if (i > 0 && trial->getLink(int(i) - 1).m_dofCount) {
                const auto& slider = trial->getLink(int(i) - 1);
                const auto endAxis = trial->localDirToWorld(int(i) - 1, slider.getAxisBottom(0));
                integrated[6 + slider.m_dofOffset] += axes[i - 1].dot(loads[i]) +
                        (endAxis - axes[i - 1]).dot(after[i].mass * after[i].velocity);
            }
        }
        for (int axis = 0; axis < 3; ++axis) {
            integrated[axis] += torque[axis];
        }
        return phase;
    }

    void finish(MaterialTreeLoad& load, double dt) const {
        const auto measured = sliderMomentum(*trial, origin);
        auto frozen = articulation::inertiaSnapshot(source);
        frozen->setBaseVel(trial->getBaseVel());
        frozen->setBaseOmega(trial->getBaseOmega());
        for (int link = 0; link < source.getNumLinks(); ++link) {
            if (!source.getLink(link).m_dofCount) {
                continue;
            }
            frozen->setJointVel(link, trial->getJointVel(link));
            load.transportRate[6 + source.getLink(link).m_dofOffset] =
                    (trial->getJointPos(link) - source.getJointPos(link)) / dt;
        }
        const auto frozenMomentum = sliderMomentum(*frozen, origin);
        for (size_t i = 0; i < integrated.size(); ++i) {
            if (std::abs(integrated[i] - measured[i]) > 1e-12) {
                throw std::domain_error("Integrated floating suspension impulse failed momentum transport");
            }
            load.floatingMomentum.push_back(integrated[i] + (frozenMomentum[i] - measured[i]));
        }
        const auto linear = (trial->getBasePos() - source.getBasePos()) / dt;
        auto rotation = trial->getWorldToBaseRot().inverse() * source.getWorldToBaseRot();
        if (rotation.w() < 0) {
            rotation = -rotation;
        }
        const btVector3 vector(rotation.x(), rotation.y(), rotation.z());
        const auto length = vector.length();
        const auto angle = 2 * std::atan2(length, rotation.w());
        if (angle > SIMD_PI / 4) {
            throw std::domain_error("Suspended rotation exceeds Bullet single-step transport range");
        }
        const auto angular = length > 0 ? vector * (angle / (length * dt)) : btVector3(0, 0, 0);
        for (int axis = 0; axis < 3; ++axis) {
            load.transportRate[axis] = angular[axis];
            load.transportRate[3 + axis] = linear[axis];
        }
    }
};
} // namespace material_surface
