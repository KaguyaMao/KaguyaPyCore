#pragma once

#include "BulletDynamics/ConstraintSolver/btGeneric6DofSpring2Constraint.h"
#include "finite_capture.h"
#include "implicit_spring.h"
#include "swept_prismatic_limit.h"
#include <memory>
#include <optional>

namespace material_surface {

struct RigidJointResult {
    btTypedConstraint& joint;
    btScalar impulse;
    bool enabled;
    std::optional<btJointFeedback> feedback;

    void install() const {
        joint.internalSetAppliedImpulse(impulse);
        joint.setEnabled(enabled);
        if (feedback) {
            *joint.getJointFeedback() = *feedback;
        }
    }
};

// Use Bullet's original row assembly with detached bodies. Copy the motor
// parameters and the per-axis flags that select explicit ERP/CFM overrides.
class PhaseRigidJoint final : public btGeneric6DofSpring2Constraint {
    btGeneric6DofSpring2Constraint& source;
    btJointFeedback feedback;

public:
    PhaseRigidJoint(btGeneric6DofSpring2Constraint& original, btRigidBody& a, btRigidBody& b)
        : btGeneric6DofSpring2Constraint(a, b, original.getFrameOffsetA(), original.getFrameOffsetB(),
                                       original.getRotationOrder()), source(original) {
        *getTranslationalLimitMotor() = *source.getTranslationalLimitMotor();
        for (int axis = 0; axis < 3; ++axis) {
            *getRotationalLimitMotor(axis) = *source.getRotationalLimitMotor(axis);
        }
        m_flags = source.*(&PhaseRigidJoint::m_flags);
        setBreakingImpulseThreshold(source.getBreakingImpulseThreshold());
        setOverrideNumSolverIterations(source.getOverrideNumSolverIterations());
        if (const auto* originalFeedback = source.getJointFeedback()) {
            feedback = *originalFeedback;
            setJointFeedback(&feedback);
        }
    }

    RigidJointResult result() {
        return {source, internalGetAppliedImpulse(), isEnabled(),
                getJointFeedback() ? std::optional(feedback) : std::nullopt};
    }
};

inline std::unique_ptr<btMultiBodyConstraint> copyPhaseConstraint(btMultiBodyConstraint& original,
                                                                 btMultiBody& a, btMultiBody* b,
                                                                 btRigidBody* anchor) {
    std::unique_ptr<btMultiBodyConstraint> result;
    if (auto* capture = dynamic_cast<FiniteCapture*>(&original)) {
        std::unique_ptr<FiniteCapture> copy;
        if (b) {
            copy = std::make_unique<FiniteCapture>(&a, capture->getLinkA(), b, capture->getLinkB(),
                                                   capture->pivotA(), capture->getPivotInB());
        } else if (anchor) {
            copy = std::make_unique<FiniteCapture>(&a, capture->getLinkA(), anchor,
                                                   capture->pivotA(), capture->getPivotInB());
        } else {
            throw std::domain_error("Phase capture anchor is not present");
        }
        copy->stiffness = capture->stiffness;
        copy->damping = capture->damping;
        copy->compliant = capture->compliant;
        if (const auto& tangent = capture->tangentAnchor()) {
            copy->setTangentAnchor(*tangent);
        }
        result = std::move(copy);
    } else if (auto* spring = dynamic_cast<ImplicitSpring*>(&original)) {
        auto copy = std::make_unique<ImplicitSpring>(&a, spring->getLinkA());
        copy->force = spring->force;
        copy->stiffness = spring->stiffness;
        copy->damping = spring->damping;
        copy->maxForce = spring->maxForce;
        copy->restPosition = spring->restPosition;
        copy->finalizeMultiDof();
        result = std::move(copy);
    } else if (const auto* stop = dynamic_cast<const SweptPrismaticLimit*>(&original)) {
        auto copy = std::make_unique<SweptPrismaticLimit>(&a, stop->getLinkA(),
                                                          stop->getLowerBound(), stop->getUpperBound());
        copy->finalizeMultiDof();
        result = std::move(copy);
    } else {
        throw std::domain_error("Unsupported additional phase constraint");
    }
    result->setMaxAppliedImpulse(original.getMaxAppliedImpulse());
    return result;
}

} // namespace material_surface
