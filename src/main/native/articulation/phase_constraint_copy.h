#pragma once

#include "finite_capture.h"
#include "implicit_spring.h"
#include <memory>

namespace material_surface {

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
    } else {
        throw std::domain_error("Unsupported additional phase constraint");
    }
    result->setMaxAppliedImpulse(original.getMaxAppliedImpulse());
    return result;
}

} // namespace material_surface
