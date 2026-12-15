#pragma once

#include "../../../test/native/articulation/material_contact_collider.h"
#include "BulletDynamics/Featherstone/btMultiBodySolverConstraint.h"

namespace material_surface {
inline bool materialContact(const btMultiBodySolverConstraint& row) {
    return (row.m_multiBodyA && ContactCollider::lookup(*row.m_multiBodyA, row.m_linkA)) ||
           (row.m_multiBodyB && ContactCollider::lookup(*row.m_multiBodyB, row.m_linkB));
}

inline std::optional<ContactMotion> relativeContactMotion(const btManifoldPoint& point,
                                                          btMultiBody* a, int linkA,
                                                          btMultiBody* b, int linkB) {
    // Speculative rows prevent penetration across a gap. Traction requires an installed contact.
    if (point.getDistance() > 0 || point.m_combinedFriction <= 0) {
        return std::nullopt;
    }
    const auto* first = a ? ContactCollider::lookup(*a, linkA) : nullptr;
    const auto* second = b ? ContactCollider::lookup(*b, linkB) : nullptr;
    const auto* motionA = first && first->contactMotion() ? &*first->contactMotion() : nullptr;
    const auto* motionB = second && second->contactMotion() ? &*second->contactMotion() : nullptr;
    if (motionA && motionB) {
        return ContactMotion{motionA->velocity - motionB->velocity,
                             btMin(motionA->frictionLimit, motionB->frictionLimit)};
    }
    if (motionA) {
        return *motionA;
    }
    if (motionB) {
        return ContactMotion{-motionB->velocity, motionB->frictionLimit};
    }
    return std::nullopt;
}

inline void scaleDiskRows(btMultiBodySolverConstraint& first, btMultiBodySolverConstraint& second) {
    const auto a = first.m_jacDiagABInv;
    const auto b = second.m_jacDiagABInv;
    if (!(a > 0 && b > 0)) return;
    // Bullet stores omega / D_ii. A common 2*omega/trace(D) keeps the
    // Euclidean Coulomb projection aligned with velocity for unequal masses.
    const auto step = 2 / (1 / a + 1 / b);
    for (auto* row : {&first, &second}) {
        const auto ratio = step / row->m_jacDiagABInv;
        row->m_rhs *= ratio;
        row->m_cfm *= ratio;
        row->m_jacDiagABInv = step;
    }
}
}
