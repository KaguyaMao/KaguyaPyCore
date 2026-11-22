#pragma once

#include "material_contact_collider.h"
#include "BulletDynamics/Featherstone/btMultiBodySolverConstraint.h"

namespace material_surface {
inline bool materialContact(const btMultiBodySolverConstraint& row) {
    return (row.m_multiBodyA && ContactCollider::lookup(*row.m_multiBodyA, row.m_linkA)) ||
           (row.m_multiBodyB && ContactCollider::lookup(*row.m_multiBodyB, row.m_linkB));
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
