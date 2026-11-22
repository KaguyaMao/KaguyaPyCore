#pragma once

#include "../../../main/native/articulation/cone_candidate.h"
#include "phase_block_factor.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraint.h"
#include "BulletDynamics/Featherstone/btMultiBody.h"
#include <optional>

namespace material_surface {
inline bool withinPhaseRoundoff(double defect, double scale, size_t terms) {
    return std::isfinite(defect) &&
           std::abs(defect) <= 16 * terms * std::numeric_limits<double>::epsilon() * scale;
}

// At a frozen configuration W_ij = J_i M^-1 J_j^T. Include both signed
// ends, even when the two ends act on the same articulated tree.
inline btScalar phaseResponse(const btMultiBodySolverConstraint& a, const btMultiBodySolverConstraint& b,
                              const btMultiBodyJacobianData& data) {
    btScalar response = 0;
    for (bool firstA : {true, false}) {
        const auto* tree = firstA ? a.m_multiBodyA : a.m_multiBodyB;
        if (!tree) {
            continue;
        }
        const auto i = firstA ? a.m_jacAindex : a.m_jacBindex;
        for (bool firstB : {true, false}) {
            if (tree != (firstB ? b.m_multiBodyA : b.m_multiBodyB)) {
                continue;
            }
            const auto j = firstB ? b.m_jacAindex : b.m_jacBindex;
            for (int k = 0; k < 6 + tree->getNumDofs(); ++k) {
                response += data.m_jacobians[i + k] * data.m_deltaVelocitiesUnitImpulse[j + k];
            }
        }
    }
    return response;
}

struct PhaseEquation {
    double defect;
    double magnitude;
    size_t terms;

    bool balanced() const {
        return withinPhaseRoundoff(defect, magnitude, terms);
    }
};

// Recompute the row equation from the installed velocity deltas in m/s.
inline PhaseEquation installedPhaseEquation(const btMultiBodySolverConstraint& row,
                                             const btMultiBodyJacobianData& data) {
    const btScalar impulse = row.m_appliedImpulse;
    const auto compliance = impulse * row.m_cfm / row.m_jacDiagABInv;
    const auto target = row.m_rhs / row.m_jacDiagABInv;
    PhaseEquation equation{compliance - target, std::abs(compliance) + std::abs(target), 2};
    for (bool first : {true, false}) {
        const auto* tree = first ? row.m_multiBodyA : row.m_multiBodyB;
        if (!tree) {
            continue;
        }
        const auto j = first ? row.m_jacAindex : row.m_jacBindex;
        const auto v = first ? row.m_deltaVelAindex : row.m_deltaVelBindex;
        for (int i = 0; i < 6 + tree->getNumDofs(); ++i) {
            const auto term = data.m_jacobians[j + i] * data.m_deltaVelocities[v + i];
            equation.defect += term;
            equation.magnitude += std::abs(term);
            ++equation.terms;
        }
    }
    return equation;
}

inline void verifyPhaseInstallation(const std::vector<btMultiBodySolverConstraint*>& rows,
                                    const btMultiBodyJacobianData& data) {
    for (const auto* row : rows) {
        const btScalar impulse = row->m_appliedImpulse;
        if (impulse < row->m_lowerLimit || impulse > row->m_upperLimit ||
            !installedPhaseEquation(*row, data).balanced()) {
            throw std::domain_error("Installed phase impulses failed the original row equations");
        }
    }
}

inline bool phaseBodyIsPrescribed(const btMultiBodySolverConstraint& row, const btMultiBodyJacobianData& data) {
    for (int body : {row.m_solverBodyIdA, row.m_solverBodyIdB}) {
        if (body >= 0 && !data.m_solverBodyPool->at(body).internalGetInvMass().isZero()) {
            return false;
        }
    }
    return true;
}

inline bool phaseBoundSatisfied(const btMultiBodySolverConstraint& row, const btMultiBodyJacobianData& data) {
    const btScalar impulse = row.m_appliedImpulse;
    if (!(row.m_jacDiagABInv > 0) || !(impulse >= row.m_lowerLimit && impulse <= row.m_upperLimit) ||
        !phaseBodyIsPrescribed(row, data)) {
        return false;
    }
    const auto equation = installedPhaseEquation(row, data);
    return std::isfinite(equation.defect) &&
           ((impulse == row.m_lowerLimit && equation.defect >= 0) ||
            (impulse == row.m_upperLimit && equation.defect <= 0) || equation.balanced());
}

inline bool phaseFrictionSatisfied(const btMultiBodySolverConstraint& first, const btMultiBodySolverConstraint& second,
                                   double normalImpulse, const btMultiBodyJacobianData& data) {
    if (first.m_friction != second.m_friction || !(first.m_friction >= 0) ||
        !phaseBodyIsPrescribed(first, data) || !phaseBodyIsPrescribed(second, data)) {
        return false;
    }
    const double radius = first.m_friction * normalImpulse;
    const double a = first.m_appliedImpulse;
    const double b = second.m_appliedImpulse;
    const double norm = std::hypot(a, b);
    if (!(norm <= radius) || !std::isfinite(radius)) {
        return false;
    }
    if (radius == 0) {
        return true;
    }
    if (!(first.m_jacDiagABInv > 0 && second.m_jacDiagABInv > 0)) {
        return false;
    }
    const auto x = installedPhaseEquation(first, data);
    const auto y = installedPhaseEquation(second, data);
    if (x.balanced() && y.balanced()) {
        return true;
    }

    // Sliding lies on the disk boundary and opposes the installed slip.
    const double cross = a * y.defect - b * x.defect;
    const double crossScale = std::abs(a) * y.magnitude + std::abs(b) * x.magnitude;
    return withinPhaseRoundoff(radius - norm, radius, 2) &&
           a * x.defect + b * y.defect < 0 &&
           withinPhaseRoundoff(cross, crossScale, x.terms + y.terms + 2);
}

// Candidate impulses for cold rows against prescribed rigid supports. Bounds
// and every original equation are checked before the caller installs a load.
inline std::optional<std::vector<double>> phaseBlockCandidate(
        const std::vector<btMultiBodySolverConstraint*>& rows, const btMultiBodyJacobianData& data,
        int budget, int& updates) {
    const size_t n = rows.size();
    std::vector<double> matrix(n * n);
    std::vector<double> rhs(n);
    for (size_t i = 0; i < n; ++i) {
        const auto& row = *rows[i];
        if (!(row.m_jacDiagABInv > 0) || row.m_appliedImpulse != 0) {
            return std::nullopt;
        }
        if (!phaseBodyIsPrescribed(row, data)) {
            return std::nullopt;
        }
        rhs[i] = row.m_rhs / row.m_jacDiagABInv;
        for (size_t j = 0; j < n; ++j) {
            matrix[i * n + j] = phaseResponse(row, *rows[j], data);
        }
        matrix[i * n + i] += row.m_cfm / row.m_jacDiagABInv;
    }
    // Identical hard contact response rows determine a sum. Their separately
    // evaluated velocity targets can differ by roundoff. Seed the candidate on
    // one row and check every original target before installing the solution.
    std::vector<size_t> independent;
    for (size_t i = 0; i < n; ++i) {
        const auto duplicate = [&](size_t j) {
            return !rows[i]->m_orgConstraint && !rows[j]->m_orgConstraint &&
                   withinPhaseRoundoff(rhs[i] - rhs[j], std::abs(rhs[i]) + std::abs(rhs[j]), n) &&
                   std::equal(matrix.begin() + i * n, matrix.begin() + (i + 1) * n, matrix.begin() + j * n);
        };
        if (std::none_of(independent.begin(), independent.end(), duplicate)) {
            independent.push_back(i);
        }
    }
    std::vector<double> reduced;
    std::vector<double> target;
    for (size_t i : independent) {
        target.push_back(rhs[i]);
        for (size_t j : independent) {
            reduced.push_back(matrix[i * n + j]);
        }
    }
    std::vector<double> solution;
    ++updates;
    auto enclosed = enclosedPhaseSolution(reduced, target);
    if (enclosed) {
        solution = std::move(*enclosed);
    } else {
        if (updates >= budget) {
            return std::nullopt;
        }
        ++updates;
        if (!articulation_cone::cholesky(std::move(reduced), target, solution)) {
            return std::nullopt;
        }
    }
    // Minimize each row in absolute impulse coordinates. Its own old
    // impulse is absent from the off-diagonal sum. This avoids counting
    // the rounding error of subtracting the same diagonal response twice.
    // A sweep converges only when *every* stored impulse is unchanged.
    bool stationary = enclosed.has_value();
    while (updates < budget && !stationary) {
        ++updates;
        stationary = true;
        for (size_t k = 0; k < independent.size(); ++k) {
            const size_t i = independent[k];
            double other = rhs[i];
            for (size_t m = 0; m < independent.size(); ++m) {
                if (k != m) {
                    other = std::fma(-matrix[i * n + independent[m]], solution[m], other);
                }
            }
            const double next = other / matrix[i * n + i];
            stationary &= next == solution[k];
            solution[k] = next;
        }
    }
    if (!stationary) {
        return std::nullopt;
    }
    std::vector<double> impulses(n, 0);
    for (size_t i = 0; i < solution.size(); ++i) {
        impulses[independent[i]] = solution[i];
    }
    for (size_t i = 0; i < n; ++i) {
        if (impulses[i] < rows[i]->m_lowerLimit || impulses[i] > rows[i]->m_upperLimit) {
            return std::nullopt;
        }
        double defect = -rhs[i];
        double scale = std::abs(rhs[i]);
        for (size_t j = 0; j < n; ++j) {
            const double term = matrix[i * n + j] * impulses[j];
            defect += term;
            scale += std::abs(term);
        }
        if (!withinPhaseRoundoff(defect, scale, n)) {
            return std::nullopt;
        }
    }
    return impulses;
}
} // namespace material_surface
