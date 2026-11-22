// Detached normal-impact trial at one fixed physical configuration. The caller
// supplies a positive-definite generalized inertia and work-conjugate rows.
// This does not select collision time, advance time, project a solved velocity,
// or replace the still-unfinished continuous-force/contact integration.
#pragma once

#include "implicit_planar.h"

namespace normal_impact {

struct Trial {
    std::vector<double> impulse;       // N s for unit-normal point rows
    std::vector<double> velocity;      // generalized post-impact velocities
    std::vector<double> normalBefore;  // m/s
    std::vector<double> normalAfter;   // m/s
    double residual = 0;               // complementarity defect in m/s
    double work = 0;                   // impulse times mean velocity, J
    double energyError = 0;            // independent kinetic change minus work, J
    int updates = 0;
};

// Solve a consistent positive-semidefinite active subsystem, retaining all
// original equations for final validation. Diagonal scaling precedes RREF;
// dependent impulse coordinates are set to zero, never erased from the LCP.
inline std::vector<double> activeSolution(const std::vector<double>& response,
                                         const std::vector<double>& rhs,
                                         const std::vector<size_t>& active) {
    const size_t rows = rhs.size();
    const size_t count = active.size();
    std::vector<double> scale(count);
    std::vector<double> matrix(count * (count + 1), 0);
    for (size_t row = 0; row < count; ++row) {
        const double diagonal = response[active[row] * rows + active[row]];
        if (!(diagonal > 0)) {
            throw std::runtime_error("Normal impact has an unresolved zero-rank approach");
        }
        scale[row] = 1 / std::sqrt(diagonal);
    }
    for (size_t row = 0; row < count; ++row) {
        for (size_t column = 0; column < count; ++column) {
            matrix[row * (count + 1) + column] =
                response[active[row] * rows + active[column]] * scale[row] * scale[column];
        }
        matrix[row * (count + 1) + count] = rhs[active[row]] * scale[row];
    }
    std::vector<size_t> pivots;
    size_t rank = 0;
    for (size_t column = 0; column < count; ++column) {
        size_t pivot = rank;
        for (size_t row = rank; row < count; ++row) {
            if (std::abs(matrix[row * (count + 1) + column]) >
                std::abs(matrix[pivot * (count + 1) + column])) {
                pivot = row;
            }
        }
        // This is a dimensionless rank decision only. Original unscaled
        // complementarity and kinetic work still govern trial acceptance.
        if (std::abs(matrix[pivot * (count + 1) + column]) < 1e-12) {
            continue;
        }
        for (size_t entry = 0; entry <= count; ++entry) {
            std::swap(matrix[pivot * (count + 1) + entry],
                      matrix[rank * (count + 1) + entry]);
        }
        for (size_t row = rank + 1; row < count; ++row) {
            const double factor = matrix[row * (count + 1) + column] /
                                  matrix[rank * (count + 1) + column];
            for (size_t entry = column; entry <= count; ++entry) {
                matrix[row * (count + 1) + entry] -=
                    factor * matrix[rank * (count + 1) + entry];
            }
        }
        pivots.push_back(column);
        ++rank;
        if (rank == count) {
            break;
        }
    }
    std::vector<double> result(count, 0);
    for (size_t row = rank; row-- > 0;) {
        const size_t column = pivots[row];
        double value = matrix[row * (count + 1) + count];
        for (size_t entry = column + 1; entry < count; ++entry) {
            value -= matrix[row * (count + 1) + entry] * result[entry];
        }
        result[column] = value / matrix[row * (count + 1) + column];
    }
    for (size_t entry = 0; entry < count; ++entry) {
        result[entry] *= scale[entry];
    }
    return result;
}

inline double kinetic(const std::vector<double>& inertia, const std::vector<double>& velocity) {
    double result = 0;
    for (size_t row = 0; row < velocity.size(); ++row) {
        for (size_t column = 0; column < velocity.size(); ++column) {
            result += .5 * velocity[row] * inertia[row * velocity.size() + column] * velocity[column];
        }
    }
    return result;
}

inline Trial solve(const std::vector<double>& inertia,
                   const std::vector<double>& before,
                   const std::vector<double>& jacobian,
                   double restitution) {
    const size_t dofs = before.size();
    if (dofs == 0 || inertia.size() != dofs * dofs || jacobian.size() % dofs != 0 ||
        !std::isfinite(restitution) || restitution < 0 || restitution > 1 ||
        !std::isfinite(implicit_planar::norm(inertia)) ||
        !std::isfinite(implicit_planar::norm(before)) ||
        !std::isfinite(implicit_planar::norm(jacobian))) {
        throw std::invalid_argument("Finite impact metric, state, rows and restitution in [0,1] required");
    }
    const size_t rows = jacobian.size() / dofs;
    std::vector<std::vector<double>> delta(rows);
    std::vector<double> response(rows * rows, 0);
    std::vector<double> rhs(rows, 0);
    Trial trial;
    trial.velocity = before;
    trial.impulse.resize(rows, 0);
    trial.normalBefore.resize(rows, 0);
    trial.normalAfter.resize(rows, 0);
    for (size_t row = 0; row < rows; ++row) {
        const std::vector<double> load(jacobian.begin() + row * dofs,
                                       jacobian.begin() + (row + 1) * dofs);
        delta[row] = implicit_planar::linear(inertia, load);
        for (size_t dof = 0; dof < dofs; ++dof) {
            trial.normalBefore[row] += load[dof] * before[dof];
        }
        rhs[row] = -(1 + restitution) * trial.normalBefore[row];
    }
    for (size_t row = 0; row < rows; ++row) {
        for (size_t column = 0; column < rows; ++column) {
            for (size_t dof = 0; dof < dofs; ++dof) {
                response[row * rows + column] += jacobian[row * dofs + dof] * delta[column][dof];
            }
        }
    }
    std::vector<bool> free(rows, false);
    bool accepted = false;
    for (trial.updates = 0; trial.updates < 20; ++trial.updates) {
        std::vector<double> gradient(rows, 0);
        trial.residual = 0;
        int release = -1;
        double worst = 1e-8;
        for (size_t row = 0; row < rows; ++row) {
            gradient[row] = -rhs[row];
            for (size_t column = 0; column < rows; ++column) {
                gradient[row] += response[row * rows + column] * trial.impulse[column];
            }
            trial.residual = std::max(trial.residual, std::abs(std::min(
                response[row * rows + row] * trial.impulse[row], gradient[row])));
            if (!free[row] && -gradient[row] > worst) {
                worst = -gradient[row];
                release = int(row);
            }
        }
        if (trial.residual <= 1e-8) {
            accepted = true;
            break;
        }
        if (release >= 0) {
            free[release] = true;
        }
        std::vector<size_t> active;
        for (size_t row = 0; row < rows; ++row) {
            if (free[row]) {
                active.push_back(row);
            }
        }
        const auto solution = activeSolution(response, rhs, active);
        double fraction = 1;
        int bound = -1;
        for (size_t row = 0; row < active.size(); ++row) {
            const size_t owner = active[row];
            const double direction = solution[row] - trial.impulse[owner];
            if (direction < 0 && -trial.impulse[owner] / direction < fraction) {
                fraction = -trial.impulse[owner] / direction;
                bound = int(owner);
            }
        }
        for (size_t row = 0; row < active.size(); ++row) {
            const size_t owner = active[row];
            trial.impulse[owner] += fraction * (solution[row] - trial.impulse[owner]);
        }
        if (bound >= 0) {
            trial.impulse[bound] = 0;
            free[bound] = false;
        }
    }
    if (!accepted) {
        throw std::runtime_error("Normal impact trial rejected within twenty active-set updates");
    }
    for (size_t row = 0; row < rows; ++row) {
        for (size_t dof = 0; dof < dofs; ++dof) {
            trial.velocity[dof] += delta[row][dof] * trial.impulse[row];
        }
    }
    for (size_t row = 0; row < rows; ++row) {
        for (size_t dof = 0; dof < dofs; ++dof) {
            trial.normalAfter[row] += jacobian[row * dofs + dof] * trial.velocity[dof];
        }
        trial.work += .5 * (trial.normalBefore[row] + trial.normalAfter[row]) * trial.impulse[row];
    }
    trial.energyError = std::abs(kinetic(inertia, trial.velocity) - kinetic(inertia, before) - trial.work);
    if (!std::isfinite(trial.energyError) || !std::isfinite(trial.work) ||
        trial.energyError > 1e-6 || trial.work > 1e-6) {
        throw std::runtime_error("Normal impact trial rejected kinetic work audit");
    }
    return trial;
}

} // namespace normal_impact
