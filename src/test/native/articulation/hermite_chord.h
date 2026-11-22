#pragma once

#include "hermite_exponential_path.h"

namespace polynomial_exponential {

// Simultaneous chord correction for a path with polynomial acceleration.
// Each panel equation involves its endpoints and at most one neighbouring
// node. Elimination stays in that band and never advances a physical substep.
class HermiteChord {
    std::size_t dofs;
    std::size_t nodes;
    std::size_t band;
    Vector factors;
    Vector widths;

    double& entry(std::size_t row, std::size_t col) {
        return factors[row * (2 * band + 1) + band + col - row];
    }

public:
    // Tangent rows map [dq,dv] to da. The frozen slope tangent is A*[dv,da].
    HermiteChord(const Vector& times, const Vector& tangent, std::size_t count)
        : dofs(2 * count), nodes(times.size()), band(3 * dofs),
          factors((nodes - 1) * dofs * (2 * band + 1)) {
        if (nodes < 3 || tangent.size() != count * dofs) {
            throw std::invalid_argument("Invalid Hermite chord dimensions");
        }
        Vector slope(count * dofs);
        for (std::size_t i = 0; i < count; ++i) {
            for (std::size_t j = 0; j < dofs; ++j) {
                double value = j >= count ? tangent[i * dofs + j - count] : 0;
                for (std::size_t k = 0; k < count; ++k) {
                    value += tangent[i * dofs + count + k] * tangent[k * dofs + j];
                }
                slope[i * dofs + j] = value;
            }
        }
        for (std::size_t n = 0; n + 1 < nodes; ++n) {
            const double h = times[n + 1] - times[n];
            widths.push_back(h);
            const std::size_t first = std::min(n, nodes - 3);
            Vector basis(36);
            for (std::size_t j = 0; j < 3; ++j) {
                const double u = (times[first + j] - times[n]) / h;
                basis[j * 6] = 1;
                for (std::size_t k = 1; k < 6; ++k) {
                    const double previous = basis[j * 6 + k - 1];
                    basis[j * 6 + k] = u * previous;
                    basis[(j + 3) * 6 + k] = k * previous;
                }
            }
            for (std::size_t i = 0; i < dofs; ++i) {
                const std::size_t row = n * dofs + i;
                entry(row, row) = 1;
                if (n > 0) {
                    entry(row, row - dofs) = -1;
                    if (i < count) {
                        entry(row, row - dofs + count) = -h;
                    }
                }
            }
            for (std::size_t column = 0; column < 6; ++column) {
                const std::size_t source = first + column % 3;
                if (source == 0) {
                    continue; // fixed initial condition
                }
                Vector unit(6);
                unit[column] = column < 3 ? 1 : h;
                const auto polynomial = implicit_planar::linear(basis, std::move(unit));
                double velocityWeight = 0;
                double positionWeight = 0;
                for (std::size_t k = 0; k < 6; ++k) {
                    const double impulse = h * polynomial[k] / (k + 1);
                    velocityWeight += impulse;
                    positionWeight += h * impulse / (k + 2);
                }
                const auto& derivative = column < 3 ? tangent : slope;
                for (std::size_t i = 0; i < count; ++i) {
                    for (std::size_t j = 0; j < dofs; ++j) {
                        const auto row = n * dofs + i;
                        const auto col = (source - 1) * dofs + j;
                        entry(row, col) -= positionWeight * derivative[i * dofs + j];
                        entry(row + count, col) -= velocityWeight * derivative[i * dofs + j];
                    }
                }
            }
        }
        const auto size = (nodes - 1) * dofs;
        for (std::size_t k = 0; k < size; ++k) {
            const auto end = std::min(size, k + band + 1);
            const double pivot = entry(k, k);
            if (!(std::isfinite(pivot) && std::abs(pivot) > 1e-15)) {
                throw std::runtime_error("Singular frozen Hermite chord");
            }
            for (std::size_t i = k + 1; i < end; ++i) {
                const double multiplier = entry(i, k) / pivot;
                entry(i, k) = multiplier;
                if (multiplier != 0) {
                    for (std::size_t j = k + 1; j < end; ++j) {
                        entry(i, j) -= multiplier * entry(k, j);
                    }
                }
            }
        }
    }

    Samples propose(const Samples& input, const Samples& output) {
        const auto size = (nodes - 1) * dofs;
        Vector rhs(size);
        const auto count = dofs / 2;
        for (std::size_t n = 0; n + 1 < nodes; ++n) {
            for (std::size_t i = 0; i < dofs; ++i) {
                // Difference adjacent fixed-point residuals to recover the
                // residual of each local polynomial continuity equation.
                double r = (output[n + 1][i] - input[n + 1][i]) - (output[n][i] - input[n][i]);
                if (i < count) {
                    r -= widths[n] * (output[n][count + i] - input[n][count + i]);
                }
                rhs[n * dofs + i] = r;
            }
        }
        for (std::size_t i = 0; i < size; ++i) {
            for (std::size_t j = i > band ? i - band : 0; j < i; ++j) {
                rhs[i] -= entry(i, j) * rhs[j];
            }
        }
        auto next = input;
        for (std::size_t i = size; i-- > 0;) {
            for (std::size_t j = i + 1; j < std::min(size, i + band + 1); ++j) {
                rhs[i] -= entry(i, j) * rhs[j];
            }
            rhs[i] /= entry(i, i);
            next[1 + i / dofs][i % dofs] += rhs[i];
        }
        return next;
    }
};

} // namespace polynomial_exponential
