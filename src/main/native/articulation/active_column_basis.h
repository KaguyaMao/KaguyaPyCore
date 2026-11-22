#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <type_traits>
#include <vector>

// Coordinates of the free response columns in the current pivot columns.
// Built from the scaled pivoted LDL factorization of one active set.
// Releasing a bound or changing the response invalidates the basis.
class ActiveColumnBasis {
    std::vector<size_t> pivots;
    std::vector<size_t> slots;
    std::vector<double> coordinates;
    std::vector<double> scales;
    std::vector<double> inverse;
    std::vector<double> inverseColumn;
    std::vector<double> scaledWeights;
    std::vector<double> columnCorrection;

    // A replacement pivot has coordinates w in the current basis. Applying
    // T^-1 on both sides of the inverse Gram matrix is a rank-two update,
    // where T is the identity with column slot replaced by w.
#if defined(__GNUC__) && !defined(__clang__) && defined(__ELF__) && defined(__x86_64__)
    [[gnu::target_clones("avx2", "default"), gnu::optimize("fp-contract=off")]]
#endif
    void replaceInverse(size_t slot, const double* weights) {
        const size_t rank = pivots.size();
        const double reciprocal = 1 / weights[slot];
        for (size_t i = 0; i < rank; ++i) {
            inverseColumn[i] = inverse[i * rank + slot];
            scaledWeights[i] = weights[i] * reciprocal;
        }
        const double diagonal = inverseColumn[slot];
        // This term depends on the replaced column and is shared by every row.
        for (size_t column = 0; column < rank; ++column) {
            columnCorrection[column] = scaledWeights[column] * diagonal - inverseColumn[column];
        }
        for (size_t row = 0; row < rank; ++row) {
            if (row == slot) {
                continue;
            }
            const double rowWeight = scaledWeights[row];
            const double rowEntry = inverseColumn[row];
            auto* result = inverse.data() + row * rank;
            const auto updateRange = [&](size_t first, size_t last) {
                for (size_t column = first; column < last; ++column) {
                    result[column] += rowWeight * columnCorrection[column]
                                      - scaledWeights[column] * rowEntry;
                }
            };
            updateRange(0, slot);
            updateRange(slot + 1, rank);
            const double entry = (rowEntry - rowWeight * diagonal) * reciprocal;
            result[slot] = entry;
            inverse[slot * rank + row] = entry;
        }
        inverse[slot * rank + slot] = diagonal * reciprocal * reciprocal;
    }

public:
    void clear() {
        pivots.clear();
    }

    const std::vector<size_t>& pivotRows() const {
        return pivots;
    }

    bool empty() const {
        return pivots.empty();
    }

#if defined(__GNUC__) && !defined(__clang__) && defined(__ELF__) && defined(__x86_64__)
    [[gnu::target_clones("avx2", "default"), gnu::optimize("fp-contract=off")]]
#endif
    void initialize(const std::vector<size_t>& ids, const std::vector<double>& scale,
                    const std::vector<double>& lowerColumns, const std::vector<double>& diagonal,
                    size_t rank, size_t rowCount) {
        const size_t count = ids.size();
        pivots.assign(ids.begin(), ids.begin() + rank);
        slots.assign(rowCount, rowCount);
        scales.resize(rowCount);
        coordinates.assign(rowCount * rank, 0.0);
        for (size_t i = 0; i < count; ++i) {
            scales[ids[i]] = scale[i];
        }
        for (size_t i = 0; i < rank; ++i) {
            slots[ids[i]] = i;
            coordinates[ids[i] * rank + i] = 1;
        }
        // A dependent column has weights L_P^{-T} L_row^T on the pivots.
        // Keep the dependent right-hand sides contiguous for back-substitution.
        // Each visits the later pivots in ascending order.
        const size_t dependentCount = count - rank;
        std::vector<double> weightColumns(rank * dependentCount);
        for (size_t column = rank; column-- > 0;) {
            const auto* factors = lowerColumns.data() + column * count;
            auto* weights = weightColumns.data() + column * dependentCount;
            std::copy_n(factors + rank, dependentCount, weights);
            for (size_t i = column + 1; i < rank; ++i) {
                const double coefficient = factors[i];
                if (coefficient == 0) {
                    continue;
                }
                const auto* solvedWeights = weightColumns.data() + i * dependentCount;
                for (size_t row = 0; row < dependentCount; ++row) {
                    weights[row] -= coefficient * solvedWeights[row];
                }
            }
        }
        for (size_t row = 0; row < dependentCount; ++row) {
            auto* weights = coordinates.data() + ids[rank + row] * rank;
            for (size_t column = 0; column < rank; ++column) {
                weights[column] = weightColumns[column * dependentCount + row];
            }
        }

        // Build (L D L^T)^-1 = L^-T D^-1 L^-1 from the retained pivots.
        // Use triangular solves to avoid inverting dependent rows.
        std::vector<double> inverseLower(rank * rank);
        for (size_t row = 0; row < rank; ++row) {
            auto* result = inverseLower.data() + row * rank;
            result[row] = 1;
            for (size_t i = 0; i < row; ++i) {
                const auto* prior = inverseLower.data() + i * rank;
                const double coefficient = lowerColumns[i * count + row];
                if (coefficient == 0) {
                    continue;
                }
                for (size_t column = 0; column <= i; ++column) {
                    result[column] -= coefficient * prior[column];
                }
            }
        }
        inverse.assign(rank * rank, 0);
        inverseColumn.resize(rank);
        scaledWeights.resize(rank);
        columnCorrection.resize(rank);
        for (size_t row = 0; row < rank; ++row) {
            const auto* factors = inverseLower.data() + row * rank;
            for (size_t i = 0; i <= row; ++i) {
                const double weight = factors[i] / diagonal[row];
                if (weight == 0) {
                    continue;
                }
                for (size_t j = 0; j <= i; ++j) {
                    inverse[i * rank + j] += weight * factors[j];
                }
            }
        }
        for (size_t i = 0; i < rank; ++i) {
            for (size_t j = 0; j < i; ++j) {
                inverse[j * rank + i] = inverse[i * rank + j];
            }
        }
    }

    size_t direction(const std::vector<size_t>& free, const std::vector<double>& gradient,
                     double tolerance, std::vector<double>& impulse) const {
        const size_t rank = pivots.size();
        const size_t rowCount = gradient.size();
        std::vector<double> pivotTarget(rank);
        for (size_t i = 0; i < rank; ++i) {
            const size_t row = pivots[i];
            pivotTarget[i] = -gradient[row] * scales[row];
        }
        size_t dependent = rowCount;
        double largest = tolerance;
        double sign = 0;
        // Each row subtracts its pivot products in the original order.
        // Group independent rows to keep several accumulators in flight.
        const auto considerRows = [&](const auto& candidates) {
            constexpr size_t count = std::tuple_size_v<std::decay_t<decltype(candidates)>>;
            std::array<const double*, count> weights;
            std::array<double, count> residuals;
            for (size_t entry = 0; entry < count; ++entry) {
                const size_t row = candidates[entry];
                weights[entry] = coordinates.data() + row * rank;
                residuals[entry] = -gradient[row] * scales[row];
            }
            for (size_t i = 0; i < rank; ++i) {
                for (size_t entry = 0; entry < count; ++entry) {
                    residuals[entry] -= weights[entry][i] * pivotTarget[i];
                }
            }
            for (size_t entry = 0; entry < count; ++entry) {
                const double residual = residuals[entry];
                if (std::abs(residual) > largest) {
                    dependent = candidates[entry];
                    largest = std::abs(residual);
                    sign = std::copysign(1.0, residual);
                }
            }
        };
        std::array<size_t, 4> candidates;
        size_t count = 0;
        for (const size_t row : free) {
            if (slots[row] < rank) {
                continue;
            }
            candidates[count++] = row;
            if (count == candidates.size()) {
                considerRows(candidates);
                count = 0;
            }
        }
        for (size_t entry = 0; entry < count; ++entry) {
            considerRows(std::array<size_t, 1>{candidates[entry]});
        }
        if (dependent == rowCount) {
            return dependent;
        }
        impulse.assign(rowCount, 0.0);
        impulse[dependent] = sign * scales[dependent];
        for (size_t i = 0; i < rank; ++i) {
            const size_t row = pivots[i];
            impulse[row] = -sign * scales[row] * coordinates[dependent * rank + i];
        }
        return dependent;
    }

    template<class RowResidual>
    bool solve(const std::vector<double>& gradient, double tolerance, std::vector<double>& impulse,
               const RowResidual& rowResidual) const {
        const size_t rank = pivots.size();
        const size_t rowCount = gradient.size();
        std::vector<double> target(rank);
        std::vector<double> solution(rank);
        for (size_t i = 0; i < rank; ++i) {
            target[i] = -gradient[pivots[i]] * scales[pivots[i]];
        }
        for (size_t i = 0; i < rank; ++i) {
            for (size_t j = 0; j < rank; ++j) {
                solution[i] += inverse[i * rank + j] * target[j];
            }
        }
        impulse.assign(rowCount, 0.0);
        for (size_t i = 0; i < rank; ++i) {
            const size_t row = pivots[i];
            impulse[row] = solution[i] * scales[row];
        }
        // Basis changes can amplify roundoff. Check against the original
        // response before taking a step, then let the caller check every
        // original equation and bound before accepting the resulting loads.
        for (const size_t row : pivots) {
            if (!(std::abs(rowResidual(row, impulse, gradient[row])) <= tolerance)) {
                return false;
            }
        }
        return true;
    }

    void remove(size_t removed, size_t dependent, const std::vector<size_t>& free) {
        const size_t rank = pivots.size();
        const size_t slot = slots[removed];
        if (slot >= rank) {
            return;
        }
        // A Newton direction can hit a pivot's bound without a preferred
        // dependent column. Pick the strongest available replacement.
        const size_t rowCount = slots.size();
        if (dependent == rowCount || slots[dependent] < rank) {
            double largest = 0;
            for (const size_t row : free) {
                if (slots[row] >= rank) {
                    const double magnitude = std::abs(coordinates[row * rank + slot]);
                    if (magnitude > largest) {
                        largest = magnitude;
                        dependent = row;
                    }
                }
            }
        }
        if (dependent == rowCount) {
            clear();
            return;
        }
        const auto* replacement = coordinates.data() + dependent * rank;
        const double pivot = replacement[slot];
        // The normal matrix is scaled to unit diagonal. A very small
        // replacement coefficient would amplify rounding in the cache.
        // Use a fresh factor below the square root of the LDL pivot cutoff.
        if (!std::isfinite(pivot) || std::abs(pivot) < 1e-6) {
            clear();
            return;
        }
        replaceInverse(slot, replacement);
        // Re-express each column after replacing one pivot column by its
        // dependent combination of the old pivot columns.
        for (const size_t row : free) {
            if (row == removed || row == dependent) {
                continue;
            }
            auto* weights = coordinates.data() + row * rank;
            const double coefficient = weights[slot] / pivot;
            if (coefficient == 0) {
                continue;
            }
            for (size_t i = 0; i < rank; ++i) {
                weights[i] -= replacement[i] * coefficient;
            }
            weights[slot] = coefficient;
        }
        auto* newUnit = coordinates.data() + dependent * rank;
        std::fill(newUnit, newUnit + rank, 0);
        newUnit[slot] = 1;
        pivots[slot] = dependent;
        slots[dependent] = slot;
        slots[removed] = slots.size();
    }
};
