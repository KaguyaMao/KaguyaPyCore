#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace articulation {

namespace detail {

inline void backSubstituteDense(const std::vector<double>& matrix, const std::vector<double>& rhs,
                                std::vector<double>& result) {
    const int count = rhs.size();
    result.resize(count);
    for (int row = count - 1; row >= 0; --row) {
        double value = rhs[row];
        for (int column = row + 1; column < count; ++column) {
            value -= matrix[row * count + column] * result[column];
        }
        result[row] = value / matrix[row * count + row];
    }
}

} // namespace detail

// Reuse the elimination from solveDenseLinear when only the right-hand side changes.
class DenseLinearFactorization {
public:
    void reuseMatrixStorage(std::vector<double>& workspace) {
        if (!factors.empty()) {
            workspace = std::move(factors);
        }
        pivots.clear();
    }

    bool solve(std::vector<double> rhs, std::vector<double>& result) const {
        if (pivots.empty() || rhs.size() != pivots.size()) {
            return false;
        }
        const int count = rhs.size();
        for (int column = 0; column < count; ++column) {
            std::swap(rhs[column], rhs[pivots[column]]);
            for (int row = column + 1; row < count; ++row) {
                const double multiplier = factors[row * count + column];
                if (multiplier != 0) {
                    rhs[row] -= multiplier * rhs[column];
                }
            }
        }
        detail::backSubstituteDense(factors, rhs, result);
        return true;
    }

    // The block is row-major by equation, with one column per right-hand side.
    // Apply pivot swaps and elimination in the same order as the scalar solve.
#if defined(__GNUC__) && !defined(__clang__) && defined(__ELF__) && defined(__x86_64__)
    // Vectorize across independent right-hand sides with the same rounding
    // and runtime dispatch as the elimination that produced these factors.
    [[gnu::target_clones("avx2", "default"), gnu::optimize("fp-contract=off")]]
#endif
    bool solveBlock(std::vector<double>& block, std::size_t width) const {
        const std::size_t count = pivots.size();
        if (count == 0 || width == 0 || block.size() % count != 0 || block.size() / count != width) {
            return false;
        }
        for (std::size_t column = 0; column < count; ++column) {
            auto* pivotRow = block.data() + column * width;
            const std::size_t pivot = pivots[column];
            if (pivot != column) {
                std::swap_ranges(pivotRow, pivotRow + width, block.data() + pivot * width);
            }
            for (std::size_t row = column + 1; row < count; ++row) {
                const double multiplier = factors[row * count + column];
                if (multiplier != 0) {
                    auto* destination = block.data() + row * width;
                    for (std::size_t index = 0; index < width; ++index) {
                        destination[index] -= multiplier * pivotRow[index];
                    }
                }
            }
        }
        for (std::size_t remaining = count; remaining != 0; --remaining) {
            const std::size_t row = remaining - 1;
            auto* destination = block.data() + row * width;
            const auto* factorRow = factors.data() + row * count;
            for (std::size_t column = row + 1; column < count; ++column) {
                const auto* solved = block.data() + column * width;
                const double coefficient = factorRow[column];
                for (std::size_t index = 0; index < width; ++index) {
                    destination[index] -= coefficient * solved[index];
                }
            }
            const double diagonal = factorRow[row];
            for (std::size_t index = 0; index < width; ++index) {
                destination[index] /= diagonal;
            }
        }
        return true;
    }

private:
    friend bool solveDenseLinear(std::vector<double>, std::vector<double>, std::vector<double>&,
                                 DenseLinearFactorization*);

    // Each column records its eliminations after that column's pivot swap.
    std::vector<double> factors;
    std::vector<int> pivots;
};

// Solve a finite, square, row-major system by partial-pivot elimination. Inputs are
// factored in scratch storage and a singular factor leaves both outputs intact.
#if defined(__GNUC__) && !defined(__clang__) && defined(__ELF__) && defined(__x86_64__)
// Let the supported CPUs update independent columns with wider vectors.
// Keep the multiply and subtract separate, so pivot ties and contact states
// see the same rounding as the baseline implementation.
[[gnu::target_clones("avx2", "default"), gnu::optimize("fp-contract=off")]]
#endif
inline bool solveDenseLinear(std::vector<double> matrix, std::vector<double> rhs,
                             std::vector<double>& result, DenseLinearFactorization* retained = nullptr) {
    const int count = rhs.size();
    DenseLinearFactorization factorization;
    if (retained) {
        factorization.pivots.resize(count);
    }
    // Keep short gaps in the contiguous update to preserve vectorization.
    constexpr int minimumZeroGap = 8;
    std::vector<std::pair<int, int>> updateRanges;
    for (int column = 0; column < count; ++column) {
        int pivot = column;
        double pivotMagnitude = std::abs(matrix[column * count + column]);
        for (int row = column + 1; row < count; ++row) {
            const double magnitude = std::abs(matrix[row * count + column]);
            if (magnitude > pivotMagnitude) {
                pivot = row;
                pivotMagnitude = magnitude;
            }
        }
        if (!(pivotMagnitude > 1e-15)) {
            return false;
        }
        if (retained) {
            factorization.pivots[column] = pivot;
        }

        auto* pivotRow = matrix.data() + column * count;
        if (pivot != column) {
            auto* selectedRow = matrix.data() + pivot * count;
            // Subsequent pivots and back substitution use only this suffix.
            std::swap_ranges(pivotRow + column, pivotRow + count, selectedRow + column);
            std::swap(rhs[column], rhs[pivot]);
        }
        const double diagonal = pivotRow[column];

        updateRanges.clear();
        int rangeStart = column + 1;
        int entry = rangeStart;
        while (entry < count) {
            if (pivotRow[entry] != 0) {
                ++entry;
                continue;
            }
            const int zeroStart = entry;
            do {
                ++entry;
            } while (entry < count && pivotRow[entry] == 0);
            if (entry == count || entry - zeroStart >= minimumZeroGap) {
                if (zeroStart > rangeStart) {
                    updateRanges.emplace_back(rangeStart, zeroStart);
                }
                rangeStart = entry;
            }
        }
        if (rangeStart < count) {
            updateRanges.emplace_back(rangeStart, count);
        }

        for (int row = column + 1; row < count; ++row) {
            auto* currentRow = matrix.data() + row * count;
            const double coefficient = currentRow[column];
            // A zero pivot-column coefficient leaves this equation intact.
            if (coefficient == 0) {
                continue;
            }
            const double scale = coefficient / diagonal;
            if (std::isfinite(scale)) {
                for (const auto& [start, end] : updateRanges) {
                    for (int index = start; index < end; ++index) {
                        currentRow[index] -= scale * pivotRow[index];
                    }
                }
            } else {
                // Preserve propagation of a non-finite elimination scale.
                for (int index = column + 1; index < count; ++index) {
                    currentRow[index] -= scale * pivotRow[index];
                }
            }
            rhs[row] -= scale * rhs[column];
            if (retained) {
                currentRow[column] = scale;
            }
        }
    }

    detail::backSubstituteDense(matrix, rhs, result);
    if (retained) {
        factorization.factors = std::move(matrix);
        *retained = std::move(factorization);
    }
    return true;
}

} // namespace articulation
