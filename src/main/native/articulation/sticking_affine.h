#pragma once

#include "dense_linear_solve.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <numeric>
#include <unordered_map>
#include <utility>
#include <vector>

namespace articulation_contact {
namespace sticking_detail {

struct Reflector {
    explicit Reflector(double scale) : factor(scale) {}

    static constexpr size_t sparseGroupSize = 4;
    double factor;
    bool sparse = false;
    std::vector<size_t> indices;

    void findSparseTail(const std::vector<double>& column, size_t pivot) {
        indices.clear();
        // Prefer contiguous arithmetic once indirect accesses cover a
        // quarter of the tail. Every indexed entry is exactly nonzero.
        const size_t denseLimit = (column.size() - pivot + 2) / 4;
        for (size_t i = pivot + 1; i < column.size(); ++i) {
            if (column[i] != 0) {
                indices.push_back(i);
            }
            if (indices.size() >= denseLimit) {
                sparse = false;
                indices.clear();
                return;
            }
        }
        sparse = denseLimit > 0;
    }

    // Apply I - factor * v * v^T. The leading coefficient of v is one.
    void apply(const std::vector<double>& reflector, size_t pivot, std::vector<double>& column) const {
        double dot = column[pivot];
        if (sparse) {
            for (const size_t index : indices) {
                dot += reflector[index] * column[index];
            }
        } else {
            const auto tail = column.begin() + pivot + 1;
            dot = std::transform_reduce(reflector.begin() + pivot + 1, reflector.end(), tail, dot);
        }
        const double update = factor * dot;
        if (update == 0) {
            return;
        }
        if (sparse) {
            subtractSparse(reflector, pivot, column.data(), update);
        } else {
            column[pivot] -= update;
            for (size_t i = pivot + 1; i < reflector.size(); ++i) {
                column[i] -= update * reflector[i];
            }
        }
    }

    // Columns are independent for a single reflector. Reuse each indexed
    // coefficient across the block while preserving each dot product's order.
    void applySparseGroup(const std::vector<double>& reflector, size_t pivot,
                          std::vector<double>* columns) const {
        std::array<double*, sparseGroupSize> entries;
        std::array<double, sparseGroupSize> dots;
        for (size_t i = 0; i < sparseGroupSize; ++i) {
            entries[i] = columns[i].data();
            dots[i] = entries[i][pivot];
        }
        for (const size_t index : indices) {
            const double coefficient = reflector[index];
            for (size_t i = 0; i < sparseGroupSize; ++i) {
                dots[i] += coefficient * entries[i][index];
            }
        }
        for (size_t i = 0; i < sparseGroupSize; ++i) {
            const double update = factor * dots[i];
            if (update != 0) {
                subtractSparse(reflector, pivot, entries[i], update);
            }
        }
    }

private:
    void subtractSparse(const std::vector<double>& reflector, size_t pivot, double* column,
                        double update) const {
        column[pivot] -= update;
        for (const size_t index : indices) {
            column[index] -= update * reflector[index];
        }
    }
};

// The rank-revealing QR factorization already represents the orthogonal
// change of coordinates. Reuse it to set the constrained coordinates and
// transform back without forming every column of Q.
class AffineReflectors {
    std::vector<std::vector<double>> columns;
    std::vector<Reflector> factors;
    std::vector<size_t> coordinates;
    std::vector<double> scratch;

public:
    void reset(std::vector<std::vector<double>> reflectors, std::vector<Reflector> coefficients,
               std::vector<size_t> order) {
        columns = std::move(reflectors);
        factors = std::move(coefficients);
        coordinates = std::move(order);
        scratch.resize(coordinates.size());
    }

    void project(std::vector<double>& point, const std::vector<double>& values) {
        auto& work = coordinates.empty() ? point : scratch;
        for (size_t i = 0; i < coordinates.size(); ++i) {
            work[i] = point[coordinates[i]];
        }
        for (size_t i = 0; i < factors.size(); ++i) {
            factors[i].apply(columns[i], i, work);
        }
        std::copy(values.begin(), values.end(), work.begin());
        for (size_t i = factors.size(); i-- > 0;) {
            factors[i].apply(columns[i], i, work);
        }
        for (size_t i = 0; i < coordinates.size(); ++i) {
            point[coordinates[i]] = work[i];
        }
    }
};

// Factor the transpose of the normalized equations. Pivoting chooses an
// independent column basis and the triangular coefficients represent all of
// the original equations in that basis.
#if defined(__GNUC__) && !defined(__clang__) && defined(__ELF__) && defined(__x86_64__)
// As in the dense linear solver, keep separate multiply and add operations
// so SIMD leaves the reduction and pivot selection rounded the same way.
[[gnu::target_clones("avx2", "default"), gnu::optimize("fp-contract=off")]]
#endif
inline bool fit(const std::vector<std::vector<double>>& equations, const std::vector<double>& targets,
                size_t width, std::vector<std::vector<double>>* basis, std::vector<double>& values,
                bool considerSparseOrder, AffineReflectors* independentRows = nullptr,
                double rankThresholdSquared = 1e-20) {
    // Identical normalized rows span the same direction. Factor it once;
    // the least-squares fit below still counts each occurrence and target.
    std::unordered_multimap<size_t, size_t> lookup;
    std::vector<std::vector<double>> transposed;
    std::vector<size_t> multiplicities;
    std::vector<double> targetSums;
    std::vector<size_t> support;
    for (size_t row = 0; row < equations.size(); ++row) {
        size_t hash = 0;
        size_t nonzeroCount = 0;
        const auto& coefficients = equations[row];
        for (size_t column = 0; column < coefficients.size(); ++column) {
            const double coefficient = coefficients[column];
            if (coefficient == 0) {
                continue;
            }
            // Both signs of zero compare equal. Hash the remaining values
            // with their positions, then compare the original rows.
            hash ^= std::hash<double>{}(coefficient) + column + size_t(0x9e3779b9) + (hash << 6) + (hash >> 2);
            ++nonzeroCount;
        }
        const auto bucket = lookup.equal_range(hash);
        const auto match = std::find_if(bucket.first, bucket.second, [&](const auto& entry) {
            return transposed[entry.second] == coefficients;
        });
        if (match == bucket.second) {
            lookup.emplace(hash, transposed.size());
            transposed.push_back(coefficients);
            multiplicities.push_back(1);
            targetSums.push_back(targets[row]);
            if (considerSparseOrder) {
                support.push_back(nonzeroCount);
            }
        } else {
            ++multiplicities[match->second];
            targetSums[match->second] += targets[row];
        }
    }
    const size_t count = transposed.size();
    const auto nonzeros = std::accumulate(support.begin(), support.end(), size_t(0));
    const bool preferSparse = considerSparseOrder && double(nonzeros) < double(width) * count / 4;
    std::vector<size_t> permutation(count);
    std::iota(permutation.begin(), permutation.end(), 0);
    std::vector<size_t> coordinates;
    if (preferSparse) {
        coordinates.resize(width);
        std::iota(coordinates.begin(), coordinates.end(), 0);
    }
    std::vector<Reflector> factors;
    const auto squaredTail = [](const auto& column, size_t first) {
        const auto start = column.begin() + first;
        return std::transform_reduce(start, column.end(), start, 0.0);
    };
    // Applying a reflector preserves the norm on its active rows. Removing
    // the new leading entry therefore subtracts its square. Refresh from
    // the actual tail near cancellation, using the squared-norm form of
    // LAPACK's xGEQP3 partial-norm test.
    const double refreshRatio = std::sqrt(std::numeric_limits<double>::epsilon());
    std::vector<double> normSquared(count);
    for (size_t column = 0; column < count; ++column) {
        normSquared[column] = squaredTail(transposed[column], 0);
        if (preferSparse && !std::isfinite(normSquared[column])) {
            return false;
        }
    }
    auto referenceNorm = normSquared;
    for (size_t pivot = 0; pivot < std::min(width, count); ++pivot) {
        const auto start = normSquared.begin() + pivot;
        size_t selected = std::max_element(start, normSquared.end()) - normSquared.begin();
        double largest = squaredTail(transposed[selected], pivot);
        if (largest < rankThresholdSquared) {
            for (size_t i = pivot; i < count; ++i) {
                normSquared[i] = squaredTail(transposed[i], pivot);
                referenceNorm[i] = normSquared[i];
            }
            selected = std::max_element(start, normSquared.end()) - normSquared.begin();
            largest = normSquared[selected];
        }
        if (preferSparse) {
            // Keep the original pivot order around the numerical rank cutoff.
            // A sparse pivot can be as short as half the leading pivot.
            if (largest >= rankThresholdSquared / 16 && largest <= 64 * rankThresholdSquared) {
                return false;
            }
        }
        if (largest < rankThresholdSquared) {
            break;
        }
        if (preferSparse) {
            const double minimumPivot = largest / 4;
            for (size_t i = pivot; i < count; ++i) {
                if (support[i] >= support[selected] || normSquared[i] < minimumPivot) {
                    continue;
                }
                const double norm = squaredTail(transposed[i], pivot);
                if (norm >= minimumPivot) {
                    selected = i;
                    largest = norm;
                }
            }
            std::swap(support[pivot], support[selected]);
        }
        std::swap(transposed[pivot], transposed[selected]);
        std::swap(permutation[pivot], permutation[selected]);
        std::swap(normSquared[pivot], normSquared[selected]);
        std::swap(referenceNorm[pivot], referenceNorm[selected]);
        auto& column = transposed[pivot];
        if (preferSparse) {
            // Anchor the reflector inside its own support. Swapping trailing
            // coordinates also permutes the stored tails of earlier reflectors.
            const auto leading = column.begin() + pivot;
            const auto anchor = size_t(std::max_element(leading, column.end(), [](double a, double b) {
                return std::abs(a) < std::abs(b);
            }) - column.begin());
            if (anchor != pivot) {
                for (auto& transformed : transposed) {
                    std::swap(transformed[pivot], transformed[anchor]);
                }
                std::swap(coordinates[pivot], coordinates[anchor]);
            }
        }
        const double first = column[pivot];
        const double diagonal = -std::copysign(std::sqrt(largest), first);
        const double denominator = first - diagonal;
        const double factor = -denominator / diagonal;
        column[pivot] = diagonal;
        for (size_t i = pivot + 1; i < width; ++i) {
            column[i] /= denominator;
        }
        auto& reflector = factors.emplace_back(factor);
        if (preferSparse) {
            reflector.findSparseTail(column, pivot);
        }
        const auto updateNorm = [&](size_t i) {
            const double leading = transposed[i][pivot];
            normSquared[i] -= leading * leading;
            if (normSquared[i] <= refreshRatio * referenceNorm[i]) {
                normSquared[i] = squaredTail(transposed[i], pivot + 1);
                referenceNorm[i] = normSquared[i];
            }
        };
        size_t next = pivot + 1;
        if (reflector.sparse) {
            constexpr size_t groupSize = Reflector::sparseGroupSize;
            for (; next + groupSize <= count; next += groupSize) {
                reflector.applySparseGroup(column, pivot, transposed.data() + next);
                for (size_t offset = 0; offset < groupSize; ++offset) {
                    updateNorm(next + offset);
                }
            }
        }
        for (; next < count; ++next) {
            reflector.apply(column, pivot, transposed[next]);
            updateNorm(next);
        }
    }
    const size_t rank = factors.size();
    if (preferSparse) {
        for (size_t pivot = 0; pivot < rank; ++pivot) {
            factors[pivot].findSparseTail(transposed[pivot], pivot);
        }
    }
    // With one distinct equation per basis dimension, solve R^T directly.
    // Exact duplicates contribute their mean target in this square system.
    if (independentRows) {
        if (count != rank) {
            return false;
        }
        values.resize(rank);
        for (size_t equation = 0; equation < rank; ++equation) {
            const auto original = permutation[equation];
            double target = targetSums[original] / double(multiplicities[original]);
            for (size_t column = 0; column < equation; ++column) {
                target -= transposed[equation][column] * values[column];
            }
            values[equation] = target / transposed[equation][equation];
            if (!std::isfinite(values[equation])) {
                return false;
            }
        }
        independentRows->reset(std::move(transposed), std::move(factors), std::move(coordinates));
        return true;
    }
    basis->assign(rank, std::vector<double>(width));
    for (size_t column = 0; column < rank; ++column) {
        auto& axis = (*basis)[column];
        axis[column] = 1;
        for (size_t pivot = column + 1; pivot-- > 0;) {
            factors[pivot].apply(transposed[pivot], pivot, axis);
        }
    }
    if (preferSparse) {
        std::vector<double> originalOrder(width);
        for (auto& axis : *basis) {
            for (size_t i = 0; i < width; ++i) {
                originalOrder[coordinates[i]] = axis[i];
            }
            axis.swap(originalOrder);
        }
    }
    // Solve the overdetermined system in the retained basis. Its coefficient
    // matrix is the transpose of the leading rows of R.
    // Store the weighted equations and right-hand side in contiguous rows.
    const size_t stride = rank + 1;
    std::vector<double> leastSquares(count * stride);
    for (size_t row = 0; row < count; ++row) {
        const size_t original = permutation[row];
        const double weight = std::sqrt(double(multiplicities[original]));
        auto* equation = leastSquares.data() + row * stride;
        // Combining identical rows preserves their total squared error up
        // to a constant, including when their targets differ.
        equation[rank] = targetSums[original] / weight;
        if (!std::isfinite(equation[rank])) {
            return false;
        }
        for (size_t column = 0; column < rank && column <= row; ++column) {
            equation[column] = weight * transposed[row][column];
        }
    }
    std::vector<double> reflector(count);
    std::vector<double> products(stride);
    for (size_t pivot = 0; pivot < rank; ++pivot) {
        for (size_t row = pivot; row < count; ++row) {
            reflector[row] = leastSquares[row * stride + pivot];
        }
        const auto tail = reflector.begin() + pivot;
        const double norm = std::sqrt(std::transform_reduce(tail, reflector.end(), tail, 0.0));
        if (norm == 0 || !std::isfinite(norm)) {
            return false;
        }
        const double diagonal = -std::copysign(norm, reflector[pivot]);
        reflector[pivot] -= diagonal;
        const double scale = 2 / std::transform_reduce(tail, reflector.end(), tail, 0.0);
        std::fill(products.begin() + pivot, products.end(), 0);
        // Match the four-term reduction used by the column-wise dot
        // products while updating contiguous coefficients across columns.
        constexpr size_t reductionWidth = 4;
        size_t row = pivot;
        for (; row + reductionWidth <= count; row += reductionWidth) {
            const double first = reflector[row];
            const double second = reflector[row + 1];
            const double third = reflector[row + 2];
            const double fourth = reflector[row + 3];
            if (first == 0 && second == 0 && third == 0 && fourth == 0) {
                continue;
            }
            const auto* firstEquation = leastSquares.data() + row * stride;
            const auto* secondEquation = firstEquation + stride;
            const auto* thirdEquation = secondEquation + stride;
            const auto* fourthEquation = thirdEquation + stride;
            for (size_t column = pivot; column < stride; ++column) {
                const double firstPair = first * firstEquation[column] + second * secondEquation[column];
                const double secondPair = third * thirdEquation[column] + fourth * fourthEquation[column];
                products[column] += firstPair + secondPair;
            }
        }
        for (; row < count; ++row) {
            const auto* equation = leastSquares.data() + row * stride;
            for (size_t column = pivot; column < stride; ++column) {
                products[column] += reflector[row] * equation[column];
            }
        }
        for (size_t column = pivot; column < stride; ++column) {
            products[column] *= scale;
        }
        for (size_t equationRow = pivot; equationRow < count; ++equationRow) {
            const double coefficient = reflector[equationRow];
            if (coefficient == 0) {
                continue;
            }
            auto* equation = leastSquares.data() + equationRow * stride;
            for (size_t column = pivot; column < stride; ++column) {
                equation[column] -= products[column] * coefficient;
            }
        }
    }
    values.resize(rank);
    for (size_t i = rank; i-- > 0;) {
        const auto* equation = leastSquares.data() + i * stride;
        double value = equation[rank];
        for (size_t j = i + 1; j < rank; ++j) {
            value -= equation[j] * values[j];
        }
        values[i] = value / equation[i];
    }
    return true;
}

} // namespace sticking_detail

inline bool fitStickingAffineSpace(const std::vector<std::vector<double>>& equations,
                                   const std::vector<double>& targets, size_t width,
                                   std::vector<std::vector<double>>& basis,
                                   std::vector<double>& values,
                                   double rankThresholdSquared = 1e-20) {
    // The sparse ordering scans and permutes coordinates. Small systems
    // do not amortize that work.
    constexpr size_t minimumSparseDimension = 64;
    if (width >= minimumSparseDimension && equations.size() >= minimumSparseDimension &&
        sticking_detail::fit(equations, targets, width, &basis, values, true, nullptr, rankThresholdSquared)) {
        return true;
    }
    return sticking_detail::fit(equations, targets, width, &basis, values, false, nullptr, rankThresholdSquared);
}

// Select equal row and column indices from the current normalized response.
// With E the full matrix, C the selected columns and H the selected rows,
// E = C B^-1 H when their intersection B represents the full row space.
// Fitting C against all targets preserves each original equation's weight.
// The caller checks full stationarity and every projection before use.
inline bool fitStickingFromPivots(const std::vector<std::vector<double>>& equations,
                                 const std::vector<double>& targets, const std::vector<size_t>& selected,
                                 const std::vector<bool>& fixed, sticking_detail::AffineReflectors& projection,
                                 std::vector<double>& values) {
    if (selected.empty() || equations.size() != fixed.size()) {
        return false;
    }
    const size_t width = equations.size();
    std::vector<size_t> pivots;
    for (size_t row = 0; row < width; ++row) {
        if (fixed[row]) {
            pivots.push_back(row);
        }
    }
    for (const auto row : selected) {
        if (row >= width || fixed[row]) {
            return false;
        }
        pivots.push_back(row);
    }
    const auto rank = pivots.size();
    if (rank > width) {
        return false;
    }
    std::vector<double> gram(rank * rank), right(rank);
    std::vector<std::pair<size_t, double>> entries;
    entries.reserve(rank);
    for (size_t rowIndex = 0; rowIndex < equations.size(); ++rowIndex) {
        entries.clear();
        const auto& row = equations[rowIndex];
        const auto target = targets[rowIndex];
        for (size_t column = 0; column < rank; ++column) {
            const auto weight = row[pivots[column]];
            if (weight != 0) {
                entries.emplace_back(column, weight);
            }
        }
        for (size_t entry = 0; entry < entries.size(); ++entry) {
            const auto& [column, weight] = entries[entry];
            right[column] += weight * target;
            auto* gramRow = gram.data() + column * rank;
            for (size_t prior = 0; prior <= entry; ++prior) {
                const auto& [other, coefficient] = entries[prior];
                gramRow[other] += weight * coefficient;
            }
        }
    }
    for (size_t row = 0; row < rank; ++row) {
        for (size_t column = 0; column < row; ++column) {
            gram[column * rank + row] = gram[row * rank + column];
        }
    }
    std::vector<double> multipliers;
    if (!articulation::solveDenseLinear(std::move(gram), std::move(right), multipliers)) {
        return false;
    }
    std::vector<std::vector<double>> rows;
    rows.reserve(rank);
    for (const auto index : pivots) {
        rows.push_back(equations[index]);
    }
    std::vector<double> fittedTargets(rank);
    for (size_t row = 0; row < rank; ++row) {
        for (size_t column = 0; column < rank; ++column) {
            fittedTargets[row] += rows[row][pivots[column]] * multipliers[column];
        }
    }
    return sticking_detail::fit(rows, fittedTargets, width, nullptr, values, true, &projection);
}

} // namespace articulation_contact
