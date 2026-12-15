// Experimental dense candidate-only Coulomb solve. No body state is changed.
#pragma once
#include "projected_contact_response.h"
#include "sticking_affine.h"
#include <array>
#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>
#include <numeric>
#include <utility>
#include <cstdio>
#include <chrono>

#ifdef SPARK_ARTICULATION_LAPACK
extern "C" void dpotrf_(const char*, const int*, double*, const int*, int*);
extern "C" void dpotrs_(const char*, const int*, const int*, const double*, const int*, double*, const int*,
                        int*);
#endif

namespace articulation_cone {
struct Disk {
    size_t normal, first, second;
    double friction;
};
struct SolveOptions {
    bool loadBias = false;
    bool direct = false;
    bool refine = false;
    bool profile = false;
    bool trace = false;
    const char* inputPath = nullptr;
    const char* outputPath = nullptr;
};

struct Profile {
    bool enabled;
    explicit Profile(bool enabled) : enabled(enabled) {}
    using Clock = std::chrono::steady_clock;
    Clock::time_point start = Clock::now();
    double factorSeconds = 0, refineSeconds = 0, lineSearchSeconds = 0;
    size_t factors = 0, refinements = 0, lineTrials = 0;
    ~Profile() {
        if (enabled) {
            std::fprintf(stderr,
                         "cone_profile totalSeconds=%.6f factorSeconds=%.6f refineSeconds=%.6f "
                         "lineSeconds=%.6f factors=%zu refinements=%zu lineTrials=%zu\n",
                         std::chrono::duration<double>(Clock::now() - start).count(), factorSeconds,
                         refineSeconds, lineSearchSeconds, factors, refinements, lineTrials);
        }
    }
};

inline bool cholesky(std::vector<double> matrix, const std::vector<double>& rhs,
                     std::vector<double>& result) {
    const size_t n = rhs.size();
    result = rhs;
    std::vector<double> scale(n);
    for (size_t i = 0; i < n; ++i) {
        if (!(matrix[i * n + i] > 0)) {
            return false;
        }
        scale[i] = 1 / std::sqrt(matrix[i * n + i]);
        result[i] *= scale[i];
    }
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < n; ++j) {
            matrix[i * n + j] *= scale[i] * scale[j];
        }
    }
#ifdef SPARK_ARTICULATION_LAPACK
    // Isolated diagnostic build only. Fortran upper-triangle storage is the
    // row-major lower triangle. Failed SPD factors retain the existing
    // candidate-direction regularization path below.
    auto factor = matrix;
    const int dimension = int(n), count = 1;
    int status = 0;
    const char triangle = 'U';
    dpotrf_(&triangle, &dimension, factor.data(), &dimension, &status);
    if (status == 0) {
        dpotrs_(&triangle, &dimension, &count, factor.data(), &dimension, result.data(), &dimension, &status);
        if (status != 0) {
            return false;
        }
        for (size_t i = 0; i < n; ++i) {
            result[i] *= scale[i];
        }
        return true;
    }
#endif
    for (size_t pivot = 0; pivot < n; ++pivot) {
        // Candidate-only pivot regularization; the original matrix governs
        // acceptance. Contiguous trailing-row updates avoid scalar dot-product
        // reductions for every matrix entry.
        const double value = matrix[pivot * n + pivot];
        if (!std::isfinite(value)) {
            return false;
        }
        const double diagonal = std::sqrt(std::max(value, 1e-13));
        matrix[pivot * n + pivot] = diagonal;
        auto* column = matrix.data() + pivot * n;
        for (size_t j = pivot + 1; j < n; ++j) {
            column[j] /= diagonal;
        }
        for (size_t i = pivot + 1; i < n; ++i) {
            auto* row = matrix.data() + i * n;
            const double factor = column[i];
            row[pivot] = factor;
            for (size_t j = i; j < n; ++j) {
                row[j] -= factor * column[j];
            }
        }
    }
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < i; ++j) {
            result[i] -= matrix[i * n + j] * result[j];
        }
        result[i] /= matrix[i * n + i];
    }
    for (size_t i = n; i-- > 0;) {
        for (size_t j = i + 1; j < n; ++j) {
            result[i] -= matrix[j * n + i] * result[j];
        }
        result[i] /= matrix[i * n + i];
    }
    for (size_t i = 0; i < n; ++i) {
        result[i] *= scale[i];
    }
    return true;
}

// Project with row errors from the original response and the current impulse.
// Callers that already evaluated those rows can supply their saved results.
// scalarResidual, when given, receives the largest row residual (m/s) over every row that is not one of a disk's two
// tangential rows (independent scalar rows and disk normals), from this same projection (Codex review 0411); it is
// infinite whenever the residual itself is.
template <typename RowError>
inline double projectedResidual(const std::vector<double>& matrix,
                                const std::vector<double>& lower, const std::vector<double>& upper,
                                const std::vector<Disk>& disks, const std::vector<double>& x,
                                RowError rowError, size_t* worstRow = nullptr,
                                std::vector<double>* rowSpeeds = nullptr, double* scalarResidual = nullptr) {
    const size_t n = x.size();
    std::vector<double> r(n), projected(n), step(n);
    double error = 0;
    double scalarError = 0;
    if (scalarResidual) {
        *scalarResidual = std::numeric_limits<double>::infinity();
    }
    std::vector<bool> tangent(n, false);
    for (const auto& disk : disks) {
        tangent[disk.first] = tangent[disk.second] = true;
    }
    for (size_t i = 0; i < n; ++i) {
        if (!std::isfinite(x[i])) {
            return std::numeric_limits<double>::infinity();
        }
        r[i] = rowError(i);
        if (!std::isfinite(r[i]) || !std::isfinite(matrix[i * n + i]) || matrix[i * n + i] < 0 ||
            (!tangent[i] && matrix[i * n + i] == 0)) {
            return std::numeric_limits<double>::infinity();
        }
        step[i] = 1 / std::max(matrix[i * n + i], 1e-10);
        projected[i] = std::clamp(x[i] - step[i] * r[i], lower[i], upper[i]);
    }
    for (const auto& disk : disks) {
        const size_t a = disk.first, b = disk.second;
        step[a] = step[b] = 1 / std::max(matrix[a * n + a] + matrix[b * n + b], 1e-10);
        const double u = x[a] - step[a] * r[a], v = x[b] - step[b] * r[b];
        const double length = std::hypot(u, v), radius = disk.friction * std::max(0.0, x[disk.normal]);
        const double scale = length > radius ? radius / length : 1;
        projected[a] = u * scale;
        projected[b] = v * scale;
    }
    if (rowSpeeds) {
        // The row speeds A x - b computed above, for a caller that also needs them.
        *rowSpeeds = r;
    }
    for (size_t i = 0; i < n; ++i) {
        const double rowResidual = std::abs(x[i] - projected[i]) / step[i];
        // The first row attaining the maximum, when the caller asks which row dominates.
        if (worstRow && rowResidual > error) {
            *worstRow = i;
        }
        error = std::max(error, rowResidual);
        if (scalarResidual && !tangent[i]) {
            scalarError = std::max(scalarError, rowResidual);
        }
    }
    if (scalarResidual) {
        *scalarResidual = scalarError;
    }
    return error;
}

inline double residual(const std::vector<double>& matrix, const std::vector<double>& rhs,
                       const std::vector<double>& lower, const std::vector<double>& upper,
                       const std::vector<Disk>& disks, const std::vector<double>& x, size_t* worstRow = nullptr,
                       std::vector<double>* rowSpeeds = nullptr, double* scalarResidual = nullptr) {
    const size_t n = x.size();
    const auto rowError = [&](size_t row) {
        double error = -rhs[row];
        for (size_t column = 0; column < n; ++column) {
            error += matrix[row * n + column] * x[column];
        }
        return error;
    };
    return projectedResidual(matrix, lower, upper, disks, x, rowError, worstRow, rowSpeeds, scalarResidual);
}

inline bool validate(const std::vector<double>& matrix, const std::vector<double>& rhs,
                     const std::vector<double>& lower, const std::vector<double>& upper,
                     const std::vector<Disk>& disks, std::vector<double>& x) {
    const size_t n = x.size();
    std::vector<bool> tangent(n, false);
    std::vector<double> gradient(n);
    for (const auto& disk : disks) {
        tangent[disk.first] = tangent[disk.second] = true;
    }
    // Candidate-only active-bound selection. Recompute all original residuals
    // after this selection and the final roundoff-safe disk projection.
    for (size_t i = 0; i < n; ++i) {
        gradient[i] = -rhs[i];
        for (size_t j = 0; j < n; ++j) {
            gradient[i] += matrix[i * n + j] * x[j];
        }
        if (!tangent[i]) {
            const double projected = x[i] - gradient[i] / matrix[i * n + i];
            if (projected <= lower[i]) {
                x[i] = lower[i];
            } else if (projected >= upper[i]) {
                x[i] = upper[i];
            }
        }
    }
    for (const auto& disk : disks) {
        for (int iteration = 0; iteration < 4; ++iteration) {
            const double norm = std::hypot(x[disk.first], x[disk.second]);
            const double radius = disk.friction * x[disk.normal];
            if (norm <= radius) {
                break;
            }
            const double scale = radius > 0 ? std::nextafter(radius / norm, 0.0) : 0;
            x[disk.first] *= scale;
            x[disk.second] *= scale;
        }
    }
    for (size_t i = 0; i < n; ++i) {
        if (!std::isfinite(x[i]) || (!tangent[i] && (x[i] < lower[i] || x[i] > upper[i]))) {
            return false;
        }
        if (tangent[i]) {
            continue;
        }
        double value = -rhs[i];
        for (size_t j = 0; j < n; ++j) {
            value += matrix[i * n + j] * x[j];
        }
        if (!std::isfinite(value)) {
            return false;
        }
        if ((x[i] > lower[i] && value > 1e-8) || (x[i] < upper[i] && value < -1e-8)) {
            return false;
        }
    }
    for (const auto& disk : disks) {
        if (std::hypot(x[disk.first], x[disk.second]) > disk.friction * x[disk.normal]) {
            return false;
        }
    }
    return residual(matrix, rhs, lower, upper, disks, x) <= 1e-8;
}

// Each sweep updates scalar rows by projected Gauss-Seidel, then both
// tangents together on their current load disk. For a positive definite
// tangent block 2/trace is the optimal scalar step for its two eigenvalues.
inline bool boundedSweeps(const std::vector<double>& matrix, const std::vector<double>& rhs,
                          const std::vector<double>& lower, const std::vector<double>& upper,
                          const std::vector<Disk>& disks, std::vector<double>& impulse, int budget,
                          int& sweeps) {
    const size_t count = impulse.size();
    std::vector<bool> tangent(count, false);
    for (const auto& disk : disks) {
        tangent[disk.first] = true;
        tangent[disk.second] = true;
    }
    auto speed = [&](size_t row) {
        const auto start = matrix.begin() + row * count;
        return std::inner_product(start, start + count, impulse.begin(), -rhs[row]);
    };
    for (sweeps = 0; sweeps < budget;) {
        ++sweeps;
        for (size_t row = 0; row < count; ++row) {
            if (tangent[row]) {
                continue;
            }
            const double diagonal = matrix[row * count + row];
            if (!(diagonal > 0)) {
                return false;
            }
            impulse[row] = std::clamp(impulse[row] - speed(row) / diagonal, lower[row], upper[row]);
        }
        for (const auto& disk : disks) {
            const auto a = disk.first;
            const auto b = disk.second;
            const double trace = matrix[a * count + a] + matrix[b * count + b];
            if (!(trace > 0)) {
                return false;
            }
            const double u = impulse[a] - 2 * speed(a) / trace;
            const double v = impulse[b] - 2 * speed(b) / trace;
            const double length = std::hypot(u, v);
            const double radius = disk.friction * impulse[disk.normal];
            const double scale = length > radius ? radius / length : 1;
            impulse[a] = scale * u;
            impulse[b] = scale * v;
        }
        if (residual(matrix, rhs, lower, upper, disks, impulse) <= 1e-10 &&
            validate(matrix, rhs, lower, upper, disks, impulse)) {
            return true;
        }
    }
    return false;
}

// A coordinate contributes neither relative speed nor reaction when its
// response row and column and its target are exactly zero. Check both sides
// of the matrix before choosing its zero-impulse representative.
inline bool inactiveTangent(const std::vector<double>& matrix, const std::vector<double>& rhs,
                            size_t row) {
    const size_t count = rhs.size();
    if (rhs[row] != 0 || matrix[row * count + row] != 0) {
        return false;
    }
    for (size_t column = 0; column < count; ++column) {
        if (matrix[row * count + column] != 0 || matrix[column * count + row] != 0) {
            return false;
        }
    }
    return true;
}

// Build the correction using either the original response or its restriction
// to the retained coordinates. Both use the same contact branch at the iterate.
inline bool projectedContactCorrection(const std::vector<double>& matrix, const std::vector<double>& rhs,
                                       const std::vector<double>& upper, const std::vector<Disk>& disks,
                                       const std::vector<double>& impulses, const std::vector<double>& speed,
                                       const std::vector<std::pair<size_t, double>>& fixedScalarImpulses,
                                       const ProjectedContactResponse* projection, bool rankRevealing,
                                       std::vector<double>& step) {
    const size_t count = rhs.size();
    const size_t width = projection ? projection->dimension() : count;
    const size_t stride = projection ? width + 1 : width;
    const auto local = [&](size_t row) {
        return projection ? projection->index(row) : row;
    };
    const auto projectedResponse = projection ? projection->augmentedResponse() : std::vector<double>{};
    const auto& coefficients = projection ? projectedResponse : matrix;
    auto derivative = coefficients;
    auto defect = speed;
    const auto fixImpulse = [&](size_t row, double value) {
        const size_t index = local(row);
        auto first = derivative.begin() + index * stride;
        std::fill_n(first, stride, 0);
        first[index] = 1;
        defect[row] = impulses[row] - value;
    };
    for (const auto& [row, value] : fixedScalarImpulses) {
        fixImpulse(row, value);
    }
    for (const auto& disk : disks) {
        const size_t normal = disk.normal;
        const size_t first = disk.first;
        const size_t second = disk.second;
        const double response = std::max({matrix[normal * count + normal],
                                          matrix[first * count + first],
                                          matrix[second * count + second]});
        if (!(response > 0)) {
            return false;
        }

        if (disk.friction == 0) {
            const double predicted = impulses[normal] - speed[normal] / response;
            if (predicted < 0 || predicted > upper[normal]) {
                fixImpulse(normal, std::clamp(predicted, 0.0, upper[normal]));
            }
            fixImpulse(first, 0);
            fixImpulse(second, 0);
            continue;
        }

        // The de Saxce correction makes projection on the impulse cone
        // equivalent to separate normal complementarity and Coulomb slip.
        const double slip = std::hypot(speed[first], speed[second]);
        const double correctedNormalSpeed = speed[normal] + disk.friction * slip;
        const double trialNormal = impulses[normal] - correctedNormalSpeed / response;
        const double trialFirst = impulses[first] - speed[first] / response;
        const double trialSecond = impulses[second] - speed[second] / response;
        const double length = std::hypot(trialFirst, trialSecond);
        const double coneScale = 1 + disk.friction * disk.friction;
        const double sideNormal = (trialNormal + disk.friction * length) / coneScale;
        const bool inside = length <= disk.friction * trialNormal && trialNormal >= 0;
        const double uncappedNormal = inside ? trialNormal : std::max(0.0, sideNormal);

        if (uncappedNormal == 0 || upper[normal] == 0) {
            for (size_t row : {normal, first, second}) {
                fixImpulse(row, 0);
            }
            continue;
        }

        const size_t normalIndex = local(normal);
        const size_t firstIndex = local(first);
        const size_t secondIndex = local(second);
        const auto* normalResponse = coefficients.data() + normalIndex * stride;
        const auto* firstResponse = coefficients.data() + firstIndex * stride;
        const auto* secondResponse = coefficients.data() + secondIndex * stride;
        auto* normalDerivative = derivative.data() + normalIndex * stride;
        auto* firstDerivative = derivative.data() + firstIndex * stride;
        auto* secondDerivative = derivative.data() + secondIndex * stride;
        const double slipFirst = slip > 0 ? speed[first] / slip : 0;
        const double slipSecond = slip > 0 ? speed[second] / slip : 0;
        const auto correctedNormalDerivative = [&](size_t column) {
            return normalResponse[column] + disk.friction *
                    (slipFirst * firstResponse[column] + slipSecond * secondResponse[column]);
        };
        const auto setStickingTangents = [&] {
            // Regularization applies to the candidate correction.
            const double damping = response * std::sqrt(std::numeric_limits<double>::epsilon());
            for (size_t row : {first, second}) {
                if (inactiveTangent(matrix, rhs, row)) {
                    fixImpulse(row, 0);
                } else {
                    const size_t index = local(row);
                    derivative[index * stride + index] += damping;
                }
            }
        };
        if (inside && uncappedNormal <= upper[normal]) {
            defect[normal] = correctedNormalSpeed;
            for (size_t column = 0; column < stride; ++column) {
                normalDerivative[column] = correctedNormalDerivative(column);
            }
            setStickingTangents();
            continue;
        }

        // A saturated projection fixes the normal and uses the disk at that load.
        const bool capped = uncappedNormal > upper[normal];
        const double projectedNormal = std::min(uncappedNormal, upper[normal]);
        const double radius = disk.friction * projectedNormal;
        if (capped && length <= radius) {
            fixImpulse(normal, upper[normal]);
            setStickingTangents();
            continue;
        }

        const std::array<double, 2> direction{trialFirst / length, trialSecond / length};
        const double radiusRatio = radius / length;
        defect[normal] = impulses[normal] - projectedNormal;
        defect[first] = impulses[first] - radius * direction[0];
        defect[second] = impulses[second] - radius * direction[1];
        // Differentiate the side of the cone and the unit tangent
        // direction. On the cap the derivative of normal load is zero.
        for (size_t column = 0; column < stride; ++column) {
            const double trialDx = double(column == firstIndex) - firstResponse[column] / response;
            const double trialDy = double(column == secondIndex) - secondResponse[column] / response;
            const double radialDerivative = direction[0] * trialDx + direction[1] * trialDy;
            const double projectedNormalDerivative = capped ? 0 :
                    (double(column == normalIndex) - correctedNormalDerivative(column) / response +
                     disk.friction * radialDerivative) / coneScale;
            normalDerivative[column] = double(column == normalIndex) - projectedNormalDerivative;
            const double radiusDerivative = disk.friction * projectedNormalDerivative;
            firstDerivative[column] = double(column == firstIndex) - direction[0] * radiusDerivative -
                    radiusRatio * (trialDx - direction[0] * radialDerivative);
            secondDerivative[column] = double(column == secondIndex) - direction[1] * radiusDerivative -
                    radiusRatio * (trialDy - direction[1] * radialDerivative);
        }
    }

    // Clamp and sliding rows have impulse units. Sticking and free rows have
    // speed units. Equilibrate the correction equations before pivoting.
    auto system = projection ? std::vector<double>(width * width) : std::move(derivative);
    const auto& unscaled = projection ? derivative : system;
    std::vector<double> targets(width);
    for (size_t row = 0; row < width; ++row) {
        const auto* entries = unscaled.data() + row * stride;
        const auto largest = std::max_element(entries, entries + width, [](double a, double b) {
            return std::abs(a) < std::abs(b);
        });
        const double scale = std::abs(*largest);
        if (!(scale > 0) || !std::isfinite(scale)) {
            return false;
        }
        for (size_t column = 0; column < width; ++column) {
            system[row * width + column] = entries[column] / scale;
        }
        const double shifted = projection ? defect[projection->originalRow(row)] + entries[width] : defect[row];
        targets[row] = -shifted / scale;
    }
    if (rankRevealing) {
        // Zero change in the null space keeps an arbitrary contact load
        // exchange out of this candidate correction. The equations are
        // row-scaled above, so the rank cutoff is dimensionless.
        std::vector<std::vector<double>> equations(width);
        for (size_t row = 0; row < width; ++row) {
            const auto first = system.begin() + row * width;
            equations[row].assign(first, first + width);
        }
        std::vector<std::vector<double>> basis;
        std::vector<double> coordinates;
        if (!articulation_contact::fitStickingAffineSpace(equations, targets, width, basis, coordinates,
                                                          std::numeric_limits<double>::epsilon())) {
            return false;
        }
        step.assign(width, 0);
        for (size_t axis = 0; axis < coordinates.size(); ++axis) {
            for (size_t column = 0; column < width; ++column) {
                step[column] += basis[axis][column] * coordinates[axis];
            }
        }
    } else if (!articulation::solveDenseLinear(std::move(system), std::move(targets), step)) {
        return false;
    }
    return !projection || projection->recover(step, speed);
}

// Differentiate the scalar bounds and projections of the complete contact
// impulse. Accept the updated impulse using the original rows and disks.
inline bool boundedProjectedContact(const std::vector<double>& matrix, const std::vector<double>& rhs,
                                    const std::vector<double>& lower, const std::vector<double>& upper,
                                    const std::vector<Disk>& disks, std::vector<double>& impulses,
                                    int budget, int& sweeps, bool rankRevealing = false) {
    const size_t count = rhs.size();
    std::vector<bool> contactRow(count, false);
    for (const auto& disk : disks) {
        if (lower[disk.normal] != 0) {
            return false;
        }
        contactRow[disk.normal] = true;
        contactRow[disk.first] = true;
        contactRow[disk.second] = true;
    }
    sweeps = 0;
    if (budget <= 0) {
        return false;
    }
    ProjectedContactResponse projection(matrix, count);
    std::vector<double> speed(count);
    std::vector<size_t> freeRows;
    std::vector<std::pair<size_t, double>> fixedScalarImpulses;
    const auto updateSpeeds = [&] {
        // Group independent equations so their multiply-add chains overlap.
        // Each equation still sums its columns in the original order.
        constexpr size_t groupSize = 4;
        size_t row = 0;
        for (; row + groupSize <= count; row += groupSize) {
            std::array<double, groupSize> values;
            std::array<const double*, groupSize> coefficients;
            for (size_t entry = 0; entry < groupSize; ++entry) {
                values[entry] = -rhs[row + entry];
                coefficients[entry] = matrix.data() + (row + entry) * count;
            }
            for (size_t column = 0; column < count; ++column) {
                const double impulse = impulses[column];
                for (size_t entry = 0; entry < groupSize; ++entry) {
                    values[entry] += coefficients[entry][column] * impulse;
                }
            }
            std::copy(values.begin(), values.end(), speed.begin() + row);
        }
        for (; row < count; ++row) {
            const auto first = matrix.begin() + row * count;
            speed[row] = std::inner_product(first, first + count, impulses.begin(), -rhs[row]);
        }
    };
    updateSpeeds();
    while (sweeps < budget) {
        ++sweeps;
        freeRows.clear();
        fixedScalarImpulses.clear();
        for (size_t row = 0; row < count; ++row) {
            if (contactRow[row]) {
                continue;
            }
            const double response = matrix[row * count + row];
            if (!(response > 0)) {
                return false;
            }
            const double predicted = impulses[row] - speed[row] / response;
            if (predicted < lower[row] || predicted > upper[row]) {
                fixedScalarImpulses.emplace_back(row, std::clamp(predicted, lower[row], upper[row]));
            } else {
                freeRows.push_back(row);
            }
        }
        std::vector<double> step;
        // The first update uses the complete equations. If a later projected
        // correction fails, solve them again from the same iterate and budget.
        const auto solve = [&](const ProjectedContactResponse* response) {
            return projectedContactCorrection(matrix, rhs, upper, disks, impulses, speed,
                                              fixedScalarImpulses, response, rankRevealing, step);
        };
        const bool reduced = sweeps > 1 && projection.prepare(freeRows, speed) && solve(&projection);
        if (!reduced && !solve(nullptr)) {
            return false;
        }
        for (size_t row = 0; row < count; ++row) {
            impulses[row] += step[row];
        }
        // Acceptance and the next correction both use this updated impulse.
        updateSpeeds();
        const double error = projectedResidual(matrix, lower, upper, disks, impulses,
                                               [&](size_t row) { return speed[row]; });
        if (error <= 1e-10) {
            if (rankRevealing) {
                // An otherwise converged correction can leave a unilateral
                // impulse just outside its interval by roundoff. Validate the
                // clamped candidate again against every original equation.
                for (size_t row = 0; row < count; ++row) {
                    impulses[row] = std::clamp(impulses[row], lower[row], upper[row]);
                }
            }
            if (validate(matrix, rhs, lower, upper, disks, impulses)) {
                return true;
            }
            // Validation can clamp impulses before rejecting the candidate.
            updateSpeeds();
        }
    }
    return false;
}

// Solve the selected bounded rows together. A rank-one sliding tangent
// imposes impulse = ±friction * normal impulse. Acceptance still uses the
// unchanged bounds and the full two-dimensional Coulomb disk.
inline bool boundedSuspensionSweeps(const std::vector<double>& matrix, const std::vector<double>& rhs,
                                    const std::vector<double>& lower, const std::vector<double>& upper,
                                    std::vector<Disk> disks, std::vector<double>& impulses,
                                    int budget, int& sweeps) {
    const size_t count = rhs.size();
    std::vector<bool> tangent(count, false);
    for (auto& disk : disks) {
        // The first coordinate carries the motion for this candidate.
        if (inactiveTangent(matrix, rhs, disk.first)) {
            std::swap(disk.first, disk.second);
        }
        if (!(matrix[disk.first * count + disk.first] > 0) || !inactiveTangent(matrix, rhs, disk.second)) {
            return boundedProjectedContact(matrix, rhs, lower, upper, disks, impulses, budget, sweeps);
        }
        tangent[disk.first] = true;
        tangent[disk.second] = true;
    }

    std::vector<double> predicted(count);
    for (sweeps = 0; sweeps < budget;) {
        ++sweeps;
        auto equations = matrix;
        auto targets = rhs;
        const auto fixImpulse = [&](size_t row, double impulse) {
            auto first = equations.begin() + row * count;
            std::fill_n(first, count, 0);
            first[row] = 1;
            targets[row] = impulse;
        };
        for (size_t row = 0; row < count; ++row) {
            const double diagonal = matrix[row * count + row];
            if (diagonal <= 0) {
                if (!tangent[row]) {
                    return false;
                }
                continue;
            }
            const auto first = matrix.begin() + row * count;
            const double speed = std::inner_product(first, first + count, impulses.begin(), -rhs[row]);
            predicted[row] = impulses[row] - speed / diagonal;
            if (!tangent[row] && (predicted[row] < lower[row] || predicted[row] > upper[row])) {
                fixImpulse(row, std::clamp(predicted[row], lower[row], upper[row]));
            }
        }
        for (const auto& disk : disks) {
            fixImpulse(disk.second, 0);
            const double radius = disk.friction * std::max(0.0, impulses[disk.normal]);
            if (std::abs(predicted[disk.first]) > radius) {
                fixImpulse(disk.first, 0);
                equations[disk.first * count + disk.normal] = -std::copysign(disk.friction, predicted[disk.first]);
            }
        }
        if (!articulation::solveDenseLinear(std::move(equations), std::move(targets), impulses)) {
            const int used = sweeps;
            int remaining = 0;
            const bool accepted = boundedSweeps(matrix, rhs, lower, upper, disks, impulses, budget - used, remaining);
            sweeps += remaining;
            return accepted;
        }
        if (validate(matrix, rhs, lower, upper, disks, impulses)) {
            return true;
        }
    }
    return false;
}

// Refine a candidate within slabs around every original sticking equation.
// Separating contacts retain their unilateral inequality and exact zero load.
// All activity decisions are trial decisions; validate() checks the complete
// original complementarity and Coulomb laws before returning a candidate.
inline bool refine(const std::vector<double>& matrix, const std::vector<double>& rhs,
                   const std::vector<double>& lower, const std::vector<double>& upper,
                   const std::vector<Disk>& disks, std::vector<double>& x) {
    const size_t n = x.size();
    auto candidate = x;
    std::vector<bool> tangent(n, false), fixed(n, false);
    std::vector<double> fixedValue(n, 0), r(n);
    for (const auto& disk : disks) {
        tangent[disk.first] = tangent[disk.second] = true;
    }
    for (size_t i = 0; i < n; ++i) {
        r[i] = -rhs[i];
        for (size_t j = 0; j < n; ++j) {
            r[i] += matrix[i * n + j] * x[j];
        }
        if (!tangent[i]) {
            if (x[i] - lower[i] < 1e-6 && r[i] > 1e-8) {
                fixed[i] = true;
                fixedValue[i] = lower[i];
            } else if (upper[i] - x[i] < 1e-6 && r[i] < -1e-8) {
                fixed[i] = true;
                fixedValue[i] = upper[i];
            }
        }
    }
    for (const auto& disk : disks) {
        if (fixed[disk.normal]) {
            fixed[disk.first] = fixed[disk.second] = true;
        }
    }
    std::vector<size_t> free;
    for (size_t i = 0; i < n; ++i) {
        if (fixed[i]) {
            candidate[i] = fixedValue[i];
        } else {
            free.push_back(i);
        }
    }
    const size_t columns = free.size();
    std::vector<double> rows, low, high;
    for (size_t i = 0; i < n; ++i) {
        double norm = 0, target = rhs[i];
        for (size_t j = 0; j < n; ++j) {
            if (fixed[j]) {
                target -= matrix[i * n + j] * fixedValue[j];
            }
        }
        for (const auto j : free) {
            norm += matrix[i * n + j] * matrix[i * n + j];
        }
        norm = std::sqrt(norm);
        if (norm <= 1e-15) {
            continue;
        }
        for (const auto j : free) {
            rows.push_back(matrix[i * n + j] / norm);
        }
        low.push_back((target - 5e-9) / norm);
        high.push_back((target + 5e-9) / norm);
        if (fixed[i]) {
            if (tangent[i]) {
                low.back() = -std::numeric_limits<double>::infinity();
                high.back() = std::numeric_limits<double>::infinity();
            } else if (fixedValue[i] == lower[i]) {
                high.back() = std::numeric_limits<double>::infinity();
            } else {
                low.back() = -std::numeric_limits<double>::infinity();
            }
        }
    }
    std::vector<double> correction(low.size(), 0), coneCorrection(n, 0), z(columns);
    for (size_t j = 0; j < columns; ++j) {
        z[j] = candidate[free[j]];
    }
    for (int sweep = 0; sweep < 256; ++sweep) {
        for (size_t i = 0; i < low.size(); ++i) {
            const auto* row = rows.data() + i * columns;
            double value = correction[i];
            for (size_t j = 0; j < columns; ++j) {
                value += row[j] * z[j];
            }
            const double delta = std::clamp(value, low[i], high[i]) - value;
            for (size_t j = 0; j < columns; ++j) {
                z[j] += (correction[i] + delta) * row[j];
            }
            correction[i] = -delta;
        }
        for (size_t j = 0; j < columns; ++j) {
            candidate[free[j]] = z[j];
        }
        for (size_t i = 0; i < n; ++i) {
            candidate[i] += coneCorrection[i];
        }
        const auto before = candidate;
        for (size_t i = 0; i < n; ++i) {
            if (!tangent[i]) {
                candidate[i] = std::clamp(candidate[i], lower[i], upper[i]);
            }
        }
        for (const auto& disk : disks) {
            const double length = std::hypot(candidate[disk.first], candidate[disk.second]),
                         mu = disk.friction;
            if (length <= mu * candidate[disk.normal]) {
                continue;
            }
            const double load = std::max(0.0, (candidate[disk.normal] + mu * length) / (1 + mu * mu));
            const double scale = mu * load / length;
            candidate[disk.normal] = load;
            candidate[disk.first] *= scale;
            candidate[disk.second] *= scale;
        }
        for (size_t i = 0; i < n; ++i) {
            if (fixed[i]) {
                candidate[i] = fixedValue[i];
            }
            coneCorrection[i] = before[i] - candidate[i];
        }
        for (size_t j = 0; j < columns; ++j) {
            z[j] = candidate[free[j]];
        }
        if (sweep % 16 == 0) {
            auto trial = candidate;
            if (validate(matrix, rhs, lower, upper, disks, trial)) {
                x = std::move(trial);
                return true;
            }
        }
    }
    return false;
}

inline bool solve(const std::vector<double>& matrix, const std::vector<double>& rhs,
                  std::vector<double> lower, std::vector<double> upper, const std::vector<Disk>& disks,
                  std::vector<double>& x, const SolveOptions& options = {}) {
    const size_t n = x.size();
    if (!n || disks.empty()) {
        return false;
    }
    Profile profile(options.profile);
    // Optional diagnostic minimum-load bias belongs only to the candidate QP.
    // Final acceptance and installed-response checks use the original matrix.
    const double loadBias = options.loadBias ? 1e-12 : 0;
    if (const auto* path = options.inputPath) {
        if (auto* file = std::fopen(path, "w")) {
            std::fprintf(file, "%zu %zu\n", n, disks.size());
            for (size_t i = 0; i < n; ++i) {
                std::fprintf(file, "%.17g %.17g %.17g %.17g", rhs[i], lower[i], upper[i], x[i]);
                for (size_t j = 0; j < n; ++j) {
                    std::fprintf(file, " %.17g", matrix[i * n + j]);
                }
                std::fprintf(file, "\n");
            }
            for (const auto& disk : disks) {
                std::fprintf(file, "%zu %zu %zu %.17g\n", disk.normal, disk.first, disk.second,
                             disk.friction);
            }
            std::fclose(file);
        }
    }
    std::vector<bool> tangent(n, false);
    for (const auto& disk : disks) {
        if (!(disk.friction > 0) || disk.normal >= n || disk.first >= n || disk.second >= n) {
            return false;
        }
        tangent[disk.first] = tangent[disk.second] = true;
        lower[disk.first] = lower[disk.second] = -std::numeric_limits<double>::max();
        upper[disk.first] = upper[disk.second] = std::numeric_limits<double>::max();
    }
    std::vector<size_t> lows, highs;
    for (size_t i = 0; i < n; ++i) {
        if (!(matrix[i * n + i] > 0) || !std::isfinite(x[i])) {
            return false;
        }
        if (!tangent[i]) {
            if (lower[i] >= upper[i]) {
                return false;
            }
            if (lower[i] > -1e100) {
                lows.push_back(i);
            }
            if (upper[i] < 1e100) {
                highs.push_back(i);
            }
            x[i] = std::clamp(x[i], lower[i] + 1e-3, upper[i] - 1e-3);
        }
    }
    for (const auto& disk : disks) {
        x[disk.normal] = std::max(1.0, x[disk.normal]);
        const double length = std::hypot(x[disk.first], x[disk.second]);
        const double radius = disk.friction * x[disk.normal];
        if (length >= .9 * radius) {
            x[disk.first] *= .9 * radius / length;
            x[disk.second] *= .9 * radius / length;
        }
    }
    auto barrier = [&](const std::vector<double>& y, double tau, std::vector<double>* gradient,
                       std::vector<double>* hessian) {
        double value = 0;
        for (const auto& bound :
             {std::pair<const std::vector<size_t>*, bool>{&lows, true}, {&highs, false}}) {
            for (size_t i : *bound.first) {
                const double gap = bound.second ? y[i] - lower[i] : upper[i] - y[i];
                if (!(gap > 0)) {
                    return std::numeric_limits<double>::infinity();
                }
                value -= tau * std::log(gap);
                if (gradient) {
                    (*gradient)[i] += (bound.second ? -tau : tau) / gap;
                    (*hessian)[i * n + i] += tau / (gap * gap);
                }
            }
        }
        for (const auto& disk : disks) {
            const size_t ids[]{disk.normal, disk.first, disk.second};
            const double z = disk.friction * y[ids[0]], u = y[ids[1]], v = y[ids[2]],
                         det = z * z - u * u - v * v;
            if (!(det > 0) || !(z > 0)) {
                return std::numeric_limits<double>::infinity();
            }
            value -= tau * std::log(det);
            if (gradient) {
                const double d[]{2 * disk.friction * z, -2 * u, -2 * v};
                const double second[]{2 * disk.friction * disk.friction, -2, -2};
                for (size_t i = 0; i < 3; ++i) {
                    (*gradient)[ids[i]] -= tau * d[i] / det;
                    for (size_t j = 0; j < 3; ++j) {
                        (*hessian)[ids[i] * n + ids[j]] += tau * d[i] * d[j] / (det * det);
                    }
                    (*hessian)[ids[i] * n + ids[i]] -= tau * second[i] / det;
                }
            }
        }
        return value;
    };
    std::vector<double> correction(n, 0), r(n), gradient(n), direction(n), trial(n), delta(n);
    for (int outer = 0; outer < 64; ++outer) {
        for (size_t i = 0; i < n; ++i) {
            r[i] = -rhs[i];
            for (size_t j = 0; j < n; ++j) {
                r[i] += matrix[i * n + j] * x[j];
            }
        }
        std::vector<double> target(n, 0);
        for (const auto& disk : disks) {
            target[disk.normal] = disk.friction * std::hypot(r[disk.first], r[disk.second]);
        }
        const double relaxation = options.direct ? 1.0 : .5;
        for (size_t i = 0; i < n; ++i) {
            correction[i] = (1 - relaxation) * correction[i] + relaxation * target[i];
        }
        // Restore strict interior for the coarse barrier, using only a
        // candidate impulse. A nearly active previous fine barrier otherwise
        // leaves the next coarse Hessian numerically singular.
        for (size_t i : lows) {
            x[i] = std::max(x[i], lower[i] + 1e-3);
        }
        for (size_t i : highs) {
            x[i] = std::min(x[i], upper[i] - 1e-3);
        }
        for (const auto& disk : disks) {
            const double length = std::hypot(x[disk.first], x[disk.second]),
                         radius = disk.friction * x[disk.normal];
            if (length > .99 * radius) {
                x[disk.first] *= .99 * radius / length;
                x[disk.second] *= .99 * radius / length;
            }
        }
        for (int exponent = outer == 0 ? 0 : 4; exponent <= 14; ++exponent) {
            const double tau = std::pow(10.0, -exponent);
            for (int iteration = 0; iteration < 16; ++iteration) {
                std::vector<double> hessian = matrix;
                std::fill(gradient.begin(), gradient.end(), 0);
                const double phi = barrier(x, tau, &gradient, &hessian);
                if (!std::isfinite(phi)) {
                    return false;
                }
                for (size_t i = 0; i < n; ++i) {
                    r[i] = -rhs[i] + correction[i];
                    for (size_t j = 0; j < n; ++j) {
                        r[i] += matrix[i * n + j] * x[j];
                    }
                    r[i] += loadBias * x[i];
                    hessian[i * n + i] += loadBias;
                    gradient[i] += r[i];
                    direction[i] = -gradient[i];
                }
                const auto factorStart = Profile::Clock::now();
                const bool factored = cholesky(std::move(hessian), direction, direction);
                profile.factorSeconds +=
                    std::chrono::duration<double>(Profile::Clock::now() - factorStart).count();
                ++profile.factors;
                if (!factored) {
                    return false;
                }
                double descent = 0;
                for (size_t i = 0; i < n; ++i) {
                    descent += gradient[i] * direction[i];
                }
                // A coarse barrier subproblem need only be solved to its own
                // scale. Driving every barrier to an absolute 1e-18 Newton
                // decrement wastes factorizations before the next tau update.
                // This stops candidate work only; the original-law validator
                // below still decides physical acceptance at 1e-8 m/s.
                if (-descent < std::max(1e-18, tau * 1e-6)) {
                    break;
                }
                bool accepted = false;
                const auto lineStart = Profile::Clock::now();
                for (int backtrack = 0; backtrack < 50; ++backtrack) {
                    ++profile.lineTrials;
                    const double alpha = std::ldexp(1.0, -backtrack);
                    for (size_t i = 0; i < n; ++i) {
                        delta[i] = alpha * direction[i];
                        trial[i] = x[i] + delta[i];
                    }
                    double change = barrier(trial, tau, nullptr, nullptr) - phi;
                    if (!std::isfinite(change)) {
                        continue;
                    }
                    for (size_t i = 0; i < n; ++i) {
                        double response = 0;
                        for (size_t j = 0; j < n; ++j) {
                            response += matrix[i * n + j] * delta[j];
                        }
                        change += r[i] * delta[i] + .5 * delta[i] * (response + loadBias * delta[i]);
                    }
                    if (change <= .01 * alpha * descent) {
                        x = trial;
                        accepted = true;
                        break;
                    }
                }
                profile.lineSearchSeconds +=
                    std::chrono::duration<double>(Profile::Clock::now() - lineStart).count();
                if (!accepted) {
                    break;
                }
            }
            // Once a barrier stage has found a close physical candidate,
            // refinement can satisfy the original laws without completing all
            // remaining ill-conditioned fine-barrier factorizations.
            if (exponent >= 6 && options.refine && residual(matrix, rhs, lower, upper, disks, x) < 1e-6) {
                auto candidate = x;
                const auto refineStart = Profile::Clock::now();
                const bool refined = refine(matrix, rhs, lower, upper, disks, candidate);
                profile.refineSeconds +=
                    std::chrono::duration<double>(Profile::Clock::now() - refineStart).count();
                ++profile.refinements;
                if (refined) {
                    x = std::move(candidate);
                    return true;
                }
            }
        }
        const double error = residual(matrix, rhs, lower, upper, disks, x);
        if (error < 1e-6 && options.refine) {
            auto candidate = x;
            const auto refineStart = Profile::Clock::now();
            const bool refined = refine(matrix, rhs, lower, upper, disks, candidate);
            profile.refineSeconds +=
                std::chrono::duration<double>(Profile::Clock::now() - refineStart).count();
            ++profile.refinements;
            if (refined) {
                x = std::move(candidate);
                return true;
            }
        }
        if (const auto* path = options.outputPath) {
            if (auto* file = std::fopen(path, "w")) {
                for (const auto value : x) {
                    std::fprintf(file, "%.17g\n", value);
                }
                std::fclose(file);
            }
        }
        if (options.trace) {
            std::fprintf(stderr, "cone_candidate outer=%d residualMps=%.12g\n", outer, error);
        }
        if (error <= 1e-8) {
            auto candidate = x;
            if (validate(matrix, rhs, lower, upper, disks, candidate)) {
                x = std::move(candidate);
                return true;
            }
        }
    }
    return false;
}
} // namespace articulation_cone
