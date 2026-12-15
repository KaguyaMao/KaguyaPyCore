// Common solve of actual Bullet normal, friction and bilateral rows. No projected
// positions or velocities: only the physical row impulses are installed.
#pragma once
#include "BulletDynamics/Featherstone/btMultiBodyConstraintSolver.h"
#include "BulletDynamics/MLCPSolvers/btDantzigLCP.h"
#include <array>
#include <vector>
#include <cstdint>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numeric>
#include <stdexcept>
#include <chrono>
#include <type_traits>
#include <unordered_map>
#include "cone_candidate.h"
#include "interior_contact.h"
#include "internal_face_contacts.h"
#include "material_friction.h"
#include "active_column_basis.h"
#include "sticking_affine.h"
#include "sticking_fit_check.h"

struct CoupledSolverOptions {
    bool dantzig = false;
    bool reactivate = false;
    bool forceCone = false;
    bool coneFallback = false;
    bool diagnostics = false;
    bool trace = false;
    const char* stickingMatrixPath = nullptr;
    const char* finalMatrixPath = nullptr;
    const char* failurePath = nullptr;
    articulation_cone::SolveOptions cone;
};

class CoupledContactSolver : public btMultiBodyConstraintSolver {
public:
    enum class BoundedRows { None, PointContact, SuspensionContact, MixedMaterialContact };

private:
    // Store the fixed off-diagonal response in original column order.
    // Each solve reads the diagonal from its current row to include compliance.
    class ResponseColumns {
        struct Entry {
            size_t column;
            btScalar coefficient;
        };

        std::vector<size_t> starts;
        std::vector<size_t> diagonals;
        std::vector<Entry> entries;

    public:
        void reset(size_t count) {
            starts.resize(count + 1);
            starts[0] = 0;
            diagonals.resize(count);
            entries.clear();
        }

        void appendRow(const btScalar* row, size_t index, size_t count) {
            for (size_t column = 0; column < index; ++column) {
                if (row[column] != 0) {
                    entries.push_back({column, row[column]});
                }
            }
            diagonals[index] = entries.size();
            for (size_t column = index + 1; column < count; ++column) {
                if (row[column] != 0) {
                    entries.push_back({column, row[column]});
                }
            }
            starts[index + 1] = entries.size();
        }

        void rebuild(const std::vector<btScalar>& matrix, size_t count) {
            reset(count);
            for (size_t row = 0; row < count; ++row) {
                appendRow(matrix.data() + row * count, row, count);
            }
        }

        template<typename Scalar>
        double sum(const btScalar* row, size_t index, const std::vector<Scalar>& impulses, double initial,
                   bool finiteImpulses = true) const {
            // Zero times a non-finite impulse contributes NaN in the full product.
            if (!finiteImpulses) {
                return std::inner_product(row, row + impulses.size(), impulses.begin(), initial);
            }
            const auto accumulate = [&](size_t begin, size_t end) {
                for (size_t i = begin; i < end; ++i) {
                    const auto& entry = entries[i];
                    initial += entry.coefficient * impulses[entry.column];
                }
            };
            accumulate(starts[index], diagonals[index]);
            initial += row[index] * impulses[index];
            accumulate(diagonals[index], starts[index + 1]);
            return initial;
        }
    };

    CoupledSolverOptions options;
    uint64_t previousActive = 0;
    std::vector<int> cachedStates;
    bool dumpedFailure = false;
    std::vector<btScalar> responseCache;
    std::vector<btScalar> rawResponseDiagonal;
    ResponseColumns responseColumns;
    std::vector<double> lowerFactors;
    std::vector<double> schurColumns;

    template <typename Scalar> static decltype(auto) doubleValues(const std::vector<Scalar>& values) {
        if constexpr (std::is_same_v<Scalar, double>) {
            return (values);
        } else {
            return std::vector<double>(values.begin(), values.end());
        }
    }
    std::vector<btScalar> acceptedCandidate;
    bool acceptedCone = false;
    bool refreshResponses = true;

    bool usesBoundedSolve() const {
        return boundedRows != BoundedRows::None;
    }

    struct End {
        btMultiBody* tree;
        int body, jac, delta;
        btVector3 linear, angular, spin;
    };

protected:
    struct Equation {
        btSolverConstraint* rigid = nullptr;
        btMultiBodySolverConstraint* multi = nullptr;
        std::array<End, 2> ends;
        btScalar old, rhs, cfm, lower, upper;
    };
    struct Disk {
        size_t normal, first, second;
        double friction;
        std::array<btScalar, 3> beforeSweep{};
    };
    struct ContactPrediction {
        std::vector<btScalar> normal;
        std::vector<btScalar> tangent;
    };
    ContactPrediction rigidPrediction;
    ContactPrediction multiPrediction;
    int remainingSweeps = 0;
    bool distributeSticking(const std::vector<btScalar>& matrix, const std::vector<btScalar>& rhs,
                            const std::vector<Equation>& rows, const std::vector<Disk>& disks,
                            std::vector<btScalar>& x, const std::vector<size_t>& pivots = {},
                            const ResponseColumns* indexedColumns = nullptr) {
        ResponseColumns localColumns;
        if (!indexedColumns) {
            localColumns.rebuild(matrix, rows.size());
            indexedColumns = &localColumns;
        }
        // Each attempt publishes impulses only after the original full-row
        // and disk checks. Retry the original fit from the same impulse.
        return (!pivots.empty() && tryStickingDistribution(matrix, rhs, rows, disks, x, *indexedColumns, &pivots)) ||
               tryStickingDistribution(matrix, rhs, rows, disks, x, *indexedColumns);
    }

private:
    bool tryStickingDistribution(const std::vector<btScalar>& matrix, const std::vector<btScalar>& rhs,
                                 const std::vector<Equation>& rows, const std::vector<Disk>& disks,
                                 std::vector<btScalar>& x, const ResponseColumns& columns,
                                 const std::vector<size_t>* pivots = nullptr) {
        const size_t n = rows.size();
        const auto isFiniteImpulse = [](auto impulse) { return std::isfinite(impulse); };
        auto dumpMatrix = [&]() {
            if (!dumpedStickingFailure) {
                if (const auto* path = options.stickingMatrixPath) {
                    if (auto* file = std::fopen(path, "w")) {
                        std::fprintf(file, "%zu %zu\n", n, disks.size());
                        for (size_t i = 0; i < n; ++i) {
                            std::fprintf(file, "%.17g %.17g %.17g %.17g", double(rhs[i]),
                                         double(rows[i].lower), double(rows[i].upper), double(x[i]));
                            for (size_t j = 0; j < n; ++j) {
                                std::fprintf(file, " %.17g", double(matrix[i * n + j]));
                            }
                            std::fprintf(file, "\n");
                        }
                        for (const auto& disk : disks) {
                            std::fprintf(file, "%zu %zu %zu %.17g\n", disk.normal, disk.first, disk.second,
                                         disk.friction);
                        }
                        std::fclose(file);
                        dumpedStickingFailure = true;
                    }
                }
            }
        };
        std::vector<std::vector<double>> basis;
        std::vector<double> values;
        std::vector<std::vector<double>> candidates;
        std::vector<double> candidateValues;
        std::vector<bool> fixed(n, false);
        auto equation = [&](std::vector<double> row, double value) {
            const double norm = std::sqrt(std::inner_product(row.begin(), row.end(), row.begin(), 0.0));
            if (norm == 0) {
                return std::abs(value) <= 1e-8;
            }
            for (auto& v : row) {
                v /= norm;
            }
            value /= norm;
            candidates.push_back(std::move(row));
            candidateValues.push_back(value);
            return true;
        };
        const bool finiteSeed = std::all_of(x.begin(), x.end(), isFiniteImpulse);
        for (size_t i = 0; i < n; ++i) {
            const auto* responseRow = matrix.data() + i * n;
            const double residual = columns.sum(responseRow, i, x, -rhs[i], finiteSeed);
            if ((x[i] > rows[i].lower && x[i] < rows[i].upper) ||
                (rows[i].lower < rows[i].upper && std::abs(residual) <= 1e-8)) {
                if (!equation(std::vector<double>(matrix.begin() + i * n, matrix.begin() + (i + 1) * n),
                              -residual)) {
                    return false;
                }
            } else {
                fixed[i] = true;
                std::vector<double> row(n, 0);
                row[i] = 1;
                if (!equation(std::move(row), 0)) {
                    return false;
                }
            }
        }
        articulation_contact::sticking_detail::AffineReflectors reducedProjection;
        const bool fitted = pivots
            ? articulation_contact::fitStickingFromPivots(candidates, candidateValues, *pivots, fixed,
                                                         reducedProjection, values)
            : articulation_contact::fitStickingAffineSpace(candidates, candidateValues, n, basis, values);
        if (!fitted) {
            return false;
        }
        articulation_contact::StickingFitCheck fitCheck;
        if (pivots) {
            std::vector<double> particular(n);
            reducedProjection.project(particular, values);
            if (!fitCheck.prepare(candidates, candidateValues, particular)) {
                return false;
            }
        }
        const size_t rank = basis.size();
        // Redistribute about the validated solution, correcting its small
        // residual with the same pivoted/reorthogonalized row basis.
        std::vector<double> value(n, 0), affineCorrection(n, 0), coneCorrection(n, 0);
        // Begin with the minimum-norm impulse in the complete affine system.
        // A large arbitrary null-space load in the algebraic active-set answer
        // can make projection onto the friction cones needlessly ill-conditioned.
        for (size_t i = 0; i < n; ++i) {
            value[i] = -x[i];
        }
        if (pivots) {
            const auto initial = value;
            reducedProjection.project(value, values);
            if (!fitCheck.acceptsProjection(initial, value)) {
                return false;
            }
        } else {
            for (size_t r = 0; r < rank; ++r) {
                const double coordinate =
                    values[r] + std::inner_product(x.begin(), x.end(), basis[r].begin(), 0.0);
                for (size_t i = 0; i < n; ++i) {
                    value[i] += coordinate * basis[r][i];
                }
            }
        }
        const int budget = 4096;
        for (int iteration = 0; iteration < budget; ++iteration) {
            auto projected = value;
            for (size_t i = 0; i < n; ++i) {
                projected[i] += affineCorrection[i];
            }
            const auto before = projected;
            if (pivots) {
                reducedProjection.project(projected, values);
                if (!fitCheck.acceptsProjection(before, projected)) {
                    return false;
                }
            } else {
                for (size_t r = 0; r < basis.size(); ++r) {
                    const double correction =
                        values[r] - std::inner_product(projected.begin(), projected.end(), basis[r].begin(), 0.0);
                    for (size_t i = 0; i < n; ++i) {
                        projected[i] += correction * basis[r][i];
                    }
                }
            }
            for (size_t i = 0; i < n; ++i) {
                affineCorrection[i] = before[i] - projected[i];
                value[i] = projected[i] + coneCorrection[i];
            }
            const auto coneBefore = value;
            for (size_t i = 0; i < n; ++i) {
                value[i] += x[i];
            }
            for (size_t i = 0; i < n; ++i) {
                value[i] = std::clamp(value[i], double(rows[i].lower), double(rows[i].upper));
            }
            for (const auto& disk : disks) {
                const double normal = value[disk.normal],
                             tangent = std::hypot(value[disk.first], value[disk.second]), mu = disk.friction;
                if (tangent <= mu * normal) {
                    continue;
                }
                const double load =
                    std::clamp((normal + mu * tangent) / (1 + mu * mu), 0.0, double(rows[disk.normal].upper));
                const double scale = tangent > 0 ? std::nextafter(mu * load / tangent, 0.0) : 0;
                value[disk.normal] = load;
                value[disk.first] *= scale;
                value[disk.second] *= scale;
            }
            for (size_t i = 0; i < n; ++i) {
                value[i] -= x[i];
                coneCorrection[i] = coneBefore[i] - value[i];
            }
            auto candidate = value;
            for (size_t i = 0; i < n; ++i) {
                candidate[i] += x[i];
            }
            for (size_t i = 0; i < n; ++i) {
                if (fixed[i]) {
                    candidate[i] = x[i];
                }
            }
            for (const auto& disk : disks) {
                const double radius = disk.friction * candidate[disk.normal];
                for (int pass = 0;
                     pass < 4 && std::hypot(candidate[disk.first], candidate[disk.second]) > radius; ++pass) {
                    const double scale =
                        radius > 0
                            ? std::nextafter(
                                  radius / std::hypot(candidate[disk.first], candidate[disk.second]), 0.0)
                            : 0;
                    candidate[disk.first] *= scale;
                    candidate[disk.second] *= scale;
                }
            }
            const bool finiteCandidate = std::all_of(candidate.begin(), candidate.end(), isFiniteImpulse);
            bool valid = true;
            for (size_t i = 0; i < n; ++i) {
                const auto* responseRow = matrix.data() + i * n;
                const double residual = columns.sum(responseRow, i, candidate, -rhs[i], finiteCandidate);
                if (!std::isfinite(candidate[i]) || candidate[i] < rows[i].lower ||
                    candidate[i] > rows[i].upper || (candidate[i] > rows[i].lower && residual > 1e-8) ||
                    (candidate[i] < rows[i].upper && residual < -1e-8)) {
                    valid = false;
                    break;
                }
            }
            for (const auto& disk : disks) {
                if (std::hypot(candidate[disk.first], candidate[disk.second]) >
                    disk.friction * candidate[disk.normal]) {
                    valid = false;
                }
            }
            if (valid) {
                x.assign(candidate.begin(), candidate.end());
                ++distributionSuccesses;
                distributionIterations += iteration + 1;
                return true;
            }
            if (options.diagnostics && iteration == budget - 1 && diskFailures < 2) {
                dumpMatrix();
                double maxResidual = 0, maxDisk = 0;
                size_t worst = 0;
                for (size_t i = 0; i < n; ++i) {
                    const auto* responseRow = matrix.data() + i * n;
                    const double r = columns.sum(responseRow, i, candidate, -rhs[i], finiteCandidate);
                    if (candidate[i] > rows[i].lower && r > maxResidual) {
                        maxResidual = r;
                        worst = i;
                    }
                    if (candidate[i] < rows[i].upper && -r > maxResidual) {
                        maxResidual = -r;
                        worst = i;
                    }
                }
                for (const auto& disk : disks) {
                    maxDisk = std::max(maxDisk, std::hypot(candidate[disk.first], candidate[disk.second]) -
                                                    disk.friction * candidate[disk.normal]);
                }
                std::fprintf(stderr,
                             "sticking_distribution_failed rank=%zu residual=%.12g disk=%.12g row=%zu "
                             "fixed=%d old=%.12g candidate=%.12g bounds=[%.12g,%.12g]\n",
                             basis.size(), maxResidual, maxDisk, worst, bool(fixed[worst]), double(x[worst]),
                             candidate[worst], double(rows[worst].lower), double(rows[worst].upper));
            }
        }
        return false;
    }
    // Factor the scaled free response in the current pivot order. Store L
    // by columns and D on the diagonal for the direction and basis.
#if defined(__GNUC__) && !defined(__clang__) && defined(__ELF__) && defined(__x86_64__)
    [[gnu::target_clones("avx2", "default"), gnu::optimize("fp-contract=off")]]
#endif
    size_t factorActiveResponse(const std::vector<btScalar>& matrix, const std::vector<double>& gradient,
                                std::vector<size_t>& ids, std::vector<double>& scale,
                                std::vector<double>& b, std::vector<double>& diagonal) {
        const size_t n = gradient.size();
        const size_t k = ids.size();
        lowerFactors.resize(k * k);
        schurColumns.resize(k * k);
        std::vector<double> schurDiagonal(k);
        for (size_t i = 0; i < k; ++i) {
            const double response = matrix[ids[i] * n + ids[i]];
            if (response > 0) {
                scale[i] = 1 / std::sqrt(response);
            }
            schurDiagonal[i] = response * scale[i] * scale[i];
            b[i] = -gradient[ids[i]] * scale[i];
        }

        // The diagonal selects the next pivot. Assemble its column from the
        // original response and replay earlier Schur updates in pivot order.
        // Keep the entries before division to preserve the Schur products.
        size_t rank = 0;
        for (; rank < k; ++rank) {
            size_t pivot = rank;
            for (size_t i = rank + 1; i < k; ++i) {
                if (schurDiagonal[i] > schurDiagonal[pivot]) {
                    pivot = i;
                }
            }
            if (schurDiagonal[pivot] < 1e-12) {
                break;
            }
            if (pivot != rank) {
                for (size_t i = 0; i < rank; ++i) {
                    std::swap(schurColumns[i * k + pivot], schurColumns[i * k + rank]);
                    std::swap(lowerFactors[i * k + pivot], lowerFactors[i * k + rank]);
                }
                std::swap(schurDiagonal[pivot], schurDiagonal[rank]);
                std::swap(ids[pivot], ids[rank]);
                std::swap(scale[pivot], scale[rank]);
                std::swap(b[pivot], b[rank]);
            }
            diagonal[rank] = schurDiagonal[rank];
            auto* column = schurColumns.data() + rank * k;
            for (size_t i = rank + 1; i < k; ++i) {
                column[i] = matrix[ids[i] * n + ids[rank]] * scale[i] * scale[rank];
            }
            for (size_t previous = 0; previous < rank; ++previous) {
                const double pivotEntry = schurColumns[previous * k + rank];
                if (pivotEntry == 0) {
                    continue;
                }
                const auto* factors = lowerFactors.data() + previous * k;
                for (size_t i = rank + 1; i < k; ++i) {
                    column[i] -= factors[i] * pivotEntry;
                }
            }
            auto* factors = lowerFactors.data() + rank * k;
            for (size_t i = rank + 1; i < k; ++i) {
                const double factor = column[i] / diagonal[rank];
                factors[i] = factor;
                if (factor == 0) {
                    continue;
                }
                b[i] -= factor * b[rank];
                schurDiagonal[i] -= factor * column[i];
            }
        }
        return rank;
    }

protected:
    bool feasibleLcp(const std::vector<btScalar>& matrix, const std::vector<btScalar>& rhs,
                     const std::vector<Equation>& equations, std::vector<btScalar>& x,
                     bool reuseBasis = true, std::vector<size_t>* pivots = nullptr,
                     const ResponseColumns* indexedColumns = nullptr) {
        if (pivots) {
            pivots->clear();
        }
        const size_t n = equations.size();
        const double tolerance = 1e-8;
        x.resize(n);
        std::vector<int> state(n);
        for (size_t i = 0; i < n; ++i) {
            x[i] = std::clamp(equations[i].old, equations[i].lower, equations[i].upper);
        }
        for (size_t i = 0; i < n; ++i) {
            state[i] = x[i] == equations[i].lower ? -1 : x[i] == equations[i].upper ? 1 : 0;
        }
        // The response is fixed through this active-set search. Store its
        // exact nonzeros in row order so each pass still checks the full
        // equation in the original order. The world response index includes
        // every diagonal and is shared when compliance changes only that entry.
        ResponseColumns localColumns;
        if (!indexedColumns) {
            localColumns.rebuild(matrix, n);
            indexedColumns = &localColumns;
        }
        const auto rowResidual = [&](size_t row, const auto& impulses, double initial) {
            return indexedColumns->sum(matrix.data() + row * n, row, impulses, initial);
        };
        std::vector<double> gradient(n);
        ActiveColumnBasis columnBasis;
        for (size_t pass = 0; pass < 2 * n + 32; ++pass) {
            ++feasiblePasses;
            // Skipping a zero product is valid for finite impulses only.
            for (const auto impulse : x) {
                if (!std::isfinite(impulse)) {
                    return false;
                }
            }
            bool valid = true;
            for (size_t i = 0; i < n; ++i) {
                gradient[i] = rowResidual(i, x, -rhs[i]);
                if (!std::isfinite(gradient[i])) {
                    return false;
                }
                if ((x[i] < equations[i].upper && gradient[i] < -tolerance) ||
                    (x[i] > equations[i].lower && gradient[i] > tolerance)) {
                    valid = false;
                }
            }
            if (valid) {
                if (pivots) {
                    *pivots = columnBasis.pivotRows();
                }
                maxFeasiblePasses = std::max(maxFeasiblePasses, pass + 1);
                ++feasibleSetSuccesses;
                return true;
            }
            if (options.trace) {
                double violation = 0;
                for (size_t i = 0; i < n; ++i) {
                    if (x[i] < equations[i].upper) {
                        violation = std::max(violation, -gradient[i]);
                    }
                    if (x[i] > equations[i].lower) {
                        violation = std::max(violation, gradient[i]);
                    }
                }
                std::fprintf(stderr, "feasible pass=%zu violation=%.12g\n", pass, violation);
            }
            std::vector<size_t> ids;
            for (size_t i = 0; i < n; ++i) {
                if (!state[i]) {
                    ids.push_back(i);
                }
            }
            double initialFreeResidual = 0;
            for (const auto i : ids) {
                initialFreeResidual = std::max(initialFreeResidual, std::abs(gradient[i]));
            }
            if (initialFreeResidual <= tolerance) {
                int release = -1;
                double worst = tolerance;
                for (size_t i = 0; i < n; ++i) {
                    if (state[i] && equations[i].lower < equations[i].upper &&
                        state[i] * gradient[i] > worst) {
                        worst = state[i] * gradient[i];
                        release = i;
                    }
                }
                if (release < 0) {
                    return false;
                }
                columnBasis.clear();
                state[release] = 0;
                continue;
            }
            const size_t k = ids.size();
            std::vector<double> direction;
            size_t dependent = n;
            bool cached = false;
            if (!columnBasis.empty()) {
                dependent = columnBasis.direction(ids, gradient, tolerance, direction);
                if (dependent < n) {
                    ++cachedNullDirections;
                    cached = true;
                } else if (columnBasis.solve(gradient, tolerance * .1, direction, rowResidual)) {
                    ++cachedRangeDirections;
                    cached = true;
                }
            }
            if (!cached) {
                columnBasis.clear();
                std::vector<double> scale(k, 1), b(k), localDirection(k), diagonal(k);
                ++activeFactorizations;
                const auto rank = factorActiveResponse(matrix, gradient, ids, scale, b, diagonal);
                size_t null = k;
                for (size_t i = rank; i < k; ++i) {
                    if (std::abs(b[i]) > tolerance && (null == k || std::abs(b[i]) > std::abs(b[null]))) {
                        null = i;
                    }
                }
                if (null < k) {
                    localDirection[null] = b[null] > 0 ? 1 : -1;
                } else {
                    for (size_t i = 0; i < rank; ++i) {
                        localDirection[i] = b[i] / diagonal[i];
                    }
                }
                for (size_t i = rank; i-- > 0;) {
                    const auto* factors = lowerFactors.data() + i * k;
                    for (size_t j = i + 1; j < k; ++j) {
                        localDirection[i] -= factors[j] * localDirection[j];
                    }
                }
                if (reuseBasis && rank > 0 && rank < k) {
                    columnBasis.initialize(ids, scale, lowerFactors, diagonal, rank, n);
                }
                direction.assign(n, 0.0);
                for (size_t i = 0; i < k; ++i) {
                    direction[ids[i]] = localDirection[i] * scale[i];
                }
                dependent = null < k ? ids[null] : n;
            }
            double magnitude = 0, freeResidual = 0;
            for (size_t i = 0; i < k; ++i) {
                magnitude = std::max(magnitude, std::abs(direction[ids[i]]));
                freeResidual = std::max(freeResidual, std::abs(gradient[ids[i]]));
            }
            if (magnitude < 1e-12 || freeResidual <= tolerance) {
                int release = -1;
                double worst = tolerance;
                for (size_t i = 0; i < n; ++i) {
                    if (state[i] && equations[i].lower < equations[i].upper &&
                        state[i] * gradient[i] > worst) {
                        worst = state[i] * gradient[i];
                        release = i;
                    }
                }
                if (release < 0) {
                    return false;
                }
                columnBasis.clear();
                state[release] = 0;
                continue;
            }
            double alpha = dependent < n ? 1e100 : 1;
            size_t bound = n;
            int boundState = 0;
            for (const auto index : ids) {
                const double step = direction[index];
                if (step == 0) {
                    continue;
                }
                const double distance = step > 0 ? (equations[index].upper - x[index]) / step
                                                 : (equations[index].lower - x[index]) / step;
                if (distance < alpha) {
                    alpha = distance;
                    bound = index;
                    boundState = step > 0 ? 1 : -1;
                }
            }
            if (!std::isfinite(alpha) || alpha >= 1e100) {
                return false;
            }
            for (const auto index : ids) {
                x[index] = std::clamp(btScalar(x[index] + alpha * direction[index]), equations[index].lower,
                                      equations[index].upper);
            }
            if (bound < n) {
                state[bound] = boundState;
                x[bound] = boundState > 0 ? equations[bound].upper : equations[bound].lower;
                if (!columnBasis.empty()) {
                    columnBasis.remove(bound, dependent, ids);
                }
            }
        }
        return false;
    }
    // Rank-aware active sets retain every original complementarity equation.
    // Exhaustive enumeration remains only as a <=16-row diagnostic oracle.
    bool basicLcp(const std::vector<btScalar>& matrix, const std::vector<btScalar>& rhs,
                  const std::vector<Equation>& equations, std::vector<btScalar>& x) {
        const size_t n = equations.size();
        std::vector<int> radix(n, 2);
        uint64_t possibilities = 1;
        for (size_t i = 0; i < n; ++i) {
            if (equations[i].upper < 1e8) {
                radix[i] = 3;
            }
            if (n <= 16) {
                possibilities *= radix[i];
            }
        }
        auto solveStates = [&](const std::vector<int>& states, bool validate) {
            std::vector<size_t> ids;
            x.resize(n);
            for (size_t i = 0; i < n; ++i) {
                if (states[i] == 1) {
                    ids.push_back(i);
                    x[i] = 0;
                } else {
                    x[i] = states[i] == 2 ? equations[i].upper : equations[i].lower;
                }
            }
            const size_t k = ids.size();
            std::vector<std::vector<double>> a(k, std::vector<double>(k + 1));
            for (size_t i = 0; i < k; ++i) {
                for (size_t j = 0; j < k; ++j) {
                    a[i][j] = matrix[ids[i] * n + ids[j]];
                }
                a[i][k] = rhs[ids[i]];
                for (size_t j = 0; j < n; ++j) {
                    if (states[j] != 1) {
                        a[i][k] -= matrix[ids[i] * n + j] * x[j];
                    }
                }
            }
            size_t rank = 0;
            std::vector<size_t> columns;
            for (size_t c = 0; c < k && rank < k; ++c) {
                size_t pivot = rank;
                for (size_t i = rank + 1; i < k; ++i) {
                    if (std::abs(a[i][c]) > std::abs(a[pivot][c])) {
                        pivot = i;
                    }
                }
                if (std::abs(a[pivot][c]) < 1e-13) {
                    continue;
                }
                std::swap(a[pivot], a[rank]);
                for (size_t i = rank + 1; i < k; ++i) {
                    const auto f = a[i][c] / a[rank][c];
                    for (size_t j = c; j <= k; ++j) {
                        a[i][j] -= f * a[rank][j];
                    }
                }
                columns.push_back(c);
                ++rank;
            }
            for (size_t i = rank; i < k; ++i) {
                if (std::abs(a[i][k]) > 1e-8) {
                    return false;
                }
            }
            for (size_t i = rank; i-- > 0;) {
                const auto c = columns[i];
                double value = a[i][k];
                for (size_t j = c + 1; j < k; ++j) {
                    value -= a[i][j] * x[ids[j]];
                }
                x[ids[c]] = value / a[i][c];
                if (!std::isfinite(x[ids[c]])) {
                    return false;
                }
                if (validate &&
                    (x[ids[c]] < equations[ids[c]].lower || x[ids[c]] > equations[ids[c]].upper)) {
                    return false;
                }
            }
            if (!validate) {
                return true;
            }
            for (size_t i = 0; i < n; ++i) {
                if (!std::isfinite(x[i]) || x[i] < equations[i].lower || x[i] > equations[i].upper) {
                    return false;
                }
                double error = -rhs[i];
                for (size_t j = 0; j < n; ++j) {
                    error += matrix[i * n + j] * x[j];
                }
                if ((x[i] < equations[i].upper && error < -1e-8) ||
                    (x[i] > equations[i].lower && error > 1e-8)) {
                    return false;
                }
            }
            return true;
        };
        // Pivot one violated bound/complementarity row at a time. Every accepted
        // candidate is checked in the original (unregularized) full equations.
        // Degenerate/cycling candidates retain the small exhaustive oracle.
        std::vector<int> states(n, 0);
        if (cachedStates.size() == n) {
            states = cachedStates;
        } else {
            for (size_t i = 0; i < n; ++i) {
                if (equations[i].old > equations[i].lower && equations[i].old < equations[i].upper) {
                    states[i] = 1;
                }
            }
        }
        std::vector<std::vector<int>> visited;
        for (size_t pass = 0; pass < 4 * n * n + 1; ++pass) {
            if (std::find(visited.begin(), visited.end(), states) != visited.end()) {
                break;
            }
            visited.push_back(states);
            if (!solveStates(states, false)) {
                break;
            }
            int change = -1, newState = 0;
            for (size_t i = 0; i < n; ++i) {
                if (states[i] == 1) {
                    if (x[i] < equations[i].lower) {
                        change = i;
                        newState = 0;
                        break;
                    }
                    if (x[i] > equations[i].upper) {
                        change = i;
                        newState = 2;
                        break;
                    }
                }
            }
            if (change >= 0) {
                states[change] = newState;
                continue;
            }
            for (size_t i = 0; i < n; ++i) {
                double error = -rhs[i];
                for (size_t j = 0; j < n; ++j) {
                    error += matrix[i * n + j] * x[j];
                }
                if ((states[i] == 0 && error < -1e-8) || (states[i] == 2 && error > 1e-8)) {
                    change = i;
                    break;
                }
            }
            if (change >= 0) {
                states[change] = 1;
                continue;
            }
            if (solveStates(states, true)) {
                cachedStates = states;
                ++activeSetSuccesses;
                return true;
            }
            break;
        }
        // Try the saved active set before rebuilding the feasible trial from
        // scratch. The cold trial does a fresh factorization at each change.
        if (feasibleLcp(matrix, rhs, equations, x, false)) {
            return true;
        }
        if (n > 16) {
            return false;
        }
        auto attempt = [&](uint64_t active) {
            const auto code = active;
            std::vector<int> trial(n);
            for (size_t i = 0; i < n; ++i) {
                trial[i] = active % radix[i];
                active /= radix[i];
            }
            if (!solveStates(trial, true)) {
                return false;
            }
            previousActive = code;
            cachedStates = trial;
            ++enumerationSuccesses;
            return true;
        };
        if (previousActive < possibilities && attempt(previousActive)) {
            return true;
        }
        for (uint64_t active = 0; active < possibilities; ++active) {
            if (attempt(active)) {
                return true;
            }
        }
        return false;
    }

private:
    void rebuildResponse(const std::vector<Equation>& rows) {
        struct MultibodyEnd {
            size_t column;
            const btScalar* unitVelocity;
            bool finite;
        };
        struct RigidEnd {
            size_t column;
            const End* end;
        };
        std::unordered_map<const btMultiBody*, std::vector<MultibodyEnd>> multibodyEnds;
        std::unordered_map<int, std::vector<RigidEnd>> rigidEnds;
        const size_t count = rows.size();
        for (size_t column = 0; column < count; ++column) {
            for (const auto& end : rows[column].ends) {
                if (end.tree) {
                    const auto* unitVelocity = &m_data.m_deltaVelocitiesUnitImpulse[end.jac];
                    const int dofs = end.tree->getNumDofs() + 6;
                    const bool finite = std::all_of(unitVelocity, unitVelocity + dofs, [](btScalar component) {
                        return std::isfinite(component);
                    });
                    multibodyEnds[end.tree].push_back({column, unitVelocity, finite});
                } else if (end.body >= 0) {
                    rigidEnds[end.body].push_back({column, &end});
                }
            }
        }

        rawResponseDiagonal.resize(count);
        responseCache.resize(count * count);
        responseColumns.reset(count);
        std::vector<double> responseRow(count);
        std::vector<int> coordinates;
        for (size_t row = 0; row < count; ++row) {
            std::fill(responseRow.begin(), responseRow.end(), 0);
            for (const auto& end : rows[row].ends) {
                if (end.tree) {
                    const auto* jacobian = &m_data.m_jacobians[end.jac];
                    const int dofs = end.tree->getNumDofs() + 6;
                    coordinates.clear();
                    for (int coordinate = 0; coordinate < dofs; ++coordinate) {
                        if (jacobian[coordinate] != 0) {
                            coordinates.push_back(coordinate);
                        }
                    }
                    // Every end on the same tree contributes in its original order.
                    for (const auto& match : multibodyEnds.at(end.tree)) {
                        double& value = responseRow[match.column];
                        if (match.finite) {
                            for (int coordinate : coordinates) {
                                value += double(jacobian[coordinate]) * match.unitVelocity[coordinate];
                            }
                        } else {
                            // Let invalid responses reach the existing residual checks.
                            for (int coordinate = 0; coordinate < dofs; ++coordinate) {
                                value += double(jacobian[coordinate]) * match.unitVelocity[coordinate];
                            }
                        }
                    }
                } else if (end.body >= 0) {
                    const auto& body = m_tmpSolverBodyPool[end.body];
                    for (const auto& match : rigidEnds.at(end.body)) {
                        const auto& other = *match.end;
                        responseRow[match.column] += end.linear.dot(other.linear * body.internalGetInvMass()) +
                                                     end.angular.dot(other.spin);
                    }
                }
            }
            auto* destination = responseCache.data() + row * count;
            std::copy(responseRow.begin(), responseRow.end(), destination);
            rawResponseDiagonal[row] = destination[row];
            responseColumns.appendRow(destination, row, count);
        }
    }
    double deltaSpeed(const Equation& row) {
        double value = 0;
        for (const auto& end : row.ends) {
            if (end.tree) {
                for (int i = 0; i < end.tree->getNumDofs() + 6; ++i) {
                    value +=
                        double(m_data.m_jacobians[end.jac + i]) * m_data.m_deltaVelocities[end.delta + i];
                }
            } else if (end.body >= 0) {
                auto& body = m_tmpSolverBodyPool[end.body];
                value += end.linear.dot(body.internalGetDeltaLinearVelocity()) +
                         end.angular.dot(body.internalGetDeltaAngularVelocity());
            }
        }
        return value;
    }
    double baseSpeed(const Equation& row) const {
        double value = 0;
        for (const auto& end : row.ends) {
            if (end.tree) {
                for (int i = 0; i < end.tree->getNumDofs() + 6; ++i) {
                    value += double(m_data.m_jacobians[end.jac + i]) * end.tree->getVelocityVector()[i];
                }
            } else if (end.body >= 0) {
                const auto& body = m_tmpSolverBodyPool[end.body];
                value += end.linear.dot(body.m_linearVelocity + body.m_externalForceImpulse) +
                         end.angular.dot(body.m_angularVelocity + body.m_externalTorqueImpulse);
            }
        }
        return value;
    }
    bool commonNormals(bool hasContactPrediction) {
        std::vector<Equation> rows;
        std::size_t rowCapacity = std::size_t(m_tmpSolverContactConstraintPool.size()) +
                                  m_tmpSolverNonContactConstraintPool.size() +
                                  m_multiBodyNonContactConstraints.size() +
                                  m_multiBodyNormalContactConstraints.size();
        if (stickingFriction) {
            rowCapacity += std::size_t(m_tmpSolverContactFrictionConstraintPool.size()) +
                           m_multiBodyFrictionContactConstraints.size();
        }
        rows.reserve(rowCapacity);
        // Map each Bullet pool slot to its accepted equation. Filtered
        // rows retain a slot so the original pairing checks still apply.
        constexpr size_t missingRow = std::numeric_limits<size_t>::max();
        std::vector<size_t> rigidNormalRows(stickingFriction ? m_tmpSolverContactConstraintPool.size() : 0,
                                            missingRow);
        std::vector<size_t> multiNormalRows(stickingFriction ? m_multiBodyNormalContactConstraints.size() : 0,
                                            missingRow);
        std::vector<size_t> rigidTangentRows(stickingFriction ? m_tmpSolverContactFrictionConstraintPool.size() : 0,
                                             missingRow);
        std::vector<size_t> multiTangentRows(stickingFriction ? m_multiBodyFrictionContactConstraints.size() : 0,
                                             missingRow);
        const auto appendRigidRow = [&](btSolverConstraint& row) {
            if (row.m_jacDiagABInv <= 0) {
                return false;
            }
            Equation q;
            q.rigid = &row;
            q.old = row.m_appliedImpulse;
            q.rhs = row.m_rhs / row.m_jacDiagABInv;
            q.cfm = row.m_cfm / row.m_jacDiagABInv;
            q.lower = row.m_lowerLimit;
            q.upper = row.m_upperLimit;
            q.ends = {
                End{nullptr, row.m_solverBodyIdA, 0, 0,
                    row.m_contactNormal1, row.m_relpos1CrossNormal, row.m_angularComponentA},
                End{nullptr, row.m_solverBodyIdB, 0, 0,
                    row.m_contactNormal2, row.m_relpos2CrossNormal, row.m_angularComponentB},
            };
            rows.push_back(q);
            return true;
        };
        for (int i = 0; i < m_tmpSolverContactConstraintPool.size(); ++i) {
            if (appendRigidRow(m_tmpSolverContactConstraintPool[i]) && stickingFriction) {
                rigidNormalRows[i] = rows.size() - 1;
            }
        }
        const size_t rigidContactCount = rows.size();
        for (int i = 0; i < m_tmpSolverNonContactConstraintPool.size(); ++i) {
            appendRigidRow(m_tmpSolverNonContactConstraintPool[i]);
        }
        for (auto* pool : {&m_multiBodyNonContactConstraints, &m_multiBodyNormalContactConstraints}) {
            for (int i = 0; i < pool->size(); ++i) {
                auto& row = (*pool)[i];
                if (row.m_jacDiagABInv <= 0) {
                    continue;
                }
                Equation q;
                q.multi = &row;
                q.old = row.m_appliedImpulse;
                q.rhs = row.m_rhs / row.m_jacDiagABInv;
                q.cfm = row.m_cfm / row.m_jacDiagABInv;
                q.lower = row.m_lowerLimit;
                q.upper = row.m_upperLimit;
                q.ends = {
                    End{row.m_multiBodyA, row.m_solverBodyIdA, row.m_jacAindex, row.m_deltaVelAindex,
                        row.m_contactNormal1, row.m_relpos1CrossNormal, row.m_angularComponentA},
                    End{row.m_multiBodyB, row.m_solverBodyIdB, row.m_jacBindex, row.m_deltaVelBindex,
                        row.m_contactNormal2, row.m_relpos2CrossNormal, row.m_angularComponentB},
                };
                if (stickingFriction && pool == &m_multiBodyNormalContactConstraints) {
                    multiNormalRows[i] = rows.size();
                }
                rows.push_back(q);
            }
        }
        const size_t normalCount = rows.size();
        if (stickingFriction) {
            for (int i = 0; i < m_tmpSolverContactFrictionConstraintPool.size(); ++i) {
                auto& row = m_tmpSolverContactFrictionConstraintPool[i];
                if (row.m_jacDiagABInv <= 0 || row.m_friction <= 0) {
                    continue;
                }
                Equation q;
                q.rigid = &row;
                q.old = row.m_appliedImpulse;
                q.rhs = row.m_rhs / row.m_jacDiagABInv;
                q.cfm = row.m_cfm / row.m_jacDiagABInv;
                q.lower = -SIMD_INFINITY;
                q.upper = SIMD_INFINITY;
                q.ends = {
                    End{nullptr, row.m_solverBodyIdA, 0, 0,
                        row.m_contactNormal1, row.m_relpos1CrossNormal, row.m_angularComponentA},
                    End{nullptr, row.m_solverBodyIdB, 0, 0,
                        row.m_contactNormal2, row.m_relpos2CrossNormal, row.m_angularComponentB},
                };
                rigidTangentRows[i] = rows.size();
                rows.push_back(q);
            }
            for (int i = 0; i < m_multiBodyFrictionContactConstraints.size(); ++i) {
                auto& row = m_multiBodyFrictionContactConstraints[i];
                if (usesBoundedSolve() && options.trace) {
                    std::fprintf(stderr,
                                 "material_tangent row=%d normal=%d inverseDiagonal=%.12g friction=%.12g\n",
                                 i, row.m_frictionIndex, double(row.m_jacDiagABInv), double(row.m_friction));
                }
                if (row.m_friction <= 0 || (row.m_jacDiagABInv <= 0 && !usesBoundedSolve())) {
                    continue;
                }
                Equation q;
                q.multi = &row;
                q.old = row.m_appliedImpulse;
                q.lower = -SIMD_INFINITY;
                q.upper = SIMD_INFINITY;
                q.ends = {
                    End{row.m_multiBodyA, row.m_solverBodyIdA, row.m_jacAindex, row.m_deltaVelAindex,
                        row.m_contactNormal1, row.m_relpos1CrossNormal, row.m_angularComponentA},
                    End{row.m_multiBodyB, row.m_solverBodyIdB, row.m_jacBindex, row.m_deltaVelBindex,
                        row.m_contactNormal2, row.m_relpos2CrossNormal, row.m_angularComponentB},
                };
                if (row.m_jacDiagABInv > 0) {
                    q.rhs = row.m_rhs / row.m_jacDiagABInv;
                    q.cfm = row.m_cfm / row.m_jacDiagABInv;
                } else {
                    // A locked tangent has zero mobility. Its prescribed speed
                    // still contributes to slip and to the joint friction disk.
                    const auto* point = static_cast<const btManifoldPoint*>(row.m_originalContactPoint);
                    if (!point || (point->m_contactPointFlags & BT_CONTACT_FLAG_FRICTION_ANCHOR)) {
                        return false;
                    }
                    double targetSpeed = 0;
                    const auto motion = material_surface::relativeContactMotion(
                        *point, row.m_multiBodyA, row.m_linkA, row.m_multiBodyB, row.m_linkB);
                    if (motion) {
                        const int first = m_multiBodyNormalContactConstraints[row.m_frictionIndex].m_frictionIndex;
                        const auto& direction = i == first ? point->m_lateralFrictionDir1 : point->m_lateralFrictionDir2;
                        targetSpeed = motion->velocity.dot(direction);
                    } else if (point->m_contactMotion1 != 0 || point->m_contactMotion2 != 0) {
                        if (!material_surface::materialContact(row) ||
                            !(point->m_contactPointFlags & BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED)) {
                            return false;
                        }
                        const int first = m_multiBodyNormalContactConstraints[row.m_frictionIndex].m_frictionIndex;
                        targetSpeed = i == first ? point->m_contactMotion1 : point->m_contactMotion2;
                    }
                    q.rhs = targetSpeed == 0 ? -baseSpeed(q) : targetSpeed - baseSpeed(q);
                    q.cfm = 0;
                }
                multiTangentRows[i] = rows.size();
                rows.push_back(q);
            }
        }
        const int n = rows.size();
        if (!n) {
            return true;
        }
        std::vector<Disk> disks;
        if (stickingFriction) {
            for (int i = 0; i < m_tmpSolverContactConstraintPool.size(); ++i) {
                const auto& normal = m_tmpSolverContactConstraintPool[i];
                const int first = normal.m_frictionIndex;
                if (normal.m_friction <= 0) {
                    continue;
                }
                if (first < 0 || first + 1 >= m_tmpSolverContactFrictionConstraintPool.size() ||
                    m_tmpSolverContactFrictionConstraintPool[first].m_frictionIndex != i ||
                    m_tmpSolverContactFrictionConstraintPool[first + 1].m_frictionIndex != i) {
                    ++invalidDiskPairs;
                    return false;
                }
                const auto ni = rigidNormalRows[i];
                const auto ai = rigidTangentRows[first];
                const auto bi = rigidTangentRows[first + 1];
                if (ni < rows.size() && ai < rows.size() && bi < rows.size()) {
                    disks.push_back(
                        {ni, ai, bi, double(m_tmpSolverContactFrictionConstraintPool[first].m_friction)});
                    if (hasContactPrediction) {
                        disks.back().beforeSweep = {rigidPrediction.normal[i], rigidPrediction.tangent[first],
                                                   rigidPrediction.tangent[first + 1]};
                    }
                } else {
                    ++invalidDiskPairs;
                    return false;
                }
            }
        }
        if (stickingFriction) {
            for (int i = 0; i < m_multiBodyNormalContactConstraints.size(); ++i) {
                const auto& normal = m_multiBodyNormalContactConstraints[i];
                const int first = normal.m_frictionIndex;
                if (normal.m_friction <= 0) {
                    continue;
                }
                if (first < 0 || first + 1 >= m_multiBodyFrictionContactConstraints.size()) {
                    ++invalidDiskPairs;
                    return false;
                }
                const auto& a = m_multiBodyFrictionContactConstraints[first];
                const auto& b = m_multiBodyFrictionContactConstraints[first + 1];
                if (a.m_frictionIndex != i || b.m_frictionIndex != i) {
                    ++invalidDiskPairs;
                    return false;
                }
                const auto ni = multiNormalRows[i];
                const auto ai = multiTangentRows[first];
                const auto bi = multiTangentRows[first + 1];
                if (ni < rows.size() && ai < rows.size() && bi < rows.size()) {
                    disks.push_back({ni, ai, bi, double(a.m_friction)});
                    if (hasContactPrediction) {
                        disks.back().beforeSweep = {multiPrediction.normal[i], multiPrediction.tangent[first],
                                                   multiPrediction.tangent[first + 1]};
                    }
                } else {
                    ++invalidDiskPairs;
                    return false;
                }
            }
        }
        if (stickingFriction && disks.size() * 2 != rows.size() - normalCount) {
            ++invalidDiskPairs;
            return false;
        }
        checkedDisks += disks.size();
        if (options.diagnostics && stickingFriction && attempts == 0) {
            std::fprintf(stderr, "sticking_equations rows=%d normals=%zu\n", n, normalCount);
        }
        ++attempts;
        std::vector<btScalar> originalRhs(n), lo(n), hi(n), x(n);
        std::vector<btScalar> oldImpulses(n);
        for (int i = 0; i < n; ++i) {
            oldImpulses[i] = rows[i].old;
            if (!std::isfinite(oldImpulses[i])) {
                return false;
            }
        }
        if (refreshResponses || responseCache.size() != size_t(n * n)) {
            rebuildResponse(rows);
            refreshResponses = false;
        }
        // Compliance modifies only the diagonal. Restore the raw response
        // on every exit so subsequent iterations and diagnostics see J M^-1 J^T.
        struct RestoreDiagonal {
            std::vector<btScalar>& matrix;
            const std::vector<btScalar>& rawDiagonal;

            ~RestoreDiagonal() {
                const size_t stride = rawDiagonal.size() + 1;
                for (size_t row = 0; row < rawDiagonal.size(); ++row) {
                    matrix[row * stride] = rawDiagonal[row];
                }
            }
        } restoreDiagonal{responseCache, rawResponseDiagonal};
        const auto& original = responseCache;
        for (int i = 0; i < n; ++i) {
            const double freeSpeed = rows[i].rhs - deltaSpeed(rows[i]);
            auto* responseRow = responseCache.data() + i * n;
            originalRhs[i] = responseColumns.sum(responseRow, i, oldImpulses, freeSpeed);
            responseRow[i] += rows[i].cfm;
            lo[i] = rows[i].lower;
            hi[i] = rows[i].upper;
        }
        auto dumpFinalFailure = [&]() {
            if (dumpedFinalFailure) {
                return;
            }
            const auto* path = options.finalMatrixPath;
            if (!path) {
                return;
            }
            if (auto* file = std::fopen(path, "wx")) {
                std::fprintf(file, "%d %zu\n", n, disks.size());
                for (int i = 0; i < n; ++i) {
                    std::fprintf(file, "%.17g %.17g %.17g %.17g", double(originalRhs[i]), double(lo[i]),
                                 double(hi[i]), double(rows[i].old));
                    for (int j = 0; j < n; ++j) {
                        std::fprintf(file, " %.17g", double(original[i * n + j]));
                    }
                    std::fprintf(file, "\n");
                }
                for (const auto& disk : disks) {
                    std::fprintf(file, "%zu %zu %zu %.17g\n", disk.normal, disk.first, disk.second,
                                 disk.friction);
                }
                std::fclose(file);
                dumpedFinalFailure = true;
            }
        };
        const auto tryDantzig = [&]() {
            auto matrix = original;
            auto rhs = originalRhs;
            std::vector<btScalar> w(n);
            std::vector<int> dependencies(n, -1);
            btDantzigScratchMemory scratch;
            return btSolveDantzigLCP(n, matrix.data(), x.data(), rhs.data(), w.data(), 0, lo.data(),
                                     hi.data(), dependencies.data(), scratch);
        };
        // The response matrix and free velocities are fixed during this
        // iteration. Bounds and disk checks can reuse A*x-b for identical
        // impulses. A changed candidate is evaluated against every row again.
        std::vector<btScalar> evaluatedImpulses;
        std::vector<double> velocityErrors;
        const auto residualsFor = [&](const std::vector<btScalar>& impulses) -> const std::vector<double>& {
            if (evaluatedImpulses != impulses) {
                evaluatedImpulses = impulses;
                velocityErrors.resize(n);
                // With an invalid impulse preserve the full product so
                // zero coefficients cannot hide a non-finite residual.
                const bool finite = std::all_of(impulses.begin(), impulses.end(), [](btScalar impulse) {
                    return std::isfinite(impulse);
                });
                for (int i = 0; i < n; ++i) {
                    const auto* responseRow = original.data() + i * n;
                    velocityErrors[i] = responseColumns.sum(responseRow, i, impulses, -originalRhs[i], finite);
                }
            }
            return velocityErrors;
        };
        bool coneSolved = false;
        const bool algebraAccepted = [&]() {
            if (usesBoundedSolve()) {
                std::vector<articulation_cone::Disk> cones;
                for (const auto& disk : disks) {
                    cones.push_back({disk.normal, disk.first, disk.second, disk.friction});
                }
                std::vector<double> candidate;
                for (const auto& row : rows) {
                    candidate.push_back(row.old);
                }
                const std::vector<double> lower(lo.begin(), lo.end());
                const std::vector<double> upper(hi.begin(), hi.end());
                if (boundedRows == BoundedRows::MixedMaterialContact && interiorContact) {
                    // A first-sweep prediction can stall before it moves the
                    // friction disks. Keep the earlier disk impulses available
                    // as a numerical restart. The installed impulses still
                    // come from Equation::old for RHS and writeback.
                    std::vector<double> beforeSweep;
                    if (hasContactPrediction && std::any_of(disks.begin(), disks.end(), [](const Disk& disk) {
                            return disk.beforeSweep[0] > 0;
                        })) {
                        beforeSweep = candidate;
                        for (const auto& disk : disks) {
                            beforeSweep[disk.normal] = disk.beforeSweep[0];
                            beforeSweep[disk.first] = disk.beforeSweep[1];
                            beforeSweep[disk.second] = disk.beforeSweep[2];
                        }
                    }
                    coneSolved = articulation_cone::interiorProjectedContact(
                        doubleValues(original), doubleValues(originalRhs), lower, upper, cones, candidate,
                        remainingSweeps, lastSweeps, beforeSweep);
                    if (!coneSolved && lastSweeps == 0) {
                        // No interior start (no predicted normal load): nothing of the budget is
                        // spent, so the original projected Newton solve takes it from the same start.
                        candidate.clear();
                        for (const auto& row : rows) {
                            candidate.push_back(row.old);
                        }
                        coneSolved = articulation_cone::boundedProjectedContact(
                            doubleValues(original), doubleValues(originalRhs), lower, upper, cones, candidate,
                            remainingSweeps, lastSweeps, true);
                    }
                } else if (boundedRows == BoundedRows::MixedMaterialContact) {
                    coneSolved = articulation_cone::boundedProjectedContact(
                        doubleValues(original), doubleValues(originalRhs), lower, upper, cones, candidate,
                        remainingSweeps, lastSweeps, true);
                } else if (boundedRows == BoundedRows::SuspensionContact) {
                    coneSolved = articulation_cone::boundedSuspensionSweeps(
                        doubleValues(original), doubleValues(originalRhs), lower, upper, std::move(cones),
                        candidate, remainingSweeps, lastSweeps);
                } else {
                    coneSolved = articulation_cone::boundedSweeps(
                        doubleValues(original), doubleValues(originalRhs), lower, upper, cones, candidate,
                        remainingSweeps, lastSweeps);
                }
                x.assign(candidate.begin(), candidate.end());
                return coneSolved;
            }
            bool reuse = acceptedCandidate.size() == size_t(n);
            if (reuse && acceptedCone) {
                std::vector<double> lower(lo.begin(), lo.end()), upper(hi.begin(), hi.end()),
                    candidate(acceptedCandidate.begin(), acceptedCandidate.end());
                std::vector<articulation_cone::Disk> cones;
                for (const auto& disk : disks) {
                    cones.push_back({disk.normal, disk.first, disk.second, disk.friction});
                }
                reuse = articulation_cone::validate(doubleValues(original), doubleValues(originalRhs), lower,
                                                    upper, cones, candidate);
                if (reuse) {
                    acceptedCandidate.assign(candidate.begin(), candidate.end());
                    coneSolved = true;
                }
            } else if (reuse) {
                const auto& errors = residualsFor(acceptedCandidate);
                for (int i = 0; i < n; ++i) {
                    const double value = acceptedCandidate[i];
                    const double residual = errors[i];
                    if (!std::isfinite(value) || value < rows[i].lower || value > rows[i].upper ||
                        (value > rows[i].lower && residual > 1e-8) ||
                        (value < rows[i].upper && residual < -1e-8)) {
                        reuse = false;
                        break;
                    }
                }
            }
            if (reuse) {
                x = acceptedCandidate;
                ++candidateReuses;
            }
            std::vector<size_t> pivots;
            const auto candidateStart = std::chrono::steady_clock::now();
            bool dantzig = false;
            if (!reuse && stickingFriction && options.dantzig) {
                ++dantzigAttempts;
                dantzig = tryDantzig();
                if (dantzig) {
                    ++dantzigCandidates;
                }
            }
            const bool candidate =
                reuse || (stickingFriction ? (dantzig || feasibleLcp(original, originalRhs, rows, x, true, &pivots, &responseColumns) ||
                                              basicLcp(original, originalRhs, rows, x))
                                           : tryDantzig() || basicLcp(original, originalRhs, rows, x));
            candidateSeconds +=
                std::chrono::duration<double>(std::chrono::steady_clock::now() - candidateStart).count();
            if (!candidate) {
                if (!dumpedFailure) {
                    if (const auto* path = options.failurePath) {
                        if (auto* file = std::fopen(path, "w")) {
                            std::fprintf(file, "%d\n", n);
                            for (int i = 0; i < n; ++i) {
                                std::fprintf(file, "%.17g %.17g %.17g %.17g", double(originalRhs[i]),
                                             double(rows[i].lower), double(rows[i].upper),
                                             double(rows[i].old));
                                for (int j = 0; j < n; ++j) {
                                    std::fprintf(file, " %.17g", double(original[i * n + j]));
                                }
                                std::fprintf(file, "\n");
                            }
                            std::fclose(file);
                            dumpedFailure = true;
                        }
                    }
                }
                return false;
            }
            if (stickingFriction && !coneSolved) {
                // A separating normal has zero physical friction, not a tangential
                // sticking equation. Select from the candidate complementarity
                // state rather than yesterday's load or a scalar warm start.
                for (int pass = 0; pass < n; ++pass) {
                    const auto& errors = residualsFor(x);
                    bool changed = false;
                    if (!options.reactivate) {
                        for (int c = 0; c < m_tmpSolverContactConstraintPool.size(); ++c) {
                            const auto ni = rigidNormalRows[c];
                            if (ni == missingRow || x[ni] != rows[ni].lower) {
                                continue;
                            }
                            if (errors[ni] <= 1e-8) {
                                continue;
                            }
                            for (size_t i = normalCount; i < rows.size(); ++i) {
                                if (rows[i].rigid && rows[i].rigid->m_frictionIndex == c &&
                                    rows[i].lower != rows[i].upper) {
                                    rows[i].lower = rows[i].upper = 0;
                                    changed = true;
                                }
                            }
                        }
                        for (const auto& disk : disks) {
                            if (rows[disk.normal].multi && x[disk.normal] == rows[disk.normal].lower) {
                                if (errors[disk.normal] <= 1e-8) {
                                    continue;
                                }
                                for (const auto i : {disk.first, disk.second}) {
                                    if (rows[i].lower != rows[i].upper) {
                                        rows[i].lower = rows[i].upper = 0;
                                        changed = true;
                                    }
                                }
                            }
                        }
                    } else {
                        for (const auto& disk : disks) {
                            const bool separating =
                                x[disk.normal] == rows[disk.normal].lower && errors[disk.normal] > 1e-8;
                            for (const auto i : {disk.first, disk.second}) {
                                const auto lower = separating ? btScalar(0) : -SIMD_INFINITY;
                                const auto upper = separating ? btScalar(0) : SIMD_INFINITY;
                                if (rows[i].lower != lower || rows[i].upper != upper) {
                                    rows[i].lower = lower;
                                    rows[i].upper = upper;
                                    changed = true;
                                }
                            }
                        }
                    }
                    if (!changed) {
                        break;
                    }
                    // An unchanged impulse can already satisfy the new bounds.
                    // Recheck its original rows after adjusting the tangents.
                    // Any released bound also gets its new residual sign test.
                    bool satisfiesNewBounds = true;
                    for (size_t i = 0; i < rows.size(); ++i) {
                        const auto impulse = x[i];
                        const auto error = errors[i];
                        if (!std::isfinite(impulse) || !std::isfinite(error) ||
                            impulse < rows[i].lower || impulse > rows[i].upper ||
                            (impulse > rows[i].lower && error > 1e-8) ||
                            (impulse < rows[i].upper && error < -1e-8)) {
                            satisfiesNewBounds = false;
                            break;
                        }
                    }
                    if (satisfiesNewBounds) {
                        break;
                    }
                    if (!feasibleLcp(original, originalRhs, rows, x, true, &pivots, &responseColumns) &&
                        !basicLcp(original, originalRhs, rows, x)) {
                        return false;
                    }
                    ++separatingResolves;
                    if (pass == n - 1) {
                        return false;
                    }
                }
            }
            bool valid = true;
            const auto& boundErrors = residualsFor(x);
            for (int i = 0; i < n; ++i) {
                if (coneSolved && size_t(i) >= normalCount) {
                    continue;
                }
                if (!std::isfinite(x[i]) || x[i] < rows[i].lower || x[i] > rows[i].upper) {
                    valid = false;
                    break;
                }
                const double error = boundErrors[i];
                if ((x[i] > rows[i].lower && error > 1e-8) || (x[i] < rows[i].upper && error < -1e-8)) {
                    valid = false;
                    break;
                }
            }
            if (!valid) {
                pivots.clear();
                if (!basicLcp(original, originalRhs, rows, x)) {
                    return false;
                }
            }
            if (stickingFriction) {
                const bool forceCone = !coneSolved && !disks.empty() && options.forceCone;
                bool outside = forceCone;
                for (const auto& disk : disks) {
                    if (std::hypot(x[disk.first], x[disk.second]) > disk.friction * x[disk.normal]) {
                        outside = true;
                    }
                }
                if (outside) {
                    const auto started = std::chrono::steady_clock::now();
                    const bool distributed =
                        !forceCone &&
                        distributeSticking(original, originalRhs, rows, disks, x, pivots, &responseColumns);
                    distributionSeconds +=
                        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
                    if (!distributed && options.coneFallback) {
                        ++coneAttempts;
                        std::vector<double> lower(n), upper(n), candidate(x.begin(), x.end());
                        std::vector<articulation_cone::Disk> cones;
                        for (int i = 0; i < n; ++i) {
                            lower[i] = rows[i].lower;
                            upper[i] = rows[i].upper;
                        }
                        for (const auto& disk : disks) {
                            cones.push_back({disk.normal, disk.first, disk.second, disk.friction});
                        }
                        coneSolved =
                            articulation_cone::solve(doubleValues(original), doubleValues(originalRhs), lower,
                                                     upper, cones, candidate, options.cone);
                        if (coneSolved) {
                            x.assign(candidate.begin(), candidate.end());
                            ++coneSuccesses;
                            for (const auto& disk : disks) {
                                for (const auto i : {disk.first, disk.second}) {
                                    rows[i].lower = -SIMD_INFINITY;
                                    rows[i].upper = SIMD_INFINITY;
                                }
                            }
                        }
                    }
                    if (!distributed && !coneSolved) {
                        ++diskFailures;
                        return false;
                    }
                }
                const auto impulse = [&](size_t index, const btSolverConstraint& row) {
                    return index == missingRow ? double(row.m_appliedImpulse) : double(x[index]);
                };
                for (int i = 0; i < m_tmpSolverContactConstraintPool.size(); ++i) {
                    const auto& normal = m_tmpSolverContactConstraintPool[i];
                    const int first = normal.m_frictionIndex;
                    if (first < 0 || first + 1 >= m_tmpSolverContactFrictionConstraintPool.size()) {
                        continue;
                    }
                    const auto& a = m_tmpSolverContactFrictionConstraintPool[first];
                    const auto& b = m_tmpSolverContactFrictionConstraintPool[first + 1];
                    const auto ai = rigidTangentRows[first];
                    const auto bi = rigidTangentRows[first + 1];
                    const auto normalImpulse = impulse(rigidNormalRows[i], normal);
                    const auto radius = double(a.m_friction) * normalImpulse;
                    const auto norm = std::hypot(impulse(ai, a), impulse(bi, b));
                    if (norm > radius && ai < rows.size() && bi < rows.size()) {
                        // Project candidate impulses, then recheck every original
                        // velocity equation. This never projects body state and
                        // does not relax either the disk or residual acceptance.
                        for (int projection = 0; projection < 4 && std::hypot(x[ai], x[bi]) > radius;
                             ++projection) {
                            const auto scale =
                                radius > 0 ? std::nextafter(radius / std::hypot(x[ai], x[bi]), 0.0) : 0;
                            x[ai] *= scale;
                            x[bi] *= scale;
                        }
                    }
                    if (std::hypot(impulse(ai, a), impulse(bi, b)) > radius) {
                        if (options.diagnostics && diskFailures < 2) {
                            std::fprintf(
                                stderr,
                                "sticking_disk_rejected normal=%d load=%.12g x=%.12g y=%.12g radius=%.12g\n",
                                i, normalImpulse, impulse(ai, a), impulse(bi, b), radius);
                        }
                        ++diskFailures;
                        return false;
                    }
                }
                // A sliding tangent obeys the Coulomb disk fixed point rather than
                // the sticking-only zero-speed equality. The cone candidate has
                // already passed that original friction law on the full matrix;
                // normals retain the same complementarity check below.
                const auto& diskErrors = residualsFor(x);
                for (int i = 0; i < n; ++i) {
                    if (coneSolved && size_t(i) >= normalCount) {
                        continue;
                    }
                    const double error = diskErrors[i];
                    if ((x[i] > rows[i].lower && error > 1e-8) || (x[i] < rows[i].upper && error < -1e-8)) {
                        if (options.diagnostics && diskFailures < 2) {
                            std::fprintf(stderr,
                                         "sticking_disk_residual row=%d residual=%.12g impulse=%.12g\n", i,
                                         error, double(x[i]));
                        }
                        ++diskFailures;
                        return false;
                    }
                }
                for (const auto& disk : disks) {
                    if (!std::isfinite(x[disk.first]) || !std::isfinite(x[disk.second]) ||
                        std::hypot(x[disk.first], x[disk.second]) > disk.friction * x[disk.normal]) {
                        ++diskFailures;
                        return false;
                    }
                }
            }
            return true;
        }();
        if (!algebraAccepted) {
            ++algebraRejections;
            if (usesBoundedSolve()) {
                dumpFinalFailure();
                return false;
            }
            if (!stickingFriction || disks.empty() || !options.coneFallback) {
                dumpFinalFailure();
                return false;
            }
            ++coneAttempts;
            std::vector<double> lower(lo.begin(), lo.end()), upper(hi.begin(), hi.end()), candidate(n);
            std::vector<articulation_cone::Disk> cones;
            for (int i = 0; i < n; ++i) {
                candidate[i] = rows[i].old;
            }
            for (const auto& disk : disks) {
                cones.push_back({disk.normal, disk.first, disk.second, disk.friction});
            }
            if (!articulation_cone::solve(doubleValues(original), doubleValues(originalRhs), lower, upper,
                                          cones, candidate, options.cone)) {
                dumpFinalFailure();
                return false;
            }
            ++coneSuccesses;
            ++algebraRecoveries;
            coneSolved = true;
            x.assign(candidate.begin(), candidate.end());
            for (const auto& disk : disks) {
                for (const auto i : {disk.first, disk.second}) {
                    rows[i].lower = -SIMD_INFINITY;
                    rows[i].upper = SIMD_INFINITY;
                }
            }
        }
        // Locked tangents are an active-set trial, not the physical friction
        // law: a normal may reload during the coupled re-solve. Verify every
        // final disk using the final normal impulse, even on a sticking answer.
        if (stickingFriction && !disks.empty()) {
            std::vector<double> lower(n), upper(n), candidate(x.begin(), x.end());
            std::vector<articulation_cone::Disk> cones;
            for (int i = 0; i < n; ++i) {
                lower[i] = rows[i].lower;
                upper[i] = rows[i].upper;
            }
            for (const auto& disk : disks) {
                cones.push_back({disk.normal, disk.first, disk.second, disk.friction});
                lower[disk.first] = lower[disk.second] = -SIMD_INFINITY;
                upper[disk.first] = upper[disk.second] = SIMD_INFINITY;
            }
            const auto& response = doubleValues(original);
            const auto& target = doubleValues(originalRhs);
            const auto frictionResidual = [&]() {
                if constexpr (std::is_same_v<btScalar, double>) {
                    const auto& errors = residualsFor(x);
                    return articulation_cone::projectedResidual(response, lower, upper, cones, candidate,
                        [&](size_t row) { return errors[row]; });
                } else {
                    return articulation_cone::residual(response, target, lower, upper, cones, candidate);
                }
            };
            double error = frictionResidual();
            if (error > 1e-8 || !std::isfinite(error)) {
                ++frictionLawRejections;
                if (!options.coneFallback) {
                    dumpFinalFailure();
                    return false;
                }
                ++coneAttempts;
                if (!articulation_cone::solve(response, target, lower, upper, cones, candidate,
                                              options.cone)) {
                    dumpFinalFailure();
                    return false;
                }
                ++coneSuccesses;
                coneSolved = true;
                x.assign(candidate.begin(), candidate.end());
                error = frictionResidual();
            }
            if (error > 1e-8 || !std::isfinite(error)) {
                dumpFinalFailure();
                return false;
            }
            maxFrictionLawResidual = std::max(maxFrictionLawResidual, error);
        }
        acceptedCandidate = x;
        acceptedCone = coneSolved;
        if (coneSolved) {
            for (const auto impulse : x) {
                maxConeImpulse = std::max(maxConeImpulse, std::abs(double(impulse)));
            }
        }
        for (int i = 0; i < n; ++i) {
            const auto impulse = x[i] - rows[i].old;
            for (const auto& end : rows[i].ends) {
                if (end.tree) {
                    auto* velocity = &m_data.m_deltaVelocitiesUnitImpulse[end.jac];
                    applyDeltaVee(velocity, impulse, end.delta, end.tree->getNumDofs() + 6);
                    end.tree->applyDeltaVeeMultiDof2(velocity, impulse);
                } else if (end.body >= 0) {
                    auto& body = m_tmpSolverBodyPool[end.body];
                    body.internalApplyImpulse(end.linear * body.internalGetInvMass(), end.spin, impulse);
                }
            }
            if (rows[i].rigid) {
                rows[i].rigid->m_appliedImpulse = x[i];
            } else {
                rows[i].multi->m_appliedImpulse = x[i];
            }
        }
        lastContactEndWork = lastOtherEndWork = lastContactTargetWork = 0;
        double installedResidual = 0;
        for (int i = 0; i < n; ++i) {
            const double speed = baseSpeed(rows[i]) + deltaSpeed(rows[i]);
            const double residual = speed - baseSpeed(rows[i]) - rows[i].rhs + rows[i].cfm * x[i];
            if (!coneSolved || size_t(i) < normalCount) {
                if (x[i] > rows[i].lower) {
                    installedResidual = std::max(installedResidual, residual);
                }
                if (x[i] < rows[i].upper) {
                    installedResidual = std::max(installedResidual, -residual);
                }
            }
            const bool contact = i < normalCount &&
                (rows[i].rigid ? i < rigidContactCount : !rows[i].multi->m_orgConstraint);
            if (contact) {
                lastContactEndWork += x[i] * speed;
                lastContactTargetWork += x[i] * (baseSpeed(rows[i]) + rows[i].rhs);
            } else if (i < normalCount) {
                lastOtherEndWork += x[i] * speed;
            }
        }
        if (stickingFriction) {
            for (const auto& disk : disks) {
                const auto a = disk.first, b = disk.second;
                const double u = deltaSpeed(rows[a]) - rows[a].rhs + rows[a].cfm * x[a];
                const double v = deltaSpeed(rows[b]) - rows[b].rhs + rows[b].cfm * x[b];
                const double step = 1 / (original[a * n + a] + original[b * n + b]);
                const double px = x[a] - step * u, py = x[b] - step * v;
                const double length = std::hypot(px, py), radius = disk.friction * x[disk.normal];
                const double factor = length > radius ? radius / length : 1;
                installedResidual = std::max({installedResidual, std::abs(x[a] - factor * px) / step,
                                              std::abs(x[b] - factor * py) / step});
            }
        }
        maxInstalledResidual = std::max(maxInstalledResidual, installedResidual);
        lastFrictionEndWork = 0;
        for (int i = 0; i < m_tmpSolverContactFrictionConstraintPool.size(); ++i) {
            const auto& row = m_tmpSolverContactFrictionConstraintPool[i];
            Equation q;
            q.ends = {
                End{nullptr, row.m_solverBodyIdA, 0, 0,
                    row.m_contactNormal1, row.m_relpos1CrossNormal, row.m_angularComponentA},
                End{nullptr, row.m_solverBodyIdB, 0, 0,
                    row.m_contactNormal2, row.m_relpos2CrossNormal, row.m_angularComponentB},
            };
            lastFrictionEndWork += double(row.m_appliedImpulse) * (baseSpeed(q) + deltaSpeed(q));
        }
        for (int i = 0; i < m_multiBodyFrictionContactConstraints.size(); ++i) {
            const auto& row = m_multiBodyFrictionContactConstraints[i];
            Equation q;
            q.ends = {
                End{row.m_multiBodyA, row.m_solverBodyIdA, row.m_jacAindex, row.m_deltaVelAindex,
                    row.m_contactNormal1, row.m_relpos1CrossNormal, row.m_angularComponentA},
                End{row.m_multiBodyB, row.m_solverBodyIdB, row.m_jacBindex, row.m_deltaVelBindex,
                    row.m_contactNormal2, row.m_relpos2CrossNormal, row.m_angularComponentB},
            };
            lastFrictionEndWork += double(row.m_appliedImpulse) * (baseSpeed(q) + deltaSpeed(q));
        }
        ++successes;
        return true;
    }
protected:
    btScalar solveSingleIteration(int iteration, btCollisionObject** bodies, int count,
                                  btPersistentManifold** manifolds, int manifoldCount,
                                  btTypedConstraint** constraints, int constraintCount,
                                  const btContactSolverInfo& info, btIDebugDraw* debug) override {
        const bool preserveContactPrediction = boundedRows == BoundedRows::MixedMaterialContact && interiorContact;
        if (usesBoundedSolve()) {
            // The upstream first sweep supplies the prediction, including warm
            // start. Spend the remaining budget on the original island matrix,
            // then finish through Bullet once.
            if (iteration != 0) {
                return 0;
            }
            const bool hasExternalRows = boundedRows == BoundedRows::PointContact &&
                    m_multiBodyNonContactConstraints.size() != 0;
            const bool hasUnsupportedRigidRows = boundedRows == BoundedRows::PointContact && constraintCount != 0;
            if (!enabled || !stickingFriction || hasUnsupportedRigidRows || hasExternalRows ||
                m_multiBodyTorsionalFrictionContactConstraints.size() ||
                m_tmpSolverContactRollingFrictionConstraintPool.size() ||
                (info.m_solverMode & SOLVER_USE_2_FRICTION_DIRECTIONS) == 0) {
                throw std::logic_error("Bounded contact solver received unsupported island rows");
            }
            remainingSweeps = info.m_numIterations - 1;
            lastSweeps = 0;
            normalWarmStart = 0;
            for (int i = 0; i < m_multiBodyNormalContactConstraints.size(); ++i) {
                normalWarmStart += m_multiBodyNormalContactConstraints[i].m_appliedImpulse;
            }
            if (preserveContactPrediction) {
                // The first sweep updates the existing pool slots in place.
                const auto captureImpulses = [](const auto& pool, std::vector<btScalar>& impulses) {
                    impulses.resize(pool.size());
                    for (int slot = 0; slot < pool.size(); ++slot) {
                        impulses[slot] = pool[slot].m_appliedImpulse;
                    }
                };
                captureImpulses(m_tmpSolverContactConstraintPool, rigidPrediction.normal);
                captureImpulses(m_tmpSolverContactFrictionConstraintPool, rigidPrediction.tangent);
                captureImpulses(m_multiBodyNormalContactConstraints, multiPrediction.normal);
                captureImpulses(m_multiBodyFrictionContactConstraints, multiPrediction.tangent);
            }
        }
        const auto result = btMultiBodyConstraintSolver::solveSingleIteration(
            iteration, bodies, count, manifolds, manifoldCount, constraints, constraintCount, info, debug);
        if (iteration == 0) {
            refreshResponses = true;
            acceptedCandidate.clear();
            acceptedCone = false;
        }
        if (enabled && !commonNormals(preserveContactPrediction) && usesBoundedSolve()) {
            throw std::runtime_error("Contact island failed within its sweep budget");
        }
        if (usesBoundedSolve()) {
            return 0;
        }
        return result;
    }

public:
    explicit CoupledContactSolver(CoupledSolverOptions options = {}) : options(options) {}

    // Mixed material islands of a world with an interpolated crease use the primal-dual interior
    // solve (interior_contact.h) within the same update budget. Other worlds keep the original
    // projected Newton solve unchanged.
    void useInteriorContact(bool enabled) { interiorContact = enabled; }

    const std::vector<btScalar>& lastResponseMatrix() const {
        return responseCache;
    }

    void resetPerIslandState() {
        previousActive = 0;
        cachedStates.clear();
        acceptedCandidate.clear();
        acceptedCone = false;
        refreshResponses = true;
        remainingSweeps = 0;
        rigidPrediction.normal.clear();
        rigidPrediction.tangent.clear();
        multiPrediction.normal.clear();
        multiPrediction.tangent.clear();
        m_btSeed2 = 0;
    }

    // Both setup and every stock iteration must see the same two-direction
    // mode. With Bullet's single-direction default, first+1 belongs to the
    // next contact and cannot define this contact's Coulomb disk.
    void solveMultiBodyGroup(btCollisionObject** bodies, int count, btPersistentManifold** manifolds,
                             int manifoldCount, btTypedConstraint** constraints, int constraintCount,
                             btMultiBodyConstraint** multiConstraints, int multiCount,
                             const btContactSolverInfo& info, btIDebugDraw* debug,
                             btDispatcher* dispatcher) override {
        // Contacts on faces inside the static box union never reach the rows (decision D8).
        articulation::removeInternalFaceContacts(manifolds, manifoldCount);
        auto paired = info;
        if (stickingFriction) {
            paired.m_solverMode |= SOLVER_USE_2_FRICTION_DIRECTIONS;
        }
        btMultiBodyConstraintSolver::solveMultiBodyGroup(bodies, count, manifolds, manifoldCount, constraints,
                                                         constraintCount, multiConstraints, multiCount,
                                                         paired, debug, dispatcher);
    }
    btScalar solveGroup(btCollisionObject** bodies, int count, btPersistentManifold** manifolds,
                        int manifoldCount, btTypedConstraint** constraints, int constraintCount,
                        const btContactSolverInfo& info, btIDebugDraw* debug,
                        btDispatcher* dispatcher) override {
        articulation::removeInternalFaceContacts(manifolds, manifoldCount);
        auto paired = info;
        if (stickingFriction) {
            paired.m_solverMode |= SOLVER_USE_2_FRICTION_DIRECTIONS;
        }
        return btMultiBodyConstraintSolver::solveGroup(bodies, count, manifolds, manifoldCount, constraints,
                                                       constraintCount, paired, debug, dispatcher);
    }
    bool enabled = false;
    BoundedRows boundedRows = BoundedRows::None;
    int lastSweeps = 0;
    bool interiorContact = false;
    btScalar normalWarmStart = 0;
    bool dumpedStickingFailure = false;
    bool stickingFriction = false;
    size_t attempts = 0, successes = 0;
    size_t invalidDiskPairs = 0, checkedDisks = 0;
    size_t activeSetSuccesses = 0, enumerationSuccesses = 0;
    size_t feasibleSetSuccesses = 0;
    size_t feasiblePasses = 0, maxFeasiblePasses = 0;
    size_t diskFailures = 0;
    size_t distributionSuccesses = 0;
    size_t distributionIterations = 0;
    size_t separatingResolves = 0;
    size_t candidateReuses = 0;
    size_t dantzigAttempts = 0, dantzigCandidates = 0;
    size_t coneAttempts = 0, coneSuccesses = 0;
    double maxConeImpulse = 0;
    size_t frictionLawRejections = 0;
    size_t algebraRecoveries = 0;
    size_t algebraRejections = 0;
    bool dumpedFinalFailure = false;
    double maxFrictionLawResidual = 0;
    double candidateSeconds = 0, distributionSeconds = 0;
    size_t cachedNullDirections = 0;
    size_t cachedRangeDirections = 0;
    size_t activeFactorizations = 0;
    double maxInstalledResidual = 0;
    double lastContactEndWork = 0, lastOtherEndWork = 0, lastContactTargetWork = 0, lastFrictionEndWork = 0;
};
