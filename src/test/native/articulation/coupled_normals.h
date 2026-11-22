#pragma once

#include "../../../main/native/articulation/coupled_contact_solver.h"

#include <cstdlib>

// Keep the command-line controls of the native experiments in the test adapter.
class CoupledNormals final : public CoupledContactSolver {
    static articulation_cone::SolveOptions coneOptions() {
        articulation_cone::SolveOptions options;
        options.loadBias = std::getenv("SPARK_ARTICULATION_CONE_LOAD_BIAS");
        options.direct = std::getenv("SPARK_ARTICULATION_CONE_DIRECT");
        options.refine = std::getenv("SPARK_ARTICULATION_CONE_REFINE");
        options.profile = std::getenv("SPARK_ARTICULATION_CONE_PROFILE");
        options.trace = true;
        options.inputPath = std::getenv("SPARK_ARTICULATION_CONE_INPUT");
        options.outputPath = std::getenv("SPARK_ARTICULATION_CONE_OUTPUT");
        return options;
    }

    static CoupledSolverOptions solverOptions() {
        CoupledSolverOptions options;
        options.dantzig = std::getenv("SPARK_ARTICULATION_DANTZIG");
        options.reactivate = std::getenv("SPARK_ARTICULATION_REACTIVATE");
        options.forceCone = std::getenv("SPARK_ARTICULATION_FORCE_CONE");
        options.coneFallback = std::getenv("SPARK_ARTICULATION_CONE_FALLBACK");
        options.diagnostics = true;
        options.trace = std::getenv("SPARK_ARTICULATION_TRACE");
        options.stickingMatrixPath = std::getenv("SPARK_ARTICULATION_STICK_MATRIX");
        options.finalMatrixPath = std::getenv("SPARK_ARTICULATION_FINAL_MATRIX");
        options.failurePath = std::getenv("SPARK_ARTICULATION_FAILURE");
        options.cone = coneOptions();
        return options;
    }

public:
    CoupledNormals() : CoupledContactSolver(solverOptions()) {
        stickingFriction = std::getenv("SPARK_ARTICULATION_STICKING");
    }

    bool coneCandidateRegression() {
        const std::vector<double> matrix{1, 0, 0, 0, 1, 0, 0, 0, 1}, lower{0, -1e100, -1e100},
            upper{1e10, 1e100, 1e100};
        const std::vector<articulation_cone::Disk> disks{{0, 1, 2, .6}};
        for (bool sliding : {false, true}) {
            const std::vector<double> rhs =
                sliding ? std::vector<double>{10, 8, 6} : std::vector<double>{10, 2, 1};
            std::vector<double> x{0, 0, 0};
            const bool solved = articulation_cone::solve(matrix, rhs, lower, upper, disks, x, coneOptions());
            const double error = articulation_cone::residual(matrix, rhs, lower, upper, disks, x);
            const double work = x[1] * (x[1] - rhs[1]) + x[2] * (x[2] - rhs[2]);
            std::printf("cone_regression sliding=%d solved=%d residualMps=%.12g impulse=[%.12g,%.12g,%.12g] "
                        "workJ=%.12g\n",
                        sliding, solved, error, x[0], x[1], x[2], work);
            if (!solved || error > 1e-8 || std::hypot(x[1], x[2]) > .6 * x[0] || work > 1e-8) {
                return false;
            }
            if (std::abs(x[0] - 10) > 1e-8 || std::abs(x[1] - (sliding ? 4.8 : 2)) > 1e-8 ||
                std::abs(x[2] - (sliding ? 3.6 : 1)) > 1e-8) {
                return false;
            }
            auto invalid = x;
            invalid[0] += 1e-4;
            if (articulation_cone::validate(matrix, rhs, lower, upper, disks, invalid)) {
                return false;
            }
            invalid = x;
            invalid[1] = -x[1];
            invalid[2] = -x[2];
            if (articulation_cone::validate(matrix, rhs, lower, upper, disks, invalid)) {
                return false;
            }
            // A reloaded normal with stale locked-zero tangents is inside its
            // disk, but is not a Coulomb solution when there is free slip.
            invalid = {10, 0, 0};
            if (articulation_cone::residual(matrix, rhs, lower, upper, disks, invalid) <= 1e-8 ||
                articulation_cone::validate(matrix, rhs, lower, upper, disks, invalid)) {
                return false;
            }
            if (!sliding) {
                auto close = x;
                close[0] += 2e-8;
                close[1] -= 2e-8;
                if (!articulation_cone::refine(matrix, rhs, lower, upper, disks, close) ||
                    !articulation_cone::validate(matrix, rhs, lower, upper, disks, close)) {
                    return false;
                }
                // A sticking refinement cannot erase a macroscopic physical
                // inconsistency while claiming its original law was passed.
                auto inconsistent = matrix;
                inconsistent[0] = 0;
                close = x;
                if (articulation_cone::refine(inconsistent, rhs, lower, upper, disks, close)) {
                    return false;
                }
            }
        }
        // Two rank-dependent support points share each physical response.
        // The second initially carries traction without normal load: candidate
        // refinement must redistribute both without changing total response.
        std::vector<double> duplicate(36, 0), target{10, 2, 0, 10, 2, 0};
        for (size_t axis = 0; axis < 3; ++axis) {
            for (size_t i : {axis, axis + 3}) {
                for (size_t j : {axis, axis + 3}) {
                    duplicate[i * 6 + j] = 1;
                }
            }
        }
        std::vector<double> lows(6, -1e100), highs(6, 1e100), trial{10, 0, 0, 0, 2, 0};
        lows[0] = lows[3] = 0;
        const std::vector<articulation_cone::Disk> contacts{{0, 1, 2, .6}, {3, 4, 5, .6}};
        if (!articulation_cone::refine(duplicate, target, lows, highs, contacts, trial) ||
            !articulation_cone::validate(duplicate, target, lows, highs, contacts, trial)) {
            return false;
        }
        if (std::abs(trial[0] + trial[3] - 10) > 1e-8 || std::abs(trial[1] + trial[4] - 2) > 1e-8) {
            return false;
        }
        std::printf("cone_dependent_refinement loads=[%.12g,%.12g] traction=[%.12g,%.12g]\n", trial[0],
                    trial[3], trial[1], trial[4]);
        return true;
    }
    bool replayDistribution(const char* path, bool reactivate = false) {
        auto* file = std::fopen(path, "r");
        if (!file) {
            return false;
        }
        size_t n = 0, count = 0;
        if (std::fscanf(file, "%zu %zu", &n, &count) != 2 || !n || n > 1024 || count > n) {
            std::fclose(file);
            return false;
        }
        std::vector<Equation> rows(n);
        std::vector<btScalar> matrix(n * n), rhs(n), x(n);
        for (size_t i = 0; i < n; ++i) {
            double v[4];
            if (std::fscanf(file, "%lf %lf %lf %lf", v, v + 1, v + 2, v + 3) != 4) {
                std::fclose(file);
                return false;
            }
            rhs[i] = v[0];
            rows[i].lower = v[1];
            rows[i].upper = v[2];
            x[i] = v[3];
            for (size_t j = 0; j < n; ++j) {
                double value;
                if (std::fscanf(file, "%lf", &value) != 1) {
                    std::fclose(file);
                    return false;
                }
                matrix[i * n + j] = value;
            }
        }
        std::vector<Disk> disks(count);
        for (auto& disk : disks) {
            if (std::fscanf(file, "%zu %zu %zu %lf", &disk.normal, &disk.first, &disk.second,
                            &disk.friction) != 4 ||
                disk.normal >= n || disk.first >= n || disk.second >= n) {
                std::fclose(file);
                return false;
            }
        }
        std::fclose(file);
        if (std::getenv("SPARK_ARTICULATION_CONE_REPLAY")) {
            std::vector<double> lower(n), upper(n), candidate(x.begin(), x.end());
            std::vector<articulation_cone::Disk> cones;
            for (size_t i = 0; i < n; ++i) {
                lower[i] = rows[i].lower;
                upper[i] = rows[i].upper;
            }
            for (const auto& disk : disks) {
                cones.push_back({disk.normal, disk.first, disk.second, disk.friction});
            }
            const bool solved = articulation_cone::solve(std::vector<double>(matrix.begin(), matrix.end()),
                                                         std::vector<double>(rhs.begin(), rhs.end()), lower,
                                                         upper, cones, candidate);
            for (const auto& disk : disks) {
                lower[disk.first] = lower[disk.second] = -SIMD_INFINITY;
                upper[disk.first] = upper[disk.second] = SIMD_INFINITY;
            }
            const double error = articulation_cone::residual(
                std::vector<double>(matrix.begin(), matrix.end()),
                std::vector<double>(rhs.begin(), rhs.end()), lower, upper, cones, candidate);
            std::printf("cone_candidate_replay solved=%d originalResidualMps=%.12g\n", solved, error);
            return solved && error <= 1e-8;
        }
        if (reactivate) {
            for (size_t pass = 0; pass < n; ++pass) {
                bool changed = false;
                for (const auto& disk : disks) {
                    double residual = -rhs[disk.normal];
                    for (size_t j = 0; j < n; ++j) {
                        residual += matrix[disk.normal * n + j] * x[j];
                    }
                    const bool separating = x[disk.normal] == rows[disk.normal].lower && residual > 1e-8;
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
                if (!changed) {
                    break;
                }
                for (size_t i = 0; i < n; ++i) {
                    rows[i].old = x[i];
                }
                if (!feasibleLcp(matrix, rhs, rows, x) && !basicLcp(matrix, rhs, rows, x)) {
                    std::fprintf(stderr, "reactivation_algebra_failed pass=%zu\n", pass);
                    return false;
                }
                std::fprintf(stderr, "reactivation_algebra_solved pass=%zu\n", pass);
                if (pass == n - 1) {
                    return false;
                }
            }
        }
        const bool result = distributeSticking(matrix, rhs, rows, disks, x);
        double violation = 0, diskViolation = 0;
        for (size_t i = 0; i < n; ++i) {
            double residual = -rhs[i];
            for (size_t j = 0; j < n; ++j) {
                residual += matrix[i * n + j] * x[j];
            }
            if (x[i] > rows[i].lower) {
                violation = std::max(violation, residual);
            }
            if (x[i] < rows[i].upper) {
                violation = std::max(violation, -residual);
            }
        }
        for (const auto& disk : disks) {
            diskViolation = std::max(diskViolation, std::hypot(x[disk.first], x[disk.second]) -
                                                        disk.friction * x[disk.normal]);
        }
        std::printf("distribution_replay rows=%zu disks=%zu accepted=%d residualMps=%.12g diskExcessNs=%.12g "
                    "iterations=%zu\n",
                    n, count, result, violation, diskViolation, distributionIterations);
        return result;
    }
    bool dependentBoundedRows() {
        // Twenty duplicate contacts coupled to one bounded spring. The spring
        // stops at -2 Ns; contacts jointly carry +3 Ns. Every duplicate must
        // satisfy the same original equation although the matrix is rank two.
        const size_t n = 21;
        std::vector<Equation> rows(n);
        std::vector<btScalar> matrix(n * n, 1), rhs(n, 1), x;
        for (size_t i = 0; i < n; ++i) {
            rows[i].old = 0;
            rows[i].lower = 0;
            rows[i].upper = SIMD_INFINITY;
        }
        rows.back().lower = -2;
        rows.back().upper = 2;
        rhs.back() = -3;
        matrix.back() = 2;
        const bool accepted = basicLcp(matrix, rhs, rows, x);
        double contactLoad = 0;
        for (size_t i = 0; i < n - 1; ++i) {
            contactLoad += x[i];
        }
        std::printf("dependent_bounded_rows accepted=%d contacts=%.12g spring=%.12g active=%zu feasible=%zu "
                    "enumeration=%zu\n",
                    accepted, contactLoad, double(x.back()), activeSetSuccesses, feasibleSetSuccesses,
                    enumerationSuccesses);
        return accepted && std::abs(contactLoad - 3) < 1e-8 && std::abs(x.back() + 2) < 1e-8 &&
               enumerationSuccesses == 0;
    }
    bool dependentFrictionDistribution() {
        // Two equivalent support points: the initial algebraic solution puts
        // all normal load on one point and all traction on the other.
        std::vector<Equation> rows(6);
        for (auto& row : rows) {
            row.lower = -SIMD_INFINITY;
            row.upper = SIMD_INFINITY;
            row.old = 0;
        }
        rows[0].lower = rows[3].lower = 0;
        std::vector<btScalar> matrix(36, 0), rhs{10, 2, 0, 10, 2, 0}, x{10, 0, 0, 0, 2, 0};
        for (int axis = 0; axis < 3; ++axis) {
            for (int i : {axis, axis + 3}) {
                for (int j : {axis, axis + 3}) {
                    matrix[i * 6 + j] = 1;
                }
            }
        }
        const bool result = distributeSticking(matrix, rhs, rows, {{0, 1, 2, .6}, {3, 4, 5, .6}}, x);
        std::printf(
            "dependent_friction_distribution accepted=%d loads=[%.12g,%.12g] tangents=[%.12g,%.12g]\n",
            result, double(x[0]), double(x[3]), double(x[1]), double(x[4]));
        return result && std::abs(x[0] + x[3] - 10) < 1e-8 && std::abs(x[1] + x[4] - 2) < 1e-8;
    }
    bool inconsistentFrictionDistribution() {
        // Duplicate witnesses differ below the frozen velocity tolerance. Fit
        // all witnesses and prove the installed candidate satisfies each one;
        // choosing only one independent equation must not hide the others.
        std::vector<Equation> rows(6);
        for (auto& row : rows) {
            row.lower = -SIMD_INFINITY;
            row.upper = SIMD_INFINITY;
            row.old = 0;
        }
        rows[0].lower = rows[3].lower = 0;
        std::vector<btScalar> matrix(36, 0), rhs{10, 2, 0, 10 + 6e-9, 2 - 6e-9, 0}, x{10, 0, 0, 0, 2, 0};
        for (int axis = 0; axis < 3; ++axis) {
            for (int i : {axis, axis + 3}) {
                for (int j : {axis, axis + 3}) {
                    matrix[i * 6 + j] = 1;
                }
            }
        }
        const bool result = distributeSticking(matrix, rhs, rows, {{0, 1, 2, .6}, {3, 4, 5, .6}}, x);
        std::printf("inconsistent_friction_distribution accepted=%d normal=%.12g tangent=%.12g\n", result,
                    double(x[0] + x[3]), double(x[1] + x[4]));
        rhs[3] = 10 + 1e-5;
        rhs[4] = 2 - 1e-5;
        x = {10, 0, 0, 0, 2, 0};
        const bool outsideGate = distributeSticking(matrix, rhs, rows, {{0, 1, 2, .6}, {3, 4, 5, .6}}, x);
        std::printf("inconsistent_friction_rejection accepted=%d\n", outsideGate);
        return result && !outsideGate;
    }
    bool stickingDistributionWithIncompletePivots() {
        // Both witnesses belong to the same velocity response, so their
        // impulses sum to one normal and two tangent loads. The initial
        // impulses need redistribution to put both tangents inside the disks.
        constexpr size_t count = 6;
        std::vector<Equation> rows(count);
        for (auto& row : rows) {
            row.lower = -SIMD_INFINITY;
            row.upper = SIMD_INFINITY;
        }
        rows[0].lower = rows[3].lower = 0;
        std::vector<btScalar> response(count * count);
        for (size_t axis = 0; axis < 3; ++axis) {
            for (const size_t a : {axis, axis + 3}) {
                for (const size_t b : {axis, axis + 3}) {
                    response[a * count + b] = 1;
                }
            }
        }
        const std::vector<Disk> disks{{0, 1, 2, .6}, {3, 4, 5, .6}};
        const std::vector<btScalar> velocity{10, 2, 1, 10, 2, 1};
        const std::vector<btScalar> initial{10, 0, 0, 0, 2, 1};
        auto full = initial;
        auto incomplete = initial;
        // The first projection of -initial must preserve the total second
        // tangential impulse. A basis containing only rows 0 and 1 cannot.
        const bool originalAccepted = distributeSticking(response, velocity, rows, disks, full);
        const bool incompleteAccepted = distributeSticking(response, velocity, rows, disks, incomplete, {0, 1});
        return originalAccepted && incompleteAccepted && incomplete == full &&
               std::abs(incomplete[2] + incomplete[5] - 1) < 1e-8;
    }
    bool replay(const char* path) {
        auto* file = std::fopen(path, "r");
        if (!file) {
            return false;
        }
        int n = 0;
        if (std::fscanf(file, "%d", &n) != 1 || n < 1 || n > 1024) {
            std::fclose(file);
            return false;
        }
        std::vector<Equation> rows(n);
        std::vector<btScalar> matrix(n * n), rhs(n), x;
        for (int i = 0; i < n; ++i) {
            double values[4];
            if (std::fscanf(file, "%lf %lf %lf %lf", values, values + 1, values + 2, values + 3) != 4) {
                std::fclose(file);
                return false;
            }
            rhs[i] = values[0];
            rows[i].lower = values[1];
            rows[i].upper = values[2];
            rows[i].old = values[3];
            for (int j = 0; j < n; ++j) {
                double value;
                if (std::fscanf(file, "%lf", &value) != 1) {
                    std::fclose(file);
                    return false;
                }
                matrix[i * n + j] = value;
            }
        }
        std::fclose(file);
        const bool result = basicLcp(matrix, rhs, rows, x);
        std::printf("contact_replay rows=%d accepted=%d active=%zu feasible=%zu enumeration=%zu\n", n, result,
                    activeSetSuccesses, feasibleSetSuccesses, enumerationSuccesses);
        return result;
    }
};
