#pragma once

#include "interior_contact_system.h"
#include <optional>

#include <cstdio>

namespace articulation_cone::interior {

// Try the separating branch when the last interior direction is rank
// deficient. These bounds select a private Newton direction. Acceptance
// checks the unmodified normal and tangential equations for every contact.
inline bool finishSeparatingContacts(const Solve& equations, const Iterate& state,
                                     std::vector<double>& impulse, bool* triedScalarBounds = nullptr) {
    constexpr double residualTolerance = 1e-8;
    const auto normalSpeed = equations.speeds(state.impulse);
    auto trialUpper = equations.upper;
    auto trialLower = equations.lower;
    for (const auto& disk : equations.disks) {
        const auto row = disk.normal;
        if (normalSpeed[row] > residualTolerance) {
            trialUpper[row] = 0;
        }
    }
    auto candidate = state.impulse;
    if (triedScalarBounds) {
        // A strictly separating scalar row at its lower bound applies no
        // impulse; a row still driven past a finite upper bound (a travel stop, Codex review 0121)
        // sits at that bound. Try these bounds only as private active-set predictions.
        for (std::size_t row = 0; row < equations.count; ++row) {
            if (equations.lower[row] == 0 && candidate[row] < trialUpper[row] &&
                normalSpeed[row] > residualTolerance) {
                trialUpper[row] = 0;
                candidate[row] = 0;
                *triedScalarBounds = true;
            } else if (trialUpper[row] < std::numeric_limits<double>::max() &&
                       normalSpeed[row] < -residualTolerance) {
                trialLower[row] = trialUpper[row];
                candidate[row] = trialUpper[row];
                *triedScalarBounds = true;
            }
        }
        if (!*triedScalarBounds) {
            return false;
        }
    }
    int updates = 0;
    articulation_cone::boundedProjectedContact(equations.matrix, equations.target, trialLower,
                                               trialUpper, equations.disks, candidate, 1, updates, true);
    if (!articulation_cone::validate(equations.matrix, equations.target, equations.lower,
                                     equations.upper, equations.disks, candidate)) {
        return false;
    }
    impulse = std::move(candidate);
    return true;
}

// Sliding parametrisation of one interior iterate, shared by the sliding finishes below (Codex reviews
// 0129/0130 and 0191/0193, SuperbWarfare 99A structure static contact).
//
// Active set, from the iterate's row speeds v = A x - b (m/s) and a diagonal projection:
//   - a scalar row whose projection falls to its lower bound is fixed at that bound; one projecting
//     past its upper bound is fixed there; with `unloadSeparating`, a zero-lower row separating faster
//     than the 1e-8 m/s acceptance gate is also fixed at its lower bound; every other scalar row is free;
//   - a disk whose normal is fixed at zero carries no tangential impulse; a loaded disk slides:
//     its tangential impulse is -mu * d * lambda_n, with d the current tangential slip direction.
//     The direction must be identifiable (slip > 1e-8 m/s), otherwise no proposal is made.
// Equations, in the free normal impulses only (each loaded disk's tangential impulse follows its
// normal): every free row stops (v = 0), and every sliding disk keeps its slip parallel to d (the
// slip component across d is zero). The rank-revealing least-squares fit keeps only identifiable
// response directions; the rank threshold is machine epsilon on the largest squared row norm, one
// common scale so the relative velocity residuals are preserved. The fit is returned as an orthonormal
// basis B of the identifiable directions and coordinates c: B (x_free - seed_free) = c.
struct SlidingFit {
    std::vector<double> trial;
    std::vector<std::size_t> free;
    // Per normal row: its sliding disk (null when the disk is unloaded or the row has none) and the unit
    // slip direction in the disk's two tangential rows.
    std::vector<const Disk*> slidingDisk;
    std::vector<double> firstDirection;
    std::vector<double> secondDirection;
    std::vector<std::vector<double>> basis;
    std::vector<double> coordinates;
    // Leading axes whose correction the bounded fit keeps (isolated candidate, Cage 0284 / Codex 0281); equal to
    // basis.size() unless prepareSlidingFit's gate truncation dropped trailing axes.
    std::size_t gatedRank = 0;

    void slideAlong(const Disk& disk) {
        const auto normal = disk.normal;
        trial[disk.first] = -disk.friction * firstDirection[normal] * trial[normal];
        trial[disk.second] = -disk.friction * secondDirection[normal] * trial[normal];
    }

    // Recomputes every sliding disk's tangential impulse from its normal.
    void slideAll(const Solve& equations) {
        for (const auto& disk : equations.disks) {
            if (slidingDisk[disk.normal]) {
                slideAlong(disk);
            }
        }
    }
};

inline bool tangentialProjectionInside(const Solve& equations, const Disk& disk,
                                       const std::vector<double>& impulse, const std::vector<double>& speed) {
    const auto count = equations.count;
    const auto first = disk.first;
    const auto second = disk.second;
    const double diagonalSum = equations.matrix[first * count + first] +
                               equations.matrix[second * count + second];
    const double step = 1 / std::max(diagonalSum, 1e-10);
    const double trialFirst = impulse[first] - step * speed[first];
    const double trialSecond = impulse[second] - step * speed[second];
    return std::hypot(trialFirst, trialSecond) < disk.friction * impulse[disk.normal];
}

enum class SlidingDirection {
    velocity,
    impulse,
    impulseIfAidingSlip,
    impulseWhenProjectedInside,
};

// Resolving a slip direction from a partially converged iterate is unreliable
// when the friction impulse aids that slip above the original speed tolerance.
inline bool impulseAidsSlip(const Disk& disk, const std::vector<double>& impulse,
                           const std::vector<double>& velocity, double speedTolerance) {
    const double first = impulse[disk.first];
    const double second = impulse[disk.second];
    const double work = first * velocity[disk.first] + second * velocity[disk.second];
    return work > speedTolerance * std::hypot(first, second);
}

inline bool prepareSlidingFit(const Solve& equations, const std::vector<double>& seed, bool unloadSeparating,
                              SlidingFit& fit, SlidingDirection direction = SlidingDirection::velocity,
                              bool truncateToGate = false) {
    constexpr double velocityTolerance = 1e-8;
    const auto speed = equations.speeds(seed);
    const auto count = seed.size();
    std::vector<bool> tangent(count, false);
    for (const auto& disk : equations.disks) {
        tangent[disk.first] = true;
        tangent[disk.second] = true;
    }
    std::vector<bool> fixed(count, false);
    auto& trial = fit.trial;
    auto& free = fit.free;
    trial = seed;
    free.clear();
    for (std::size_t row = 0; row < count; ++row) {
        if (tangent[row]) {
            continue;
        }
        const auto diagonal = equations.matrix[row * count + row];
        if (!(diagonal > 0)) {
            return false;
        }
        const double low = equations.lower[row];
        const double high = equations.upper[row];
        const double projected = seed[row] - speed[row] / diagonal;
        if (projected <= low || (unloadSeparating && low == 0 && speed[row] > velocityTolerance)) {
            fixed[row] = true;
            trial[row] = low;
        } else if (projected >= high) {
            fixed[row] = true;
            trial[row] = high;
        } else {
            free.push_back(row);
        }
    }
    if (free.empty()) {
        return false;
    }
    fit.slidingDisk.assign(count, nullptr);
    fit.firstDirection.assign(count, 0.0);
    fit.secondDirection.assign(count, 0.0);
    for (const auto& disk : equations.disks) {
        const auto normal = disk.normal;
        if (fixed[normal] && trial[normal] == 0) {
            trial[disk.first] = 0;
            trial[disk.second] = 0;
            continue;
        }
        const bool useImpulse = direction == SlidingDirection::impulse ||
            (direction != SlidingDirection::velocity &&
             impulseAidsSlip(disk, seed, speed, velocityTolerance)) ||
            (direction == SlidingDirection::impulseWhenProjectedInside &&
             tangentialProjectionInside(equations, disk, seed, speed));
        const double first = useImpulse ? -seed[disk.first] : speed[disk.first];
        const double second = useImpulse ? -seed[disk.second] : speed[disk.second];
        const double magnitude = std::hypot(first, second);
        const double minimum = useImpulse ? 0.0 : velocityTolerance;
        if (!(magnitude > minimum) || !std::isfinite(magnitude) || !(disk.friction > 0)) {
            return false;
        }
        fit.slidingDisk[normal] = &disk;
        fit.firstDirection[normal] = first / magnitude;
        fit.secondDirection[normal] = second / magnitude;
        fit.slideAlong(disk);
    }
    const auto trialSpeed = equations.speeds(trial);
    // Speed of `row` per unit impulse on normal `column`, including the sliding tangential impulse
    // that follows a disk's normal.
    const auto response = [&](std::size_t row, std::size_t column) {
        const double* coefficients = equations.matrix.data() + row * count;
        const auto* disk = fit.slidingDisk[column];
        if (!disk) {
            return coefficients[column];
        }
        const double tangential = fit.firstDirection[column] * coefficients[disk->first] +
                                  fit.secondDirection[column] * coefficients[disk->second];
        return coefficients[column] - disk->friction * tangential;
    };
    std::vector<std::vector<double>> rows;
    std::vector<double> targets;
    for (const auto row : free) {
        auto& coefficients = rows.emplace_back();
        for (const auto column : free) {
            coefficients.push_back(response(row, column));
        }
        targets.push_back(-trialSpeed[row]);
    }
    for (const auto& disk : equations.disks) {
        const auto normal = disk.normal;
        if (!fit.slidingDisk[normal]) {
            continue;
        }
        // Slip across the direction: second * v_first - first * v_second.
        auto& coefficients = rows.emplace_back();
        for (const auto column : free) {
            coefficients.push_back(fit.secondDirection[normal] * response(disk.first, column) -
                                   fit.firstDirection[normal] * response(disk.second, column));
        }
        targets.push_back(-fit.secondDirection[normal] * trialSpeed[disk.first] +
                          fit.firstDirection[normal] * trialSpeed[disk.second]);
    }
    double largestNormSquared = 0;
    for (const auto& row : rows) {
        const double normSquared = std::inner_product(row.begin(), row.end(), row.begin(), 0.0);
        largestNormSquared = std::max(largestNormSquared, normSquared);
    }
    if (!(largestNormSquared > 0) || !std::isfinite(largestNormSquared)) {
        return false;
    }
    const double threshold = largestNormSquared * std::numeric_limits<double>::epsilon();
    if (!articulation_contact::fitStickingAffineSpace(rows, targets, free.size(), fit.basis, fit.coordinates,
                                                      threshold)) {
        return false;
    }
    fit.gatedRank = fit.basis.size();
    if (!truncateToGate) {
        return true;
    }
    // Discrepancy truncation (isolated candidate, Cage 0284 / Codex 0281). The fit's equations need only meet the
    // original acceptance gate (1e-8 m/s per row). Trailing axes of the rank-revealing fit are dropped while the
    // fit without them still meets that gate on every row: such an axis fits only velocity below the gate, and its
    // coordinate is amplified by the axis' small pivot (220 rows after the 14th update: 28th axis, singular value
    // 7.5e-11, 4.9e-10 m/s of target for 6.49 N*s of load, which then leaves the bounds). When the full fit
    // already misses the gate, nothing is dropped. Speeds are in m/s, loads in N*s.
    constexpr double gate = 1e-8;
    const auto rank = fit.basis.size();
    // Largest row residual |rows * load - targets| of a correction `load` over the free columns.
    const auto rowResidual = [&](const std::vector<double>& load) {
        double worst = 0;
        for (std::size_t row = 0; row < rows.size(); ++row) {
            const double speedChange = std::inner_product(rows[row].begin(), rows[row].end(), load.begin(), 0.0);
            worst = std::max(worst, std::abs(speedChange - targets[row]));
        }
        return worst;
    };
    std::vector<double> load(free.size(), 0.0);
    for (std::size_t axis = 0; axis < rank; ++axis) {
        for (std::size_t column = 0; column < free.size(); ++column) {
            load[column] += fit.basis[axis][column] * fit.coordinates[axis];
        }
    }
    if (!(rowResidual(load) <= gate)) {
        return true;
    }
    while (fit.gatedRank > 1) {
        const auto last = fit.gatedRank - 1;
        auto reduced = load;
        for (std::size_t column = 0; column < free.size(); ++column) {
            reduced[column] -= fit.basis[last][column] * fit.coordinates[last];
        }
        if (!(rowResidual(reduced) <= gate)) {
            break;
        }
        load = std::move(reduced);
        fit.gatedRank = last;
    }
    return true;
}

// Accepts `trial` through the original residual and validate (gate 1e-8 m/s).
inline bool acceptTrial(const Solve& equations, const std::vector<double>& trial, std::vector<double>& accepted,
                        double& error) {
    error = articulation_cone::residual(equations.matrix, equations.target, equations.lower, equations.upper,
                                        equations.disks, trial);
    if (!(error <= 1e-8)) {
        return false;
    }
    auto checked = trial;
    if (!articulation_cone::validate(equations.matrix, equations.target, equations.lower, equations.upper,
                                     equations.disks, checked)) {
        return false;
    }
    accepted = std::move(checked);
    return true;
}

// Sliding finish (Codex reviews 0129/0130, 236 rows): when two consecutive interior corrections are both
// blocked at the boundary margin with friction disks present, propose one complete active set from the
// current iterate (sliding fit with `unloadSeparating`) and take the unbounded least-squares loads.
// Observed case: the interior keeps a small impulse on a separating normal (0.0132 N s, +4.57e-6 m/s)
// and cannot reselect it within the budget. Limits: the slip direction is frozen at the iterate's; a
// proposal is only a candidate, and the original residual and validate decide acceptance. Returns true
// and writes `accepted` only then.
enum class SlidingFinish { unavailable, rejected, accepted };

inline SlidingFinish fitSlidingLoads(const Solve& equations, const std::vector<double>& seed,
                                     std::vector<double>& accepted, bool trace) {
    SlidingFit fit;
    if (!prepareSlidingFit(equations, seed, true, fit)) {
        return SlidingFinish::unavailable;
    }
    for (std::size_t column = 0; column < fit.free.size(); ++column) {
        for (std::size_t axis = 0; axis < fit.basis.size(); ++axis) {
            fit.trial[fit.free[column]] += fit.basis[axis][column] * fit.coordinates[axis];
        }
    }
    fit.slideAll(equations);
    double error = 0;
    const bool valid = acceptTrial(equations, fit.trial, accepted, error);
    if (trace) {
        std::fprintf(stderr, "sliding free=%zu rank=%zu residual=%.15g accepted=%d\n", fit.free.size(),
                     fit.basis.size(), error, valid);
    }
    return valid ? SlidingFinish::accepted : SlidingFinish::rejected;
}

inline bool tangentialProjectionsInside(const Solve& equations, const std::vector<double>& impulse,
                                        const std::vector<double>& speed) {
    return std::all_of(equations.disks.begin(), equations.disks.end(), [&](const Disk& disk) {
        return tangentialProjectionInside(equations, disk, impulse, speed);
    });
}

// Bounded sliding loads (Codex reviews 0191/0193/0198, 227 rows): the same sliding fit without the
// speed-based unloading, with every free scalar impulse held inside its original bounds. The loads are
// x = clip(seed + B^T y, lower, upper); y starts at the fit's coordinates c and is corrected by Newton
// steps on B (x - seed) = c using only the unclipped columns (Gram matrix of B restricted to them,
// solved with solveDenseLinear). Each evaluated candidate is one original update and is checked by the
// original residual and validate; at most `remaining` are evaluated, `used` reports how many. The
// iteration stops early, leaving the rest of the budget to the interior method, when it cannot progress:
// no column is clipped (then the next Newton step is exactly zero), or the original residual did not
// decrease (a diverging or cycling active set: 236 rows, M6 inputs). Observed
// case: from the iterates after the 14th and 15th updates, the third candidate is accepted
// (2.65e-9 and 2.59e-9 m/s), while the unbounded fit leaves the bounds. Returns true and writes
// `accepted` only on acceptance; otherwise the caller keeps its interior state.
inline bool fitBoxLoads(const Solve& equations, const std::vector<double>& seed, std::vector<double>& accepted,
                        int remaining, int& used, bool trace,
                        SlidingDirection direction = SlidingDirection::velocity,
                        bool truncateToGate = false, bool* reconsiderSticking = nullptr) {
    used = 0;
    SlidingFit fit;
    if (!prepareSlidingFit(equations, seed, false, fit, direction, truncateToGate)) {
        return false;
    }
    const std::size_t rank = fit.gatedRank;
    if (rank == 0) {
        return false;
    }
    fit.basis.resize(rank);
    fit.coordinates.resize(rank);
    std::vector<double> dual = fit.coordinates;
    std::vector<bool> interior(fit.free.size());
    double previousError = std::numeric_limits<double>::infinity();
    for (int update = 1; update <= remaining; ++update) {
        std::size_t clipped = 0;
        bool clippedIndependentBound = false;
        for (std::size_t column = 0; column < fit.free.size(); ++column) {
            const auto row = fit.free[column];
            double load = seed[row];
            for (std::size_t axis = 0; axis < rank; ++axis) {
                load += fit.basis[axis][column] * dual[axis];
            }
            interior[column] = load >= equations.lower[row] && load <= equations.upper[row];
            clipped += interior[column] ? 0 : 1;
            clippedIndependentBound |= !interior[column] && fit.slidingDisk[row] == nullptr;
            fit.trial[row] = std::clamp(load, equations.lower[row], equations.upper[row]);
        }
        fit.slideAll(equations);
        used = update;
        double error = 0;
        const bool valid = acceptTrial(equations, fit.trial, accepted, error);
        if (trace) {
            std::fprintf(stderr, "box update=%d free=%zu rank=%zu clipped=%zu residual=%.15g accepted=%d\n", update,
                         fit.free.size(), rank, clipped, error, valid);
        }
        if (valid) {
            return true;
        }
        if (update == remaining || clipped == 0 || !(error < previousError)) {
            break;
        }
        // The affine model fixes the sliding directions and scalar
        // activity of the seed. Refresh both sets when clipping changes an
        // independent scalar bound and either the tangents still project
        // inside the disks or the first fit increases the original residual.
        if (update == 1 && clippedIndependentBound) {
            const bool worseThanSeed = error > articulation_cone::residual(
                equations.matrix, equations.target, equations.lower, equations.upper, equations.disks, seed);
            const bool projectsInside = tangentialProjectionsInside(equations, seed, equations.speeds(seed));
            if (worseThanSeed || projectsInside) {
                if (reconsiderSticking) {
                    *reconsiderSticking = worseThanSeed && !projectsInside;
                }
                break;
            }
        }
        previousError = error;
        // Newton step on B (x - seed) = c over the unclipped columns.
        std::vector<double> rhs = fit.coordinates;
        std::vector<double> gram(rank * rank, 0.0);
        for (std::size_t axis = 0; axis < rank; ++axis) {
            for (std::size_t column = 0; column < fit.free.size(); ++column) {
                const auto row = fit.free[column];
                rhs[axis] -= fit.basis[axis][column] * (fit.trial[row] - seed[row]);
                if (interior[column]) {
                    for (std::size_t other = 0; other <= axis; ++other) {
                        gram[axis * rank + other] += fit.basis[axis][column] * fit.basis[other][column];
                    }
                }
            }
        }
        for (std::size_t axis = 0; axis < rank; ++axis) {
            for (std::size_t other = 0; other < axis; ++other) {
                gram[other * rank + axis] = gram[axis * rank + other];
            }
        }
        std::vector<double> increment;
        if (!articulation::solveDenseLinear(std::move(gram), std::move(rhs), increment)) {
            return false;
        }
        for (std::size_t axis = 0; axis < rank; ++axis) {
            dual[axis] += increment[axis];
        }
    }
    return false;
}

// Mixed stick/slip loads with reselection (Codex reviews 0205/0208, 235 rows). Active set of one finish:
// every scalar row free or fixed at a bound; every friction disk unloaded (normal fixed at zero, no
// tangential impulse), sliding (tangential impulse -mu lambda_n d along a fixed unit slip direction d) or
// sticking (both tangential impulses free). One evaluation fits the set's linear conditions at the current
// candidate x (free rows stop, sticking disks have zero tangential speed, sliding disks no slip across d)
// with the rank-revealing affine fit, clips free scalar impulses to their bounds, recomputes the sliding
// tangents and checks the original residual and validate; it is one original update. The next set follows
// from the evaluated candidate and its recomputed speeds:
//   - a free scalar row that left its bounds is fixed at that bound; a fixed row whose speed now drives it
//     back inside (closing at a lower bound, faster than 1e-8 m/s) becomes free again;
//   - a sticking disk whose tangential impulse leaves the disk slides, d = -t / |t|;
//   - a sliding disk whose slip along d is not positive (opposed or below 1e-8 m/s) sticks;
//   - a disk whose normal is fixed at zero is unloaded; a freed unloaded disk slides when its slip exceeds
//     1e-8 m/s, otherwise it sticks.
// The initial set comes from the seed: rows by their diagonal projection, disks by their slip. It stops
// when the set no longer changes or the budget is spent; `used` counts evaluations. Writes `accepted`
// only on acceptance; the caller keeps its interior state otherwise.
enum class DiskState { unloaded, sliding, sticking };
// projectedStickingWithRelease: projectedSticking, and additionally every independent scalar row (not a disk normal)
// with a zero lower bound whose seed speed separates faster than the disks' summed tangential slip plus the 1e-8 m/s
// tolerance starts fixed at that bound (released).
enum class MixedSeed {
    any,
    nonSliding,
    sticking,
    singleSliding,
    projectedSticking,
    projectedStickingWithProgress,
    fittedSticking,
    projectedStickingWithRelease,
};

// Find a feasible impulse close to the fitted load. The affine target
// is B * fitted, with B the orthonormal basis of the free speed equations.
// Newton in its dual coordinates uses the exact box and Coulomb cone
// projection. Only the original contact validator can accept the result.
inline bool fitStickingLoadBounds(const Solve& equations, const std::vector<std::size_t>& columns,
                                  const std::vector<std::size_t>& columnOfRow, const std::vector<bool>& tangent,
                                  const std::vector<std::vector<double>>& basis, const std::vector<double>& fitted,
                                  std::vector<double>& accepted, int remaining, int& used, bool trace, bool requireProgress) {
    const auto width = columns.size();
    const auto rank = basis.size();
    if (rank == 0 || used >= remaining) {
        return false;
    }
    std::vector<bool> contactNormal(fitted.size(), false);
    for (const auto& disk : equations.disks) {
        contactNormal[disk.normal] = true;
    }
    std::vector<double> multiplier(rank, 0.0);
    std::vector<double> mappedAxis(rank);
    std::vector<double> difference(width);
    double previousError = std::numeric_limits<double>::infinity();
    while (used < remaining) {
        auto candidate = fitted;
        std::vector<double> jacobian(rank * rank, 0.0);
        for (std::size_t axis = 0; axis < rank; ++axis) {
            jacobian[axis * rank + axis] = 1;
        }
        // Subtract an inactive projection direction from B * B^T.
        // The sentinel width represents an impulse fixed by the active set.
        const auto removeDirection = [&](const std::array<std::size_t, 3>& indices,
                                         const ConeVector& weights, double loss) {
            std::fill(mappedAxis.begin(), mappedAxis.end(), 0.0);
            for (std::size_t entry = 0; entry < indices.size(); ++entry) {
                if (indices[entry] == width || weights[entry] == 0) {
                    continue;
                }
                for (std::size_t axis = 0; axis < rank; ++axis) {
                    mappedAxis[axis] += basis[axis][indices[entry]] * weights[entry];
                }
            }
            for (std::size_t axis = 0; axis < rank; ++axis) {
                for (std::size_t other = 0; other <= axis; ++other) {
                    jacobian[axis * rank + other] -= loss * mappedAxis[axis] * mappedAxis[other];
                }
            }
        };
        for (std::size_t column = 0; column < width; ++column) {
            const auto row = columns[column];
            for (std::size_t axis = 0; axis < rank; ++axis) {
                candidate[row] += multiplier[axis] * basis[axis][column];
            }
            if (!tangent[row] && !contactNormal[row]) {
                const double unbounded = candidate[row];
                candidate[row] = std::clamp(unbounded, equations.lower[row], equations.upper[row]);
                if (unbounded <= equations.lower[row] || unbounded >= equations.upper[row]) {
                    removeDirection({column, width, width}, {1, 0, 0}, 1);
                }
            }
        }
        for (const auto& disk : equations.disks) {
            const auto normal = disk.normal;
            const auto first = disk.first;
            const auto second = disk.second;
            const std::array indices{columnOfRow[normal], columnOfRow[first], columnOfRow[second]};
            const double friction = disk.friction;
            const double length = std::hypot(candidate[first], candidate[second]);
            const double coneScale = 1 + friction * friction;
            const double unbounded = candidate[normal];
            // Outside the cone, minimize (n - q)^2 + (mu * n - |t|)^2
            // on the allowed normal load interval. All loads are in N*s.
            const double load = length > friction * unbounded
                ? (unbounded + friction * length) / coneScale : unbounded;
            const bool freeNormal = indices[0] != width;
            const bool interiorNormal = freeNormal && load > equations.lower[normal] &&
                                        load < equations.upper[normal];
            if (freeNormal) {
                candidate[normal] = std::clamp(load, equations.lower[normal], equations.upper[normal]);
                if (!interiorNormal) {
                    removeDirection(indices, {1, 0, 0}, 1);
                }
            }
            const double radius = friction * candidate[normal];
            if (length > radius) {
                const double u = candidate[first] / length;
                const double v = candidate[second] / length;
                candidate[first] = radius * u;
                candidate[second] = radius * v;
                // Radial loss and the derivative transverse to the slip
                // direction. With a free normal, radial and normal move together.
                if (interiorNormal) {
                    removeDirection(indices, {-friction, u, v}, 1 / coneScale);
                } else {
                    removeDirection(indices, {0, u, v}, 1);
                }
                removeDirection(indices, {0, -v, u}, 1 - radius / length);
            } else if (radius == 0) {
                removeDirection(indices, {0, 1, 0}, 1);
                removeDirection(indices, {0, 0, 1}, 1);
            }
        }
        ++used;
        double error = 0;
        const bool valid = acceptTrial(equations, candidate, accepted, error);
        if (trace) {
            std::fprintf(stderr, "sticking bounded projection used=%d residual=%.15g accepted=%d\n",
                         used, error, int(valid));
        }
        if (valid) {
            return true;
        }
        if (requireProgress && !(error < previousError)) {
            return false;
        }
        previousError = error;
        if (used == remaining) {
            break;
        }
        for (std::size_t column = 0; column < width; ++column) {
            const auto row = columns[column];
            difference[column] = fitted[row] - candidate[row];
        }
        std::vector<double> rhs(rank);
        for (std::size_t axis = 0; axis < rank; ++axis) {
            rhs[axis] = std::inner_product(basis[axis].begin(), basis[axis].end(), difference.begin(), 0.0);
            for (std::size_t other = 0; other < axis; ++other) {
                jacobian[other * rank + axis] = jacobian[axis * rank + other];
            }
        }
        std::vector<double> increment;
        if (!articulation::solveDenseLinear(std::move(jacobian), std::move(rhs), increment)) {
            return false;
        }
        for (std::size_t axis = 0; axis < rank; ++axis) {
            multiplier[axis] += increment[axis];
        }
    }
    return false;
}

// In the all-sticking fit, each free column is one impulse. Redistribute the
// loads in the null space of the fitted velocity equations, keeping every
// fixed impulse in place. The original validator still checks all rows.
inline bool redistributeStickingLoads(const Solve& equations, const std::vector<std::size_t>& columns,
                                      const std::vector<bool>& tangent, const std::vector<std::vector<double>>& basis,
                                      const std::vector<double>& fitted, std::vector<double>& accepted,
                                      int remaining, int& used, bool trace, std::optional<double> priorError,
                                      bool preferBoundedProjection) {
    auto trial = fitted;
    const auto width = columns.size();
    std::vector<std::size_t> columnOfRow(trial.size(), width);
    for (std::size_t column = 0; column < width; ++column) {
        columnOfRow[columns[column]] = column;
    }
    if (preferBoundedProjection) {
        return fitStickingLoadBounds(equations, columns, columnOfRow, tangent, basis, fitted, accepted,
                                     remaining, used, trace, priorError.has_value());
    }
    double previousViolation = std::numeric_limits<double>::infinity();
    while (used < remaining) {
        std::vector<std::vector<double>> gradients;
        std::vector<double> targets;
        double largestViolation = 0;
        const auto addViolation = [&](double violation) -> std::vector<double>& {
            largestViolation = std::max(largestViolation, violation);
            targets.push_back(-violation);
            return gradients.emplace_back(width, 0.0);
        };
        for (std::size_t column = 0; column < width; ++column) {
            const auto row = columns[column];
            if (tangent[row]) {
                continue;
            }
            if (trial[row] < equations.lower[row]) {
                addViolation(equations.lower[row] - trial[row])[column] = -1;
            } else if (trial[row] > equations.upper[row]) {
                addViolation(trial[row] - equations.upper[row])[column] = 1;
            }
        }
        for (const auto& disk : equations.disks) {
            const auto first = columnOfRow[disk.first];
            const auto second = columnOfRow[disk.second];
            const auto normal = columnOfRow[disk.normal];
            const double length = std::hypot(trial[disk.first], trial[disk.second]);
            const double violation = length - disk.friction * trial[disk.normal];
            if (!(violation > 0)) {
                continue;
            }
            auto& gradient = addViolation(violation);
            if (length > 0) {
                gradient[first] = trial[disk.first] / length;
                gradient[second] = trial[disk.second] / length;
            }
            if (normal < width) {
                gradient[normal] = -disk.friction;
            }
        }
        if (gradients.empty()) {
            return false;
        }
        if (!(largestViolation < previousViolation)) {
            return fitStickingLoadBounds(equations, columns, columnOfRow, tangent, basis, fitted, accepted,
                                         remaining, used, trace, priorError.has_value());
        }
        previousViolation = largestViolation;
        double largestNormSquared = 0;
        for (auto& gradient : gradients) {
            for (const auto& direction : basis) {
                const double component = std::inner_product(direction.begin(), direction.end(), gradient.begin(), 0.0);
                for (std::size_t column = 0; column < width; ++column) {
                    gradient[column] -= component * direction[column];
                }
            }
            const double normSquared = std::inner_product(gradient.begin(), gradient.end(), gradient.begin(), 0.0);
            largestNormSquared = std::max(largestNormSquared, normSquared);
        }
        std::vector<std::vector<double>> correctionBasis;
        std::vector<double> correction;
        const double threshold = largestNormSquared * std::numeric_limits<double>::epsilon();
        if (!articulation_contact::fitStickingAffineSpace(gradients, targets, width, correctionBasis, correction,
                                                          threshold) || correctionBasis.empty()) {
            return false;
        }
        for (std::size_t column = 0; column < width; ++column) {
            for (std::size_t axis = 0; axis < correctionBasis.size(); ++axis) {
                trial[columns[column]] += correctionBasis[axis][column] * correction[axis];
            }
        }
        ++used;
        double error = 0;
        const bool valid = acceptTrial(equations, trial, accepted, error);
        if (trace) {
            std::fprintf(stderr, "sticking redistribution used=%d violations=%zu largest_Ns=%.15g residual=%.15g accepted=%d\n",
                         used, gradients.size(), largestViolation, error, int(valid));
        }
        if (valid) {
            return true;
        }
        if (priorError) {
            if (!(error < *priorError)) {
                return false;
            }
            priorError = error;
        }
    }
    return false;
}

// requireConsistentDirection (Codex review 0470, Cage 0471): no evaluation when a disk would slide along the seed's slip
// although the seed's tangential impulse aids that slip (impulseAidsSlip) and its tangential projection still stays
// inside the disk; such a seed does not yet identify the sliding direction (328 rows/64 disks, 299 rows/71 disks).
inline bool fitMixedLoads(const Solve& equations, const std::vector<double>& seed, std::vector<double>& accepted,
                          int remaining, int& used, bool trace, MixedSeed required = MixedSeed::any,
                          bool stopWhenNotDecreasing = false, bool blocked = false,
                          bool requireConsistentStart = false, bool requireConsistentDirection = false) {
    constexpr double velocityTolerance = 1e-8;
    used = 0;
    const auto count = seed.size();
    const auto& disks = equations.disks;
    std::vector<bool> tangent(count, false);
    std::vector<long> diskOfNormal(count, -1);
    for (std::size_t index = 0; index < disks.size(); ++index) {
        tangent[disks[index].first] = true;
        tangent[disks[index].second] = true;
        diskOfNormal[disks[index].normal] = long(index);
    }
    // Initial set from the seed.
    std::vector<int> bound(count, 0);
    std::vector<DiskState> state(disks.size(), DiskState::sticking);
    std::vector<double> first(disks.size(), 0.0);
    std::vector<double> second(disks.size(), 0.0);
    auto x = seed;
    const auto seedSpeed = equations.speeds(seed);
    // Release speed (m/s): the 1e-8 m/s tolerance plus the summed tangential slip of all disks at the seed. It is this
    // trial's row-selection scale only; a row's actual normal-speed error depends on the cross responses and normal
    // loads together (Codex review 0379). Selecting by the sign of a row's speed alone would release rows that still
    // carry load (206 rows: 21 rows, Codex review 0376).
    const bool predictRelease = required == MixedSeed::projectedStickingWithRelease;
    double releaseSpeed = velocityTolerance;
    if (predictRelease) {
        for (const auto& disk : disks) {
            releaseSpeed += std::hypot(seedSpeed[disk.first], seedSpeed[disk.second]);
        }
    }
    {
        for (std::size_t row = 0; row < count; ++row) {
            if (tangent[row]) {
                continue;
            }
            const auto diagonal = equations.matrix[row * count + row];
            if (!(diagonal > 0)) {
                return false;
            }
            const double projected = seed[row] - seedSpeed[row] / diagonal;
            const bool release = predictRelease && diskOfNormal[row] < 0 && equations.lower[row] == 0 &&
                                 seedSpeed[row] > releaseSpeed;
            if (projected <= equations.lower[row] || release) {
                bound[row] = -1;
            } else if (projected >= equations.upper[row]) {
                bound[row] = 1;
            }
        }
        for (std::size_t index = 0; index < disks.size(); ++index) {
            const auto& disk = disks[index];
            const double slip = std::hypot(seedSpeed[disk.first], seedSpeed[disk.second]);
            if (bound[disk.normal] == -1 && equations.lower[disk.normal] == 0) {
                state[index] = DiskState::unloaded;
            } else if (slip > velocityTolerance && disk.friction > 0) {
                state[index] = DiskState::sliding;
                first[index] = seedSpeed[disk.first] / slip;
                second[index] = seedSpeed[disk.second] / slip;
                if (requireConsistentDirection && impulseAidsSlip(disk, seed, seedSpeed, velocityTolerance) &&
                    tangentialProjectionInside(equations, disk, seed, seedSpeed)) {
                    return false;
                }
            }
        }
    }
    // A retry after the all-sliding fit needs a new contact branch. A probe
    // that still selects sliding for every disk does not spend an update.
    if (required == MixedSeed::sticking &&
        std::none_of(state.begin(), state.end(), [](DiskState contact) { return contact == DiskState::sticking; })) {
        return false;
    }
    const auto sliding = [](DiskState contact) {
            return contact == DiskState::sliding;
    };
    if (required == MixedSeed::singleSliding &&
        (std::count_if(state.begin(), state.end(), sliding) != 1 ||
         std::none_of(state.begin(), state.end(), [](DiskState contact) {
             return contact == DiskState::sticking;
         }))) {
        return false;
    }
    const bool allSlidingRetry = required == MixedSeed::nonSliding &&
                                 std::all_of(state.begin(), state.end(), sliding);
    const bool fittedSticking = required == MixedSeed::fittedSticking;
    const bool requireStickingProgress = required == MixedSeed::projectedStickingWithProgress;
    const bool checkDiskProjections = required == MixedSeed::projectedSticking || requireStickingProgress;
    bool projectedSticking = allSlidingRetry || checkDiskProjections || fittedSticking || predictRelease;
    if (projectedSticking) {
        if (allSlidingRetry && !blocked) {
            return false;
        }
        if ((checkDiskProjections || fittedSticking || predictRelease) &&
            (std::none_of(state.begin(), state.end(), sliding) ||
             std::any_of(state.begin(), state.end(), [](DiskState contact) {
                 return contact == DiskState::unloaded;
             }))) {
            return false;
        }
        // The residual's unconstrained tangential step selects sticking if
        // it stays inside the current load disk despite a nonzero slip.
        if (!fittedSticking && !tangentialProjectionsInside(equations, seed, seedSpeed)) {
            return false;
        }
        std::fill(state.begin(), state.end(), DiskState::sticking);
    }
    double previousMixedError = std::numeric_limits<double>::infinity();
    // `used` counts every evaluated candidate, including bounded corrections within one set.
    for (int evaluation = 1; used < remaining; ++evaluation) {
        // The set's fixed values at the current candidate.
        auto trial = x;
        for (std::size_t row = 0; row < count; ++row) {
            if (bound[row] != 0) {
                trial[row] = bound[row] < 0 ? equations.lower[row] : equations.upper[row];
            }
        }
        const auto applyTangents = [&](std::vector<double>& loads) {
            for (std::size_t index = 0; index < disks.size(); ++index) {
                const auto& disk = disks[index];
                if (state[index] == DiskState::unloaded) {
                    loads[disk.first] = 0;
                    loads[disk.second] = 0;
                } else if (state[index] == DiskState::sliding) {
                    loads[disk.first] = -disk.friction * first[index] * loads[disk.normal];
                    loads[disk.second] = -disk.friction * second[index] * loads[disk.normal];
                }
            }
        };
        applyTangents(trial);
        // Unknown columns: free scalar rows, then both tangents of every sticking disk.
        std::vector<std::size_t> columns;
        for (std::size_t row = 0; row < count; ++row) {
            if (!tangent[row] && bound[row] == 0) {
                columns.push_back(row);
            }
        }
        for (std::size_t index = 0; index < disks.size(); ++index) {
            if (state[index] == DiskState::sticking) {
                columns.push_back(disks[index].first);
                columns.push_back(disks[index].second);
            }
        }
        if (columns.empty()) {
            return false;
        }
        const auto trialSpeed = equations.speeds(trial);
        // Speed of `row` per unit impulse on `column`, including a sliding disk's tangents behind its normal.
        const auto response = [&](std::size_t row, std::size_t column) {
            const double* coefficients = equations.matrix.data() + row * count;
            const long index = diskOfNormal[column];
            if (index < 0 || state[std::size_t(index)] != DiskState::sliding) {
                return coefficients[column];
            }
            const auto& disk = disks[std::size_t(index)];
            const double tangential = first[std::size_t(index)] * coefficients[disk.first] +
                                      second[std::size_t(index)] * coefficients[disk.second];
            return coefficients[column] - disk.friction * tangential;
        };
        std::vector<std::vector<double>> rows;
        std::vector<double> targets;
        // Each free scalar or sticking tangent has a row, and each sliding disk adds a transverse row.
        const auto maximumRows = columns.size() + disks.size();
        rows.reserve(maximumRows);
        targets.reserve(maximumRows);
        const auto addRow = [&](std::size_t row) {
            auto& coefficients = rows.emplace_back();
            coefficients.reserve(columns.size());
            for (const auto column : columns) {
                coefficients.push_back(response(row, column));
            }
            targets.push_back(-trialSpeed[row]);
        };
        for (std::size_t row = 0; row < count; ++row) {
            if (!tangent[row] && bound[row] == 0) {
                addRow(row);
            }
        }
        for (std::size_t index = 0; index < disks.size(); ++index) {
            const auto& disk = disks[index];
            if (state[index] == DiskState::sticking) {
                addRow(disk.first);
                addRow(disk.second);
            } else if (state[index] == DiskState::sliding) {
                auto& coefficients = rows.emplace_back();
                coefficients.reserve(columns.size());
                for (const auto column : columns) {
                    coefficients.push_back(second[index] * response(disk.first, column) -
                                           first[index] * response(disk.second, column));
                }
                targets.push_back(-second[index] * trialSpeed[disk.first] + first[index] * trialSpeed[disk.second]);
            }
        }
        double largestNormSquared = 0;
        for (const auto& row : rows) {
            largestNormSquared = std::max(largestNormSquared, std::inner_product(row.begin(), row.end(), row.begin(), 0.0));
        }
        if (!(largestNormSquared > 0) || !std::isfinite(largestNormSquared)) {
            return false;
        }
        std::vector<std::vector<double>> basis;
        std::vector<double> coordinates;
        const double threshold = largestNormSquared * std::numeric_limits<double>::epsilon();
        if (!articulation_contact::fitStickingAffineSpace(rows, targets, columns.size(), basis, coordinates,
                                                          threshold)) {
            return false;
        }
        if (requireConsistentStart && evaluation == 1) {
            std::vector<double> change(columns.size(), 0.0);
            for (std::size_t axis = 0; axis < basis.size(); ++axis) {
                for (std::size_t column = 0; column < columns.size(); ++column) {
                    change[column] += basis[axis][column] * coordinates[axis];
                }
            }
            const double gate2 = rows.size() * velocityTolerance * velocityTolerance;
            double defect2 = 0;
            for (std::size_t row = 0; row < rows.size(); ++row) {
                const double defect = std::inner_product(rows[row].begin(), rows[row].end(), change.begin(),
                                                         -targets[row]);
                defect2 += defect * defect;
            }
            if (!(defect2 <= gate2)) {
                ++used;
                if (trace) {
                    std::fprintf(stderr, "mixed affine branch inconsistent error=%.12g\n", std::sqrt(defect2));
                }
                return false;
            }
        }
        // Candidate: the fit's increment, free scalar impulses clipped to their bounds.
        auto candidate = trial;
        std::vector<int> left(count, 0);
        for (std::size_t column = 0; column < columns.size(); ++column) {
            double value = trial[columns[column]];
            for (std::size_t axis = 0; axis < basis.size(); ++axis) {
                value += basis[axis][column] * coordinates[axis];
            }
            const auto row = columns[column];
            if (!projectedSticking && !tangent[row]) {
                left[row] = value < equations.lower[row] ? -1 : value > equations.upper[row] ? 1 : 0;
                value = std::clamp(value, equations.lower[row], equations.upper[row]);
            }
            candidate[row] = value;
        }
        applyTangents(candidate);
        ++used;
        double error = 0;
        const bool valid = acceptTrial(equations, candidate, accepted, error);
        if (trace) {
            std::size_t sliding = 0;
            std::size_t sticking = 0;
            for (const auto value : state) {
                sliding += value == DiskState::sliding ? 1 : 0;
                sticking += value == DiskState::sticking ? 1 : 0;
            }
            std::fprintf(stderr, "mixed evaluation=%d columns=%zu rank=%zu sliding=%zu sticking=%zu residual=%.15g accepted=%d\n",
                         evaluation, columns.size(), basis.size(), sliding, sticking, error, valid);
        }
        if (valid) {
            return true;
        }
        if (projectedSticking) {
            // Redistribution preserves the fitted velocity response. Only try
            // it once the free rows and the signs at fixed bounds satisfy the
            // original velocity tolerance on the all-sticking branch.
            const auto fittedSpeed = equations.speeds(candidate);
            bool unresolvedTangent = false;
            for (std::size_t row = 0; row < count; ++row) {
                const double speed = fittedSpeed[row];
                const double violation = bound[row] == 0 ? std::abs(speed) : bound[row] * speed;
                if (!std::isfinite(speed)) {
                    return false;
                }
                if (violation > velocityTolerance) {
                    if (!allSlidingRetry || !tangent[row]) {
                        return false;
                    }
                    unresolvedTangent = true;
                }
            }
            if (unresolvedTangent) {
                // The sticking fit meets the scalar conditions but cannot
                // stop the tangents in its retained response space. Retry
                // from the original slip directions in the remaining budget.
                std::fill(state.begin(), state.end(), DiskState::sliding);
                projectedSticking = false;
                if (trace) {
                    std::fprintf(stderr, "reselect sliding after unresolved sticking used=%d\n", used);
                }
                continue;
            }
        }
        if (projectedSticking) {
            return redistributeStickingLoads(equations, columns, tangent, basis, candidate, accepted,
                                              remaining, used, trace,
                                              requireStickingProgress ? std::optional(error) : std::nullopt,
                                              fittedSticking);
        }
        // Bounded correction within this set (isolated candidate, Cage 0298; 230 rows/10 disks): when the fit left
        // free scalar bounds, the clipped candidate's speeds are not those of the set, and reselecting from them
        // leaves a feasible branch. As in fitBoxLoads, hold the clipped columns at their bounds and take Newton
        // steps on B (x - trial) = c over the unclipped columns; each corrected candidate is one evaluation, and the
        // correction stops when nothing is clipped or the original residual stops decreasing.
        {
            const auto rank = basis.size();
            std::vector<double> dual = coordinates;
            double correctedError = error;
            while (used < remaining && rank > 0 &&
                   std::any_of(left.begin(), left.end(), [](int side) { return side != 0; })) {
                std::vector<double> rhs = coordinates;
                std::vector<double> gram(rank * rank, 0.0);
                for (std::size_t axis = 0; axis < rank; ++axis) {
                    for (std::size_t column = 0; column < columns.size(); ++column) {
                        const auto row = columns[column];
                        rhs[axis] -= basis[axis][column] * (candidate[row] - trial[row]);
                        const bool interior = tangent[row] || left[row] == 0;
                        if (interior) {
                            for (std::size_t other = 0; other <= axis; ++other) {
                                gram[axis * rank + other] += basis[axis][column] * basis[other][column];
                            }
                        }
                    }
                }
                for (std::size_t axis = 0; axis < rank; ++axis) {
                    for (std::size_t other = 0; other < axis; ++other) {
                        gram[other * rank + axis] = gram[axis * rank + other];
                    }
                }
                std::vector<double> increment;
                if (!articulation::solveDenseLinear(std::move(gram), std::move(rhs), increment)) {
                    break;
                }
                for (std::size_t axis = 0; axis < rank; ++axis) {
                    dual[axis] += increment[axis];
                }
                // The corrected candidate and its own clipping record; both are adopted only together with an
                // improved residual (Codex review 0300), so reselection never mixes two candidates.
                auto corrected = trial;
                std::vector<int> correctedLeft(count, 0);
                for (std::size_t column = 0; column < columns.size(); ++column) {
                    const auto row = columns[column];
                    double value = trial[row];
                    for (std::size_t axis = 0; axis < rank; ++axis) {
                        value += basis[axis][column] * dual[axis];
                    }
                    if (!tangent[row]) {
                        correctedLeft[row] = value < equations.lower[row] ? -1 : value > equations.upper[row] ? 1 : 0;
                        value = std::clamp(value, equations.lower[row], equations.upper[row]);
                    }
                    corrected[row] = value;
                }
                applyTangents(corrected);
                ++used;
                double nextError = 0;
                const bool correctedValid = acceptTrial(equations, corrected, accepted, nextError);
                if (trace) {
                    std::fprintf(stderr, "mixed bounded correction used=%d residual=%.15g accepted=%d sameClipping=%d\n",
                                 used, nextError, int(correctedValid), int(correctedLeft == left));
                }
                if (correctedValid) {
                    return true;
                }
                if (!(nextError < correctedError)) {
                    break;
                }
                // Stop when the correction kept the clipping set (Codex review 0312): with the clipped columns F fixed, the
                // affine residual's derivative in the dual variables is the constant Gram matrix B_F B_F^T, so one Newton
                // step already solves that linear segment, and another step on the same set would only re-solve it in
                // floating point (289 rows/47 disks: four further steps at 1.4396e-3 m/s spent the budget). The original
                // full-equation validation still decides acceptance.
                const bool fixedPoint = correctedLeft == left;
                correctedError = nextError;
                candidate = std::move(corrected);
                left = std::move(correctedLeft);
                error = nextError;
                if (fixedPoint) {
                    break;
                }
            }
        }
        // Optional stop rule of the bounded fit (isolated candidate, Cage 0291): a further evaluation only while the
        // original residual keeps decreasing (230 rows/9 disks: 2.1e-3 then 8.2e-9 m/s after one reselection).
        if (stopWhenNotDecreasing && !(error < previousMixedError)) {
            break;
        }
        previousMixedError = error;
        // Reselection from the evaluated candidate.
        const auto speed = equations.speeds(candidate);
        bool changed = false;
        for (std::size_t row = 0; row < count; ++row) {
            if (tangent[row]) {
                continue;
            }
            if (bound[row] == 0 && left[row] != 0) {
                bound[row] = left[row];
                changed = true;
            } else if (bound[row] < 0 && speed[row] < -velocityTolerance) {
                bound[row] = 0;
                changed = true;
            } else if (bound[row] > 0 && speed[row] > velocityTolerance) {
                bound[row] = 0;
                changed = true;
            }
        }
        for (std::size_t index = 0; index < disks.size(); ++index) {
            const auto& disk = disks[index];
            const bool zeroNormal = bound[disk.normal] < 0 && equations.lower[disk.normal] == 0;
            const double slip = std::hypot(speed[disk.first], speed[disk.second]);
            DiskState next = state[index];
            if (zeroNormal) {
                next = DiskState::unloaded;
            } else if (state[index] == DiskState::unloaded) {
                next = slip > velocityTolerance && disk.friction > 0 ? DiskState::sliding : DiskState::sticking;
                if (next == DiskState::sliding) {
                    first[index] = speed[disk.first] / slip;
                    second[index] = speed[disk.second] / slip;
                }
            } else if (state[index] == DiskState::sticking) {
                const double impulse = std::hypot(candidate[disk.first], candidate[disk.second]);
                const double radius = disk.friction * std::max(0.0, candidate[disk.normal]);
                if (impulse > radius && impulse > 0) {
                    next = DiskState::sliding;
                    first[index] = -candidate[disk.first] / impulse;
                    second[index] = -candidate[disk.second] / impulse;
                }
            } else {
                const double along = first[index] * speed[disk.first] + second[index] * speed[disk.second];
                if (!(along > velocityTolerance)) {
                    next = DiskState::sticking;
                }
            }
            if (next != state[index]) {
                state[index] = next;
                changed = true;
            }
        }
        x = candidate;
        if (!changed) {
            break;
        }
    }
    return false;
}

// Recheck for sticking when a bounded fit along slip increases the
// residual after crossing an independent scalar bound.
inline bool fitBoxOrStickingLoads(const Solve& equations, const std::vector<double>& seed,
                                  std::vector<double>& accepted, int remaining, int& used, bool trace) {
    bool reconsiderSticking = false;
    if (fitBoxLoads(equations, seed, accepted, remaining, used, trace, SlidingDirection::velocity,
                    false, &reconsiderSticking)) {
        return true;
    }
    if (!reconsiderSticking || used == remaining) {
        return false;
    }
    int stickingUpdates = 0;
    const bool solved = fitMixedLoads(equations, seed, accepted, remaining - used, stickingUpdates,
                                     trace, MixedSeed::fittedSticking);
    used += stickingUpdates;
    return solved;
}

} // namespace articulation_cone::interior
