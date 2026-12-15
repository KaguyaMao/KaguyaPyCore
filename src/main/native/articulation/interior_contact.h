#pragma once

#include "interior_contact_loads.h"

// Mehrotra predictor-corrector for mixed scalar bounds and Coulomb contact.
// Each update shares one factorization between its predictor and corrector.
// The contact cones use (friction * normal impulse, tangent impulse, tangent
// impulse), with the de Saxce correction for normal speed. Impulses use N*s
// and velocities use m/s. Only loads accepted by the original contact
// validator leave this solver.

namespace articulation_cone::interior {

// `allowRestart`: permit one cold restart after a blocked first correction (see below); the restart itself
// runs with it off, so a solve restarts at most once.
inline bool solve(Solve& equations, std::vector<double>& impulse, int budget, int& used, bool trace = false,
                  bool allowRestart = true, const std::vector<double>& beforeSweep = {}) {
    Iterate state;
    used = 0;
    if (!equations.initialize(impulse, state)) {
        return false;
    }
    constexpr double fractionToBoundary = 0.995;
    constexpr double boundaryMargin = 1 - fractionToBoundary;
    constexpr double residualTolerance = 1e-8;
    bool encounteredRankDeficiency = false;
    bool attemptedBoundaryProjection = false;
    bool previousFullStep = false;
    // Sliding finish: the previous correction was blocked at the boundary margin; tried once per solve.
    bool previousLimitedStep = false;
    bool attemptedSliding = false;
    // Bounded sliding loads: the previous primal step was a full step; tried once per solve. The residual
    // history tells whether the interior's convergence is slowing down (see the trigger below).
    bool previousPrimalFull = false;
    bool attemptedBoxLoads = false;
    bool attemptedMixedLoads = false;
    bool attemptedStickingFit = false;
    // Unloading-row trigger (isolated candidate, Codex review 0290): the dominant row and the diagonal projections
    // x_i - v_i / A_ii of the last two corrections, with the last correction's impulses and speeds.
    bool attemptedUnloadingFit = false;
    // Rows of friction disks are not independent scalar rows. Per independent row, whether the last correction's
    // diagonal projection x_i - v_i / A_ii was above zero; and whether the last correction's dominant row had just
    // reached its zero lower bound while carrying load and separating (Codex review 0292: only these are kept).
    std::vector<bool> diskRow(equations.count, false);
    for (const auto& disk : equations.disks) {
        diskRow[disk.normal] = true;
        diskRow[disk.first] = true;
        diskRow[disk.second] = true;
    }
    std::vector<bool> projectedAboveZero;
    std::size_t previousWorstRow = std::size_t(-1);
    bool previousWorstUnloading = false;
    bool attemptedImpulseFit = false;
    // Mixed fit after a residual rise near acceptance (Cage 0453): used up only by an evaluation.
    bool attemptedNearGrowthFit = false;
    // Tangential plateau fit (Cage 0410, Codex review 0411): tried once per solve, with its own flag; and whether the
    // plateau held after the last correction that checked it.
    bool attemptedPlateauFit = false;
    bool previousPlateau = false;
    bool previousScalarAccepted = false;
    bool attemptedStalledPredictor = false;
    bool attemptedUncenteredCorrection = false;
    bool attemptedStalledLoadFit = false;
    bool previousCorrectionConeLimited = false;
    double lastResidual = std::numeric_limits<double>::infinity();
    double lastReduction = std::numeric_limits<double>::infinity();
    const auto acceptImpulse = [&](std::vector<double> candidate) {
        if (!articulation_cone::validate(equations.matrix, equations.target, equations.lower, equations.upper,
                                         equations.disks, candidate)) {
            return false;
        }
        impulse = std::move(candidate);
        return true;
    };
    const std::size_t noCone = equations.disks.size();
    std::size_t previousDualCone = noCone;
    std::size_t recenterBeforeNextStep = noCone;
    bool recentered = false;
    int advances = 0;
    // The original residual already computes row speeds for the next linearization.
    std::vector<double> rowSpeeds;
    std::vector<double> scalarOffDiagonalScales;
    Linearization system;
    articulation::DenseLinearFactorization factor;
    const auto buildLinearization = [&] {
        equations.differentiate(state, rowSpeeds, diskRow, scalarOffDiagonalScales, system);
    };
    for (used = 1; used <= budget; ++used) {
        if (recenterBeforeNextStep != noCone) {
            const auto& cone = equations.contacts[recenterBeforeNextStep];
            auto& slack = state.coneSlack[recenterBeforeNextStep];
            const auto cap = centeredTangentShare * slack[0];
            const auto radius = std::hypot(slack[1], slack[2]);
            if (radius > cap) {
                const auto scale = cap / radius;
                state.impulse[cone.row[1]] *= scale;
                state.impulse[cone.row[2]] *= scale;
                slack[1] = state.impulse[cone.row[1]];
                slack[2] = state.impulse[cone.row[2]];
                recentered = true;
                rowSpeeds.clear();
                if (trace) {
                    std::fprintf(stderr, "recenter limiting cone=%zu before update=%d\n",
                                 recenterBeforeNextStep, used);
                }
            }
            recenterBeforeNextStep = noCone;
        }
        factor.reuseMatrixStorage(system.coefficients);
        buildLinearization();
        Iterate affine;
        Iterate corrected;
        if (!equations.direction(state, system, 0, nullptr, factor, affine,
                                 encounteredRankDeficiency, buildLinearization, used < budget)) {
            return used == budget && encounteredRankDeficiency && finishSeparatingContacts(equations, state, impulse);
        }
        rowSpeeds.clear();
        const double gap = gapAt(state, affine, 0, 0);
        StepLimit affinePrimalLimit = StepLimit::full;
        const double primalStep = limitStep(state.scalarSlack, state.coneSlack, affine.scalarSlack, affine.coneSlack,
                                            &affinePrimalLimit);
        const double dualStep = limitStep(state.scalarDual, state.coneDual, affine.scalarDual, affine.coneDual);
        const double ratio = std::clamp(gapAt(state, affine, primalStep, dualStep) / gap, 0.0, 1.0);
        if (!equations.direction(state, system, gap * ratio * ratio * ratio,
                                 &affine, factor, corrected, encounteredRankDeficiency, buildLinearization)) {
            return false;
        }
        std::size_t primalBlock = 0;
        std::size_t dualBlock = 0;
        StepLimit primalLimit = StepLimit::full;
        double p = limitStep(state.scalarSlack, state.coneSlack, corrected.scalarSlack, corrected.coneSlack,
                             &primalLimit, &primalBlock);
        StepLimit dualLimit = StepLimit::full;
        double d = limitStep(state.scalarDual, state.coneDual, corrected.scalarDual, corrected.coneDual,
                             &dualLimit, &dualBlock);
        // Warm impulses can lie well inside their box even when velocity
        // calls for a larger multiplier at one end. If the first predictor
        // barely reduces complementarity and its corrector is blocked by
        // mismatched box multipliers, rebalance the private start once.
        // This consumes one update and preserves the caller's warm impulses.
        if (used == 1 && used < budget && ratio >= fractionToBoundary &&
            std::max(p, d) <= boundaryMargin && p < primalStep && d < dualStep &&
            primalLimit == StepLimit::scalar && dualLimit == StepLimit::scalar) {
            const double unbounded = std::numeric_limits<double>::max();
            const auto boxRow = [&](std::size_t row) {
                return !diskRow[row] && equations.lower[row] > -unbounded && equations.upper[row] < unbounded;
            };
            const auto& primalBound = equations.bounds[primalBlock];
            const auto& dualBound = equations.bounds[dualBlock];
            if (boxRow(primalBound.row) && boxRow(dualBound.row) &&
                -primalBound.sign * system.defect[primalBound.row] > state.scalarDual[primalBlock] &&
                dualBound.sign * system.defect[dualBound.row] > state.scalarDual[dualBlock]) {
                for (std::size_t index = 0; index < equations.bounds.size(); ++index) {
                    const auto& bound = equations.bounds[index];
                    if (boxRow(bound.row)) {
                        state.scalarDual[index] += std::max(0.0, bound.sign * system.defect[bound.row]);
                    }
                }
                if (trace) {
                    std::fprintf(stderr, "balanced box duals after update=%d primal=%zu dual=%zu\n",
                                 used, primalBound.row, dualBound.row);
                }
                continue;
            }
        }
        // A nearly flat warm predictor can yield a full quadratic correction whose
        // joint feasible range shrinks by the boundary margin on both sides, in
        // aggregate. Re-evaluate the cross term from the feasible predictor step.
        // This reuses the factorization and spends one of the original updates.
        const bool nearlyFlatWarmPredictor = used == 1 && ratio >= fractionToBoundary &&
                                             p < primalStep && d < dualStep &&
                                             (p / primalStep) * (d / dualStep) <= boundaryMargin * boundaryMargin;
        // Only reconsider a stalled correction when its cross term exceeds
        // the complementarity of the cone that limits both steps.
        const bool nearAcceptance = lastResidual * boundaryMargin <= residualTolerance;
        const bool stalledPredictor =
            !attemptedStalledPredictor && primalLimit == StepLimit::cone && dualLimit == StepLimit::cone &&
            primalBlock == dualBlock && std::max(p, d) <= boundaryMargin &&
            std::min(primalStep, dualStep) > boundaryMargin &&
            dominatesComplementarity(state, affine, primalBlock);
        // Near the original velocity gate, the already computed predictor
        // can move away from a stalled corrector. Compare complementarity at
        // the actual feasible steps, including their fraction to the boundary.
        // If a tangent projects past its disk, keep the sliding finish's
        // existing path and update budget. Where none does, the predictor
        // must expose a different friction branch to justify the switch.
        bool useAffineAfterStall = false;
        if (nearAcceptance && stalledPredictor &&
            gapAt(state, affine, fractionToBoundary * primalStep, fractionToBoundary * dualStep) <
                gapAt(state, corrected, fractionToBoundary * p, fractionToBoundary * d) &&
            tangentialProjectionsInside(equations, state.impulse, equations.speeds(state.impulse))) {
            auto prediction = state.impulse;
            advanceImpulse(prediction, affine.impulse, fractionToBoundary * primalStep);
            useAffineAfterStall = !tangentialProjectionsInside(equations, prediction, equations.speeds(prediction));
        }

        // When a nearly converged correction is cut on both sides by one cone,
        // keep the predictor if it advances both sides further, lowers both
        // merits, and neither trial leaves its projected friction disks.
        if (!useAffineAfterStall && !attemptedStalledPredictor && nearAcceptance && previousPrimalFull &&
            primalLimit == StepLimit::cone && dualLimit == StepLimit::cone && primalBlock == dualBlock &&
            p < primalStep && d < dualStep &&
            gapAt(state, affine, fractionToBoundary * primalStep, fractionToBoundary * dualStep) <
                gapAt(state, corrected, fractionToBoundary * p, fractionToBoundary * d)) {
            const auto evaluateStickingTrial = [&](const Iterate& direction, double step) {
                auto trial = state.impulse;
                advanceImpulse(trial, direction.impulse, fractionToBoundary * step);
                std::vector<double> speed;
                const double error = articulation_cone::residual(
                    equations.matrix, equations.target, equations.lower, equations.upper, equations.disks,
                    trial, nullptr, &speed);
                return tangentialProjectionsInside(equations, trial, speed)
                    ? error : std::numeric_limits<double>::infinity();
            };
            const double correctionError = evaluateStickingTrial(corrected, p);
            if (std::isfinite(correctionError)) {
                const double predictorError = evaluateStickingTrial(affine, primalStep);
                useAffineAfterStall = predictorError < std::min(lastResidual, correctionError);
            }
        }

        // A corrector can replace the scalar limit on the predictor with a
        // second cone limit. Compare feasible movement and merit on the same
        // sliding branches before favoring the predictor over that correction.
        if (!useAffineAfterStall && !attemptedStalledPredictor && std::isfinite(lastResidual) &&
            affinePrimalLimit == StepLimit::scalar && primalLimit == StepLimit::cone &&
            dualLimit == StepLimit::cone && primalBlock != dualBlock &&
            p < primalStep && p + d < primalStep + dualStep &&
            gapAt(state, affine, fractionToBoundary * primalStep, fractionToBoundary * dualStep) <
                gapAt(state, corrected, fractionToBoundary * p, fractionToBoundary * d)) {
            const auto merit = [&](const Iterate& direction, double step, std::vector<double>& trial,
                                   std::vector<double>& speed) {
                trial = state.impulse;
                advanceImpulse(trial, direction.impulse, fractionToBoundary * step);
                return articulation_cone::residual(equations.matrix, equations.target, equations.lower,
                                                   equations.upper, equations.disks, trial, nullptr, &speed);
            };
            std::vector<double> prediction, predictionSpeed, correction, correctionSpeed;
            const double predictedError = merit(affine, primalStep, prediction, predictionSpeed);
            if (predictedError < lastResidual &&
                predictedError < merit(corrected, p, correction, correctionSpeed)) {
                const auto staysSliding = [&](std::size_t block) {
                    const auto& disk = equations.disks[block];
                    return !tangentialProjectionInside(equations, disk, prediction, predictionSpeed) &&
                           !tangentialProjectionInside(equations, disk, correction, correctionSpeed);
                };
                useAffineAfterStall = staysSliding(primalBlock) && staysSliding(dualBlock);
            }
        }
        if (useAffineAfterStall) {
            attemptedStalledPredictor = true;
            corrected = affine;
            p = limitStep(state.scalarSlack, state.coneSlack, corrected.scalarSlack, corrected.coneSlack,
                          &primalLimit, &primalBlock);
            d = limitStep(state.scalarDual, state.coneDual, corrected.scalarDual, corrected.coneDual,
                          &dualLimit, &dualBlock);
            if (trace) {
                std::fprintf(stderr, "affine direction after cone stall update=%d\n", used);
            }
        }
        bool correctionLimitsTracked = true;
        const bool retryStalledDirection = stalledPredictor && lastResidual * boundaryMargin > residualTolerance;
        if (used < budget && primalLimit == StepLimit::cone && dualLimit == StepLimit::cone &&
            (nearlyFlatWarmPredictor || retryStalledDirection)) {
            attemptedStalledPredictor |= retryStalledDirection;
            if (trace) {
                std::fprintf(stderr, "quadratic retry update=%d stalled=%d limitingContacts=%zu/%zu\n",
                             used, int(retryStalledDirection), primalBlock, dualBlock);
            }
            const double productScale = primalStep * dualStep;
            Iterate feasibleProduct = affine;
            if (retryStalledDirection && !nearlyFlatWarmPredictor) {
                for (auto& component : feasibleProduct.coneSlack[primalBlock]) {
                    component *= productScale;
                }
            } else {
                for (auto& delta : feasibleProduct.scalarSlack) {
                    delta *= productScale;
                }
                for (auto& delta : feasibleProduct.coneSlack) {
                    for (auto& component : delta) {
                        component *= productScale;
                    }
                }
            }
            Iterate retry;
            bool rankDeficientRetry = false;
            ++used;
            if (equations.direction(state, system, gap * ratio * ratio * ratio, &feasibleProduct,
                                    factor, retry, rankDeficientRetry, buildLinearization, /*canRecoverRank=*/false)) {
                StepLimit retryPrimalLimit = StepLimit::full;
                StepLimit retryDualLimit = StepLimit::full;
                const double retryPrimal = limitStep(state.scalarSlack, state.coneSlack, retry.scalarSlack,
                                                    retry.coneSlack, &retryPrimalLimit);
                const double retryDual = limitStep(state.scalarDual, state.coneDual, retry.scalarDual,
                                                  retry.coneDual, &retryDualLimit);
                if (retryPrimal > p && retryDual > d) {
                    corrected = std::move(retry);
                    correctionLimitsTracked = false;
                    p = retryPrimal;
                    d = retryDual;
                    primalLimit = retryPrimalLimit;
                    dualLimit = retryDualLimit;
                    if (trace) {
                        std::fprintf(stderr, "feasible warm predictor product p=%.12g d=%.12g\n", p, d);
                    }
                }
            }
        }
        // Close to acceptance, a common cone limit can turn the centering target
        // into a step that increases the original projected velocity residual.
        // Reuse the factorization for one zero-target trial and charge its update.
        const bool sharedConeLimit = primalLimit == StepLimit::cone && dualLimit == StepLimit::cone &&
                                     primalBlock == dualBlock;
        if (!attemptedUncenteredCorrection && used < budget && nearAcceptance && sharedConeLimit) {
            const auto residualAtStep = [&](const Iterate& direction, double step) {
                auto trialImpulse = state.impulse;
                advanceImpulse(trialImpulse, direction.impulse, fractionToBoundary * step);
                return articulation_cone::residual(equations.matrix, equations.target, equations.lower,
                                                   equations.upper, equations.disks, trialImpulse);
            };
            if (residualAtStep(corrected, p) > lastResidual) {
                attemptedUncenteredCorrection = true;
                ++used;
                Iterate retry;
                bool rankDeficientRetry = false;
                if (equations.direction(state, system, 0, &affine, factor, retry,
                                        rankDeficientRetry, buildLinearization, /*canRecoverRank=*/false)) {
                    StepLimit retryPrimalLimit = StepLimit::full;
                    StepLimit retryDualLimit = StepLimit::full;
                    const double retryPrimal = limitStep(state.scalarSlack, state.coneSlack,
                                                         retry.scalarSlack, retry.coneSlack, &retryPrimalLimit);
                    const double retryDual = limitStep(state.scalarDual, state.coneDual,
                                                       retry.scalarDual, retry.coneDual, &retryDualLimit);
                    if (retryPrimal > 0 && retryDual > 0 && residualAtStep(retry, retryPrimal) < lastResidual) {
                        corrected = std::move(retry);
                        correctionLimitsTracked = false;
                        p = retryPrimal;
                        d = retryDual;
                        primalLimit = retryPrimalLimit;
                        dualLimit = retryDualLimit;
                        if (trace) {
                            std::fprintf(stderr, "accepted uncentered retry update=%d p=%.12g d=%.12g\n",
                                         used, p, d);
                        }
                    }
                }
            }
        }
        // If a scalar bound blocks the first correction, the disk prediction
        // from before Bullet's sweep can restore the coupled direction.
        // A cone-limited primal correction keeps the current disk iterate.
        // The rejected direction stays charged to the original budget.
        if (!beforeSweep.empty() && allowRestart && advances == 0 && used < budget &&
            primalLimit == StepLimit::scalar && std::max(p, d) <= boundaryMargin &&
            beforeSweep != impulse) {
            Solve restarted{equations.matrix, equations.target, equations.lower, equations.upper,
                            equations.disks, equations.count, {}, {}};
            auto candidate = beforeSweep;
            int restartUpdates = 0;
            const bool accepted = solve(restarted, candidate, budget - used, restartUpdates, trace, false);
            used += restartUpdates;
            if (trace) {
                std::fprintf(stderr, "pre-sweep disk restart used=%d accepted=%d\n", restartUpdates, int(accepted));
            }
            if (accepted) {
                impulse = std::move(candidate);
                return true;
            }
            if (used == budget) {
                return false;
            }
        }
        // Warm restart (Codex review 0116): in a frictionless system a first correction blocked on both
        // sides (feasible steps within the boundary margin) carries little information from the warm
        // predictor. Spend the remaining original budget on one new interior start from zero impulse; the
        // first correction stays counted. A failed restart keeps the caller's impulse and failure path.
        if (allowRestart && used == 1 && budget > 1 && equations.disks.empty() &&
            std::max(p, d) <= boundaryMargin &&
            std::any_of(impulse.begin(), impulse.end(), [](double value) { return value != 0; })) {
            if (trace) {
                std::fprintf(stderr, "warm restart p=%.12g d=%.12g\n", p, d);
            }
            // A new Solve so that no bound or cone record from the warm start carries over.
            Solve restarted{equations.matrix, equations.target, equations.lower, equations.upper,
                            equations.disks, equations.count, {}, {}};
            std::vector<double> cold(equations.count);
            int coldUpdates = 0;
            const bool accepted = solve(restarted, cold, budget - 1, coldUpdates, trace, false);
            used += coldUpdates;
            if (accepted) {
                impulse = std::move(cold);
            }
            return accepted;
        }
        // Both feasibility limits collapsing after a full step indicates a change in
        // the admissible interior direction. The existing boundary margin supplies
        // the scale for this diagnostic handoff.
        const bool stalledAtBoundary = previousFullStep && std::max(p, d) <= boundaryMargin;
        previousFullStep = std::min(p, d) >= fractionToBoundary;
        // A cone-limited dual step can leave the primal update free to reverse a small
        // slip. Keep the pre-update impulses as a direction hypothesis if the original
        // residual grows. Count each load fit against the original budget.
        const bool unequalConeLimit = primalLimit == StepLimit::cone && dualLimit == StepLimit::cone &&
                                      p > boundaryMargin && d <= boundaryMargin;
        const bool keepSlipDirection = !attemptedImpulseFit && unequalConeLimit && used < budget;
        const bool checkPredictor = nearAcceptance && !useAffineAfterStall && primalStep > 0 && dualStep > 0;
        const auto impulseSeed = keepSlipDirection || checkPredictor ? state.impulse : std::vector<double>{};
        // On a repeatedly limiting cone, increasing transverse slip while the
        // impulse still opposes slip can pin the corrector to the wrong direction.
        const bool sharedRepeatedLimit = !recentered && !nearAcceptance && used < budget && correctionLimitsTracked &&
            primalLimit == StepLimit::cone && dualLimit == StepLimit::cone &&
            primalBlock == dualBlock && dualBlock == previousDualCone;
        previousDualCone = correctionLimitsTracked && dualLimit == StepLimit::cone ? dualBlock : noCone;
        const auto rowSpeed = [&](std::size_t row) {
            const auto coefficients = equations.matrix.begin() + row * equations.count;
            return std::inner_product(coefficients, coefficients + equations.count,
                                      state.impulse.begin(), -equations.target[row]);
        };
        const auto radialShare = [&] {
            const auto& slack = state.coneSlack[primalBlock];
            return std::hypot(slack[1], slack[2]) / slack[0];
        };
        const auto tangentMerit = [&] {
            const auto& cone = equations.contacts[primalBlock];
            const double x = state.impulse[cone.row[1]];
            const double y = state.impulse[cone.row[2]];
            const double tangent = std::hypot(x, y);
            if (tangent == 0) {
                return std::pair{0.0, 0.0};
            }
            const double u = rowSpeed(cone.row[1]);
            const double v = rowSpeed(cone.row[2]);
            // Transverse slip in m/s and signed tangent impulse times speed in J.
            return std::pair{std::abs(x * v - y * u) / tangent, x * u + y * v};
        };
        const double radialBefore = sharedRepeatedLimit ? radialShare() : 0;
        const double transverseBefore = sharedRepeatedLimit ? tangentMerit().first : 0;
        advance(state, corrected, fractionToBoundary * p, fractionToBoundary * d);
        ++advances;
        // The unloading trigger reads the residual's own row speeds; it is inactive without disks or once used.
        const bool finalCorrection = used + 1 == budget;
        const bool unloadingWatch = !equations.disks.empty() && (!attemptedUnloadingFit || finalCorrection);
        // The tangential plateau check (before the mixed retries below) reads the same row speeds and the residual's
        // scalar part; it is inactive without disks, once used, or with no update left.
        const bool plateauWatch = !equations.disks.empty() && !attemptedPlateauFit && used < budget;
        std::size_t worstRow = std::size_t(-1);
        double scalarResidual = std::numeric_limits<double>::infinity();
        const double residual = articulation_cone::residual(
            equations.matrix, equations.target, equations.lower, equations.upper, equations.disks, state.impulse,
            unloadingWatch ? &worstRow : nullptr,
            used < budget || unloadingWatch || plateauWatch ? &rowSpeeds : nullptr,
            plateauWatch ? &scalarResidual : nullptr);
        if (sharedRepeatedLimit && residual >= lastResidual &&
            radialShare() > std::max(centeredTangentShare, radialBefore)) {
            const auto [transverse, tangentWork] = tangentMerit();
            if (transverse > transverseBefore && tangentWork < 0) {
                recenterBeforeNextStep = primalBlock;
            }
        }
        if (trace) {
            std::fprintf(stderr, "correction=%d primalStep=%.9g dualStep=%.9g residual_mps=%.12g\n",
                         used, p, d, residual);
        }
        if (residual <= residualTolerance && acceptImpulse(state.impulse)) {
            return true;
        }
        // A centering or quadratic correction can increase the original contact residual
        // near acceptance. The already computed predictor can finish this update if its
        // fraction-to-boundary step satisfies the same equations and bounds.
        if (checkPredictor && residual > lastResidual) {
            auto prediction = impulseSeed;
            advanceImpulse(prediction, affine.impulse, fractionToBoundary * primalStep);
            const double predictedResidual = articulation_cone::residual(
                equations.matrix, equations.target, equations.lower, equations.upper, equations.disks, prediction);
            if (predictedResidual <= residualTolerance && acceptImpulse(std::move(prediction))) {
                if (trace) {
                    std::fprintf(stderr, "predictor accepted update=%d residual_mps=%.12g\n", used, predictedResidual);
                }
                return true;
            }
        }
        // Unloading-row trigger (isolated candidate, Codex review 0290; 154 rows, 17th update): the last correction's
        // dominant row was an independent scalar row that had just reached its zero lower bound by the diagonal
        // projection while still carrying load and separating; it still dominates now, still projects to that
        // bound, and the original residual rose. The interior is then held by a contact that should unload: one
        // existing mixed evaluation from this iterate, one original update; a rejection keeps the interior state.
        if (unloadingWatch) {
            const auto count = equations.count;
            const auto projection = [&](std::size_t row) {
                return state.impulse[row] - rowSpeeds[row] / equations.matrix[row * count + row];
            };
            const auto w = previousWorstRow;
            const bool stillHeld = previousWorstUnloading && worstRow == w && projection(w) <= 0;
            const bool independent = worstRow < count && !diskRow[worstRow] && equations.lower[worstRow] == 0;
            const bool unloading = independent && projection(worstRow) <= 0 &&
                                   state.impulse[worstRow] > 0 && rowSpeeds[worstRow] > 0;

            // A separating row can approach zero without becoming exactly
            // unloaded. If it still dominates and the friction projections
            // stay inside their load disks, try the same coupled fit on the
            // last available update to set the bound and fit the free speeds.
            const bool persistentUnloading = used + 1 == budget && unloading && worstRow == w &&
                                             !projectedAboveZero[worstRow] &&
                                             tangentialProjectionsInside(equations, state.impulse, rowSpeeds);
            if (!attemptedUnloadingFit &&
                ((stillHeld && residual > lastResidual && used < budget) || persistentUnloading)) {
                int mixedUpdates = 0;
                const bool accepted = fitMixedLoads(equations, state.impulse, impulse, 1, mixedUpdates, trace);
                attemptedUnloadingFit = mixedUpdates > 0;
                if (trace) {
                    std::fprintf(stderr, "unloading trigger update=%d row=%zu evaluations=%d accepted=%d\n", used, w,
                                 mixedUpdates, int(accepted));
                }
                used += mixedUpdates;
                if (accepted) {
                    return true;
                }
            }
            // Final correction after a rejected unloading fit (Codex reviews 0376, 0379; 206 rows/4 disks, 19th update):
            // the residual rose and the current dominant row is a separating independent normal. Spend the last update
            // on one sticking fit that also releases independent zero-bound rows separating faster than the disks'
            // summed slip (see MixedSeed::projectedStickingWithRelease); the original validation decides acceptance.
            if (used + 1 == budget && attemptedUnloadingFit && unloading && residual > lastResidual) {
                int mixedUpdates = 0;
                const bool accepted = fitMixedLoads(equations, state.impulse, impulse, 1, mixedUpdates, trace,
                                                    MixedSeed::projectedStickingWithRelease);
                used += mixedUpdates;
                if (trace) {
                    std::fprintf(stderr, "sticking with separation updates=%d accepted=%d\n",
                                 mixedUpdates, int(accepted));
                }
                if (accepted) {
                    return true;
                }
            }
            // Remember a newly unloading dominant row for the next correction.
            previousWorstUnloading = unloading && !projectedAboveZero.empty() && projectedAboveZero[worstRow];
            previousWorstRow = worstRow;
            projectedAboveZero.assign(count, false);
            for (std::size_t row = 0; row < count; ++row) {
                if (!diskRow[row]) {
                    projectedAboveZero[row] = projection(row) > 0;
                }
            }
        }
        const std::vector<double>* fitSeed = nullptr;
        auto fitDirection = SlidingDirection::impulse;
        const bool usingPreviousImpulses = keepSlipDirection && residual > lastResidual;
        if (usingPreviousImpulses) {
            fitSeed = &impulseSeed;
        } else if (attemptedBoxLoads && !attemptedImpulseFit && used < budget &&
                   residual < lastResidual && residual * boundaryMargin <= residualTolerance) {
            if (rowSpeeds.empty()) {
                rowSpeeds = equations.speeds(state.impulse);
            }
            const bool aidsSlip = std::any_of(equations.disks.begin(), equations.disks.end(),
                [&](const Disk& disk) {
                    return impulseAidsSlip(disk, state.impulse, rowSpeeds, residualTolerance);
                });
            if (aidsSlip) {
                double fastestInteriorSlip = 0;
                double fastestOutwardSlip = 0;
                bool projectedSliding = false;
                for (const auto& disk : equations.disks) {
                    const auto row = disk.normal;
                    const auto load = state.impulse[row] - rowSpeeds[row] /
                                      equations.matrix[row * equations.count + row];
                    if (load <= equations.lower[row]) {
                        continue;
                    }
                    const double slip = std::hypot(rowSpeeds[disk.first], rowSpeeds[disk.second]);
                    if (tangentialProjectionInside(equations, disk, state.impulse, rowSpeeds)) {
                        fastestInteriorSlip = std::max(fastestInteriorSlip, slip);
                    } else {
                        projectedSliding = true;
                        fastestOutwardSlip = std::max(fastestOutwardSlip, slip);
                    }
                }
                // At comparable slip speeds, use the projected disk to identify
                // sliding. For the interior disks use their current impulses
                // as the direction hypothesis, subject to the original gate.
                if (projectedSliding) {
                    fitSeed = &state.impulse;
                    const bool interiorSlipDominates = fastestInteriorSlip >= fastestOutwardSlip;
                    if (interiorSlipDominates && primalLimit == StepLimit::cone && dualLimit == StepLimit::cone &&
                        std::max(p, d) <= boundaryMargin) {
                        // Both cone steps stalled and the fastest slip is inside
                        // a load disk. Keep the consistent impulse directions
                        // for this single trial and validate the original system.
                        fitDirection = SlidingDirection::impulse;
                    } else {
                        fitDirection = interiorSlipDominates ? SlidingDirection::impulseWhenProjectedInside :
                                                               SlidingDirection::impulseIfAidingSlip;
                    }
                }
            }
        }
        if (fitSeed) {
            attemptedImpulseFit = true;
            if (trace) {
                std::fprintf(stderr, "impulse-direction fit after update=%d direction=%d\n",
                             used, int(fitDirection));
            }
            int fitUpdates = 0;
            const bool accepted = fitBoxLoads(equations, *fitSeed, impulse, 1, fitUpdates, trace, fitDirection);
            used += fitUpdates;
            if (accepted) {
                return true;
            }
            // Near acceptance, a small increase in residual can still leave
            // a better load distribution. If the previous impulses failed,
            // check the updated impulses with the same fit and full validator.
            if (usingPreviousImpulses && used < budget && residual * boundaryMargin <= residualTolerance) {
                const bool updatedAccepted = fitBoxLoads(
                    equations, state.impulse, impulse, 1, fitUpdates, trace, SlidingDirection::impulse);
                used += fitUpdates;
                if (updatedAccepted) {
                    return true;
                }
            }
        }
        // Two consecutive corrections blocked at the boundary margin with friction present: spend one
        // original update on the sliding finish (Codex review 0130). A rejection keeps the interior state.
        const bool limitedStep = std::max(p, d) <= boundaryMargin;
        if (limitedStep && previousLimitedStep && !attemptedSliding && used < budget && !equations.disks.empty()) {
            attemptedSliding = true;
            // Two cone-limited corrections at the start can leave the affine
            // fit with the warm prediction's wrong active bounds. A sweep of
            // the original bounded equations can select those bounds again.
            // Direction retries spend an update without advancing the iterate.
            const bool stalledAtStart = advances == 2 && primalLimit == StepLimit::cone &&
                                        dualLimit == StepLimit::cone;
            if (stalledAtStart && used + 1 < budget) {
                auto swept = state.impulse;
                int sweepUpdates = 0;
                const bool sweptAccepted = articulation_cone::boundedSweeps(
                    equations.matrix, equations.target, equations.lower, equations.upper, equations.disks,
                    swept, 1, sweepUpdates);
                used += sweepUpdates;
                if (sweptAccepted) {
                    impulse = std::move(swept);
                    return true;
                }
                const auto sweptSpeed = equations.speeds(swept);
                const double sweptResidual = articulation_cone::projectedResidual(
                    equations.matrix, equations.lower, equations.upper, equations.disks, swept,
                    [&](std::size_t row) { return sweptSpeed[row]; });
                if (trace) {
                    std::fprintf(stderr, "cone-stall sweep used=%d residual=%.15g old=%.15g\n",
                                 used, sweptResidual, residual);
                }
                if (sweptResidual < residual) {
                    int fitUpdates = 0;
                    const auto sticking = std::size_t(std::count_if(
                        equations.disks.begin(), equations.disks.end(), [&](const Disk& disk) {
                            return tangentialProjectionInside(equations, disk, swept, sweptSpeed);
                        }));
                    const bool inside = sticking == equations.disks.size();
                    // The sweep already reduced the original residual. If
                    // most projections are inside the disks but some are
                    // outside, restart from that mixed state without first
                    // spending an update on a fit that assumes all slide.
                    const bool mixedRestart = allowRestart && !inside &&
                                              sticking > equations.disks.size() - sticking;
                    bool accepted = false;
                    if (inside) {
                        accepted = fitMixedLoads(equations, swept, impulse, budget - used, fitUpdates, trace,
                                                 MixedSeed::projectedSticking);
                    } else if (!mixedRestart) {
                        accepted = fitBoxOrStickingLoads(equations, swept, impulse, budget - used, fitUpdates, trace);
                    }
                    used += fitUpdates;
                    if (accepted) {
                        return true;
                    }
                    // The bounded sweep found a better load allocation.
                    // Rebuild primal and dual margins around it if the
                    // frozen friction branches could not finish.
                    if (!inside && allowRestart && used < budget) {
                        if (trace) {
                            std::fprintf(stderr, "restart after bounded sweep, used=%d\n", used);
                        }
                        Solve restarted{equations.matrix, equations.target, equations.lower, equations.upper,
                                        equations.disks, equations.count, {}, {}};
                        int restartUpdates = 0;
                        const bool solved = solve(restarted, swept, budget - used, restartUpdates, trace, false);
                        used += restartUpdates;
                        if (solved) {
                            impulse = std::move(swept);
                            return true;
                        }
                    }
                }
                if (used == budget) {
                    break;
                }
            }
            ++used;
            const auto sliding = fitSlidingLoads(equations, state.impulse, impulse, trace);
            if (sliding == SlidingFinish::accepted) {
                return true;
            }
            if (sliding == SlidingFinish::unavailable) {
                // A loaded contact with no identifiable slip can make the
                // all-sliding proposal unavailable. Try a mixed active set
                // in the same reserved update, without changing the iterate.
                int mixedUpdates = 0;
                const bool accepted = fitMixedLoads(equations, state.impulse, impulse, 1, mixedUpdates, trace,
                                                    MixedSeed::nonSliding);
                if (trace) {
                    std::fprintf(stderr, "mixed fallback after unavailable sliding update=%d evaluated=%d accepted=%d\n",
                                 used, mixedUpdates, int(accepted));
                }
                if (accepted) {
                    return true;
                }
            }
            // Impulse-direction retry (isolated candidate, Codex review 0283; 220 rows after the 15th update):
            // the sliding finish was rejected at a doubly cone-limited correction whose residual rose, after the
            // bounded fit was already spent along the slip velocity. The pre-rejection impulses (unchanged: the
            // finish works on a copy) give the slip directions of one bounded fit, truncated to the acceptance
            // gate; its evaluations count against the original budget, and a rejection keeps the interior state.
            const bool rising = residual > lastResidual;
            const bool bothCones = primalLimit == StepLimit::cone && dualLimit == StepLimit::cone;
            if (bothCones && rising && attemptedBoxLoads && !attemptedImpulseFit && used < budget) {
                attemptedImpulseFit = true;
                int fitUpdates = 0;
                // The remaining budget under fitBoxLoads' own stop rule (nothing clipped, or the original residual stops
                // decreasing) rather than one evaluation (Cage 0378, Codex 0391; 268 rows/34 disks: the bounded Newton
                // steps needed four evaluations, 7, 17, 24 and 24 clipped rows, 6.5e-2 to 9.3e-11 m/s).
                const bool accepted = fitBoxLoads(equations, state.impulse, impulse, budget - used, fitUpdates, trace,
                                                  SlidingDirection::impulse, /*truncateToGate=*/true);
                if (trace) {
                    std::fprintf(stderr, "impulse retry after update=%d evaluations=%d accepted=%d\n", used,
                                 fitUpdates, int(accepted));
                }
                used += fitUpdates;
                if (accepted) {
                    return true;
                }
            }
        }
        previousLimitedStep = limitedStep;
        // Bounded sliding loads (Codex reviews 0191/0193/0198): after a full primal step (at least the fraction
        // to the boundary), the next primal step is cut below it by a friction cone while the dual step stays
        // above the boundary margin. The interior
        // is then approaching a cone it should slide along (227 rows: 14th update, 0.2432 / 0.8859). When both
        // steps are within the margin instead, the sliding finish above keeps that case (236 rows). Each
        // candidate is one original update from the remaining budget; a rejection keeps the interior state.
        // Full and cut use the solve's own fraction to the boundary: a step reaching it is a full step. Both
        // steps must be cut by friction cones (227 rows: primal 0.2432 and dual 0.8859 both cone-limited); a
        // full or scalar-limited dual step (195 rows: 0.7537 / 1, 236 rows: 0.9032 / 1) keeps the interior.
        // The interior must also be slowing down: this update's residual reduction ratio is no better than
        // the previous update's (227 rows: 0.065 then 0.889). A converging interior keeps its updates
        // (195 rows: 0.999 then 0.0998, which passes at the 19th update when left alone).
        const double reduction = residual / lastResidual;
        // Whether the previous correction was already near acceptance (the same test as nearAcceptance above).
        const bool previousNearAcceptance = lastResidual * boundaryMargin <= residualTolerance;
        const bool slowing = reduction >= lastReduction;
        lastReduction = reduction;
        lastResidual = residual;
        const bool coneCut = previousPrimalFull && primalLimit == StepLimit::cone && p < fractionToBoundary &&
                             dualLimit == StepLimit::cone && d > boundaryMargin && slowing;
        // A blocked interior: both steps within the boundary margin and the residual did not decrease at all
        // (241 rows, 13th update: 8.7e-6 / 2.1e-5, residual ratio 1.0044).
        const bool blocked = std::max(p, d) <= boundaryMargin && reduction >= 1;
        // A full primal step can lead into a cone-limited stall while
        // the dual step stays free. When the tangent projections still
        // support sticking, give that load redistribution the remaining
        // budget before spending it on another branch's sliding directions.
        const bool primalConeStall = previousPrimalFull && primalLimit == StepLimit::cone &&
                                     p <= boundaryMargin && dualLimit == StepLimit::full && reduction >= 1;
        if (trace) {
            std::fprintf(stderr, "trigger update=%d p=%.9g primal=%d d=%.9g dual=%d reduction=%.6g slowing=%d coneCut=%d\n",
                         used, p, int(primalLimit), d, int(dualLimit), reduction, int(slowing), int(coneCut));
        }
        previousPrimalFull = p >= fractionToBoundary;
        // An all-sliding fit can fail before any sticking branch becomes identifiable.
        // After that fit, a growing cone-limited residual or another cone cut
        // after a full primal step can reveal a new contact branch. Try the
        // mixed fit from the newer iterate if it has a non-sliding disk.
        // If the residual grows again with one update left, recheck the
        // current directions. The earlier fit did not use these directions.
        // Keep the interior iterate if the original validator rejects it.
        const bool coneLimited = primalLimit == StepLimit::cone && dualLimit == StepLimit::cone;
        const bool persistentConeLimit = previousCorrectionConeLimited && coneLimited;
        previousCorrectionConeLimited = coneLimited;
        const bool growingConeResidual = reduction > 1 && coneLimited;
        const bool finalUpdate = used + 1 == budget;
        // Changing from a scalar bound to cone limits can take one correction
        // before the next step opens up. Confirm the limiting cones persist
        // before giving the remaining updates to mixed load reselection.
        if (!attemptedStalledLoadFit && !coneCut && !finalUpdate && used < budget &&
            persistentConeLimit &&
            reduction >= fractionToBoundary && reduction < 1 && std::max(p, d) > boundaryMargin &&
            residual * std::pow(1 - fractionToBoundary * std::min(p, d), budget - used) > residualTolerance) {
            attemptedStalledLoadFit = true;
            int fitUpdates = 0;
            // Interior iterates can have nonzero slip while their projected
            // tangential impulses still support sticking. Give that existing
            // fit the same budget before trying mixed branch reselection.
            const bool stickingAccepted = fitMixedLoads(
                equations, state.impulse, impulse, budget - used, fitUpdates, trace, MixedSeed::projectedSticking);
            used += fitUpdates;
            if (stickingAccepted) {
                return true;
            }
            if (used == budget) {
                return false;
            }
            const bool accepted = fitMixedLoads(equations, state.impulse, impulse, budget - used,
                fitUpdates, trace, MixedSeed::any, false, false, true);
            used += fitUpdates;
            if (trace) {
                std::fprintf(stderr, "mixed after cone stall updates=%d accepted=%d\n", fitUpdates, int(accepted));
            }
            if (accepted) {
                return true;
            }
        }
        // Tangential plateau (Cage 0410; Codex reviews 0407, 0411; 222 rows/8 disks from the 11th update): after this
        // correction and the previous one, every row other than the disks' tangential rows already met the acceptance
        // tolerance (m/s) and only tangential error remained; some disk with a positive interior normal impulse slipped
        // at most residualTolerance (m/s); every disk's unconstrained tangential projection stayed inside its load
        // disk; and the interior is slowing down (the same `slowing` as the cone-cut trigger: this update's residual
        // reduction ratio is no better than the previous update's). A converging interior keeps its updates (Codex
        // review 0414, 329 rows/66 disks: ratios 0.275 then 0.217 at the 12th and 13th updates; it passes at the 14th
        // when left alone, and a fit there was rejected after three evaluations).
        // Observed in the 222/8 trace: from these states the velocity-direction sliding fit made no evaluation
        // (prepareSlidingFit returned first), while the existing impulse-direction bounded fit was accepted. This is
        // an observation, not a claim that the velocity fit can never start from such a state: prepareSlidingFit first
        // unloads normals that project to zero, which the interior normal impulse here does not show. Give that bounded
        // fit the remaining updates under its own stop rule (268 rows/34 disks needs several evaluations); each one
        // counts against the original budget, and a rejection keeps the interior state.
        if (plateauWatch && used < budget) {
            bool slowLoadedDisk = false;
            for (const auto& disk : equations.disks) {
                // The disk's slip speed (m/s) from its two tangential row speeds.
                const double slip = std::hypot(rowSpeeds[disk.first], rowSpeeds[disk.second]);
                if (state.impulse[disk.normal] > 0 && slip <= residualTolerance) {
                    slowLoadedDisk = true;
                }
            }
            const bool plateau = scalarResidual <= residualTolerance && residual > residualTolerance &&
                                 slowLoadedDisk && tangentialProjectionsInside(equations, state.impulse, rowSpeeds);
            const bool persistentPlateau = plateau && previousPlateau;
            // With one update left, extrapolate the observed reduction when it
            // is already slowing. Use the current mixed branch if scalar rows
            // are accepted across both steps and ordinary progress would miss
            // the gate. Every evaluated set still uses one remaining update.
            const bool lastMixed = finalUpdate && plateau && previousScalarAccepted &&
                                   slowing && residual * reduction > residualTolerance;
            previousPlateau = plateau;
            previousScalarAccepted = scalarResidual <= residualTolerance;
            if (lastMixed) {
                int fitUpdates = 0;
                const bool accepted = fitMixedLoads(equations, state.impulse, impulse, 1, fitUpdates, trace,
                                                    MixedSeed::nonSliding, /*stopWhenNotDecreasing=*/false,
                                                    /*blocked=*/false, /*requireConsistentStart=*/false,
                                                    /*requireConsistentDirection=*/true);
                used += fitUpdates;
                if (trace) {
                    std::fprintf(stderr, "final mixed tangent plateau evaluations=%d accepted=%d\n",
                                 fitUpdates, int(accepted));
                }
                if (accepted) {
                    return true;
                }
            } else if (persistentPlateau && slowing) {
                attemptedPlateauFit = true;
                int fitUpdates = 0;
                const bool accepted = fitBoxLoads(equations, state.impulse, impulse, budget - used, fitUpdates, trace,
                                                  SlidingDirection::impulse, /*truncateToGate=*/true);
                if (trace) {
                    std::fprintf(stderr, "tangential plateau fit after update=%d evaluations=%d accepted=%d\n", used,
                                 fitUpdates, int(accepted));
                }
                used += fitUpdates;
                if (accepted) {
                    return true;
                }
            }
        }
        // Growth near acceptance (Cage 0453, host-verified in Codex review 0455; 155 rows/5 disks, 17th update): the
        // previous correction was already within residualTolerance / boundaryMargin of acceptance (2.02e-8 m/s) and
        // this one raised the original residual (6.4 times) on a step the friction cones did not both limit;
        // cone-limited growth has growingRetry below. The existing mixed fit from this iterate gets one evaluation.
        // MixedSeed::nonSliding returns without an evaluation when every disk would slide: those all-sliding fits
        // were the rejected ones (241/19, 245/21, 256/21 ...), while the accepted fits had sticking or unloaded disks
        // (155/5: four sticking). A sliding disk whose seed impulse still aids its slip inside the disk returns the
        // same way (Codex review 0470: the rejected trials of 328/64 and 299/71). As with the sticking retry (Cage
        // 0289), only an evaluation uses up the one-shot flag. A rejection keeps the interior state.
        if (!attemptedNearGrowthFit && previousNearAcceptance && reduction > 1 && !coneLimited &&
            !equations.disks.empty() && used < budget) {
            int mixedUpdates = 0;
            const bool accepted = fitMixedLoads(equations, state.impulse, impulse, 1, mixedUpdates, trace,
                                                MixedSeed::nonSliding, /*stopWhenNotDecreasing=*/false,
                                                /*blocked=*/false, /*requireConsistentStart=*/false,
                                                /*requireConsistentDirection=*/true);
            attemptedNearGrowthFit = mixedUpdates > 0;
            if (trace) {
                std::fprintf(stderr, "mixed after near-acceptance growth update=%d evaluations=%d accepted=%d\n", used,
                             mixedUpdates, int(accepted));
            }
            used += mixedUpdates;
            if (accepted) {
                return true;
            }
        }
        const bool growingRetry = growingConeResidual && (!attemptedMixedLoads || finalUpdate);
        const bool stickingRetry = !attemptedStickingFit &&
                                   (primalConeStall || (attemptedBoxLoads && coneCut && !growingConeResidual));
        if (((attemptedBoxLoads && growingRetry) || stickingRetry) && used < budget) {
            // For a repeated cut that is still reducing the residual, spend
            // one update only when the iterate identifies a sticking disk.
            auto required = growingConeResidual ? MixedSeed::nonSliding : MixedSeed::sticking;
            if (primalConeStall) {
                required = MixedSeed::projectedSticking;
            }
            const int fitBudget = growingConeResidual || primalConeStall ? budget - used : 1;
            int mixedUpdates = 0;
            const bool accepted = fitMixedLoads(equations, state.impulse, impulse, fitBudget, mixedUpdates, trace,
                                                required, /*stopWhenNotDecreasing=*/true, blocked);
            // The retry is used up only by an evaluation (isolated candidate, Cage 0289): an all-sliding probe
            // spends no update and leaves the retry for a later iterate with a sticking or unloaded disk
            // (241 rows/21 disks: probe at the 11th update, mixed branch accepted from the 13th on).
            if (mixedUpdates > 0) {
                if (growingRetry) {
                    attemptedMixedLoads = true;
                } else {
                    attemptedStickingFit = true;
                }
            }
            used += mixedUpdates;
            if (accepted) {
                return true;
            }
        }
        // After restoring a cone's interior, spend the remaining updates on
        // recovering its direction before an all-sliding allocation can take over.
        if (!recentered && (coneCut || blocked) && !attemptedBoxLoads && used < budget && !equations.disks.empty()) {
            attemptedBoxLoads = true;
            int boxUpdates = 0;
            bool accepted = fitBoxOrStickingLoads(equations, state.impulse, impulse, budget - used, boxUpdates, trace);
            used += boxUpdates;
            // Reconsider the friction branch after the full sliding fit
            // has stopped, if the two step limits are on the same cone
            // and the original tangential projections indicate sticking.
            if (!accepted && boxUpdates > 1 && used < budget && coneCut && primalBlock == dualBlock) {
                const auto row = equations.disks[primalBlock].normal;
                const auto response = equations.matrix.begin() + row * equations.count;
                const double normalSpeed = std::inner_product(response, response + equations.count,
                                                              state.impulse.begin(), -equations.target[row]);
                if (normalSpeed < -residualTolerance) {
                    int stickingUpdates = 0;
                    accepted = fitMixedLoads(equations, state.impulse, impulse, budget - used, stickingUpdates,
                                             trace, MixedSeed::projectedSticking);
                    used += stickingUpdates;
                }
            }
            // When distinct cones cut a near-accepted update, a rejected
            // sliding fit can still have a consistent sticking distribution.
            // Reuse the original projection check inside fitMixedLoads before
            // spending any remaining updates on that branch.
            if (!accepted && boxUpdates > 1 && used < budget && coneCut && primalBlock != dualBlock &&
                residual * boundaryMargin <= residualTolerance) {
                int stickingUpdates = 0;
                accepted = fitMixedLoads(equations, state.impulse, impulse, budget - used, stickingUpdates,
                                         trace, MixedSeed::projectedStickingWithProgress);
                used += stickingUpdates;
            }
            // When no all-sliding candidate exists (a loaded disk has no identifiable slip, 235 rows), the
            // mixed stick/slip finish takes the same trigger with the remaining budget (Codex review 0208).
            if (!accepted && boxUpdates == 0 && used < budget) {
                attemptedMixedLoads = true;
                int mixedUpdates = 0;
                // A single sliding branch can be checked with the other
                // contacts sticking before the all-sticking redistribution.
                if (residual * boundaryMargin <= residualTolerance) {
                    accepted = fitMixedLoads(equations, state.impulse, impulse, 1, mixedUpdates, trace,
                                             MixedSeed::singleSliding, false, false, true);
                    used += mixedUpdates;
                }
                if (!accepted && used < budget) {
                    accepted = fitMixedLoads(equations, state.impulse, impulse, budget - used, mixedUpdates, trace,
                                             MixedSeed::projectedStickingWithProgress);
                    used += mixedUpdates;
                }
                if (!accepted && used < budget) {
                    accepted = fitMixedLoads(equations, state.impulse, impulse, budget - used, mixedUpdates, trace);
                    used += mixedUpdates;
                }
            }
            if (accepted) {
                return true;
            }
        }
        if (equations.disks.empty() && used + 1 == budget) {
            bool triedScalarBounds = false;
            const bool accepted = finishSeparatingContacts(equations, state, impulse, &triedScalarBounds);
            if (triedScalarBounds) {
                ++used;
                return accepted;
            }
        }
        const bool boundaryTrial = stalledAtBoundary && !attemptedBoundaryProjection;
        if ((encounteredRankDeficiency || boundaryTrial) && used < budget) {
            attemptedBoundaryProjection |= boundaryTrial;
            // A near-boundary iterate can contain small impulses on separated
            // contacts. Give the original projection one update to select the
            // exact bounds, while keeping the interior state for a retry.
            auto candidate = state.impulse;
            int projectedUpdates = 0;
            const bool accepted = articulation_cone::boundedProjectedContact(
                equations.matrix, equations.target, equations.lower, equations.upper, equations.disks,
                candidate, 1, projectedUpdates, true);
            used += projectedUpdates;
            if (accepted) {
                impulse = std::move(candidate);
                return true;
            }
        }
    }
    used = budget;
    return false;
}

} // namespace articulation_cone::interior


namespace articulation_cone {
// Entry used by the coupled solver. Returns false with updates == 0 when no interior start exists
// (for example when no contact has a predicted normal load); the caller may then use another
// solve with the whole budget. Otherwise `updates` counts the corrections against `budget`.
inline bool interiorProjectedContact(const std::vector<double>& matrix, const std::vector<double>& rhs,
                                     const std::vector<double>& lower, const std::vector<double>& upper,
                                     const std::vector<Disk>& disks, std::vector<double>& impulses,
                                     int budget, int& updates, const std::vector<double>& beforeSweep = {}) {
    interior::Solve equations{matrix, rhs, lower, upper, disks, rhs.size(), {}, {}};
    return interior::solve(equations, impulses, budget, updates, false, true, beforeSweep);
}
} // namespace articulation_cone
