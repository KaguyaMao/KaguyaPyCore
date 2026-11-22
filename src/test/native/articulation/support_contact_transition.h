// Implementation of ContactWorld's explicitly selected two-corner transition.
// Included after the class declaration so contact policy and phase algebra stay
// separate. Both charts describe one detached trial with one eventual commit.
#pragma once

#include "capture_exponential_balance.h"
#include "capture_exponential_trace.h"
#include "capture_reaction_certificate.h"
#include "exponential_forcing_grid.h"

#include <fstream>
#include <locale>

namespace reduced_planar {

struct SupportPrefixBalance {
    double startEnergy;
    Pair<double> startLinearMomentum;
    double startAngularMomentum;
    double dampingWork;
    double impactWork;
    double impactImpulse;
    double angularImpulse;
    size_t pathCells;
};

class SupportReactionRejection : public std::runtime_error {
public:
    const validated_flow::SignAudit certificate;
    const double certifiedThroughSeconds;
    const double witnessBySeconds;
    // This bracket belongs to the witness row only. It does not extend the
    // all-row certified prefix or identify a valid free-flight handoff.
    const std::optional<validated_flow::Interval> witnessZeroSeconds;

    SupportReactionRejection(const validated_flow::SignAudit& report,
                             const capture_separation::Vector& times, double phaseOffset)
        : std::runtime_error("Exponential support reaction certificate rejected without commit"),
          certificate(report),
          certifiedThroughSeconds((capture_separation::panelTime(times, report.certifiedPanel,
                                                                 report.certifiedUntil) + phaseOffset).lower),
          witnessBySeconds(report.status == validated_flow::Sign::Tensile
              ? (capture_separation::panelTime(times, report.panel, report.fraction) + phaseOffset).upper
              : std::numeric_limits<double>::quiet_NaN()),
          witnessZeroSeconds(zeroSeconds(report, times, phaseOffset)) {}

private:
    static std::optional<validated_flow::Interval> zeroSeconds(const validated_flow::SignAudit& report,
                                                              const capture_separation::Vector& times,
                                                              double phaseOffset) {
        if (!report.witnessZeroFractions) {
            return std::nullopt;
        }
        const auto& fractions = *report.witnessZeroFractions;
        const auto left = capture_separation::panelTime(times, report.panel, fractions[0]) + phaseOffset;
        const auto right = capture_separation::panelTime(times, report.panel, fractions[1]) + phaseOffset;
        return validated_flow::Interval(left.lower, right.upper);
    }
};

class SupportReleaseTrace : public std::runtime_error {
public:
    std::vector<implicit_planar::Body> endpoint;
    double handoffTime;
    Pair<double> handoffNormals;
    Pair<double> freeCornerAccelerations;
    double normalImpulse;
    double workDefect;
    double linearDefect;
    double angularDefect;
    double residual;
    int updates;
    size_t freePathCells;

    SupportReleaseTrace(std::vector<implicit_planar::Body> endpoint, double handoffTime,
                        Pair<double> handoffNormals, Pair<double> freeCornerAccelerations,
                        double normalImpulse, double workDefect, double linearDefect,
                        double angularDefect, double residual, int updates, size_t freePathCells)
        : std::runtime_error("Support release trial completed without commit"),
          endpoint(std::move(endpoint)), handoffTime(handoffTime), handoffNormals(handoffNormals),
          freeCornerAccelerations(freeCornerAccelerations), normalImpulse(normalImpulse),
          workDefect(workDefect), linearDefect(linearDefect), angularDefect(angularDefect),
          residual(residual), updates(updates), freePathCells(freePathCells) {}
};

inline void ContactWorld::traceFreeAfterSupport(double dt, double releaseTime,
                                               const std::vector<implicit_planar::Body>& handoff,
                                               Pair<double> handoffNormals,
                                               const SupportPrefixBalance& prefix, int chargedUpdates,
                                               double prefixResidual) {
    constexpr std::size_t contactCount = 4;
    const auto before = canonicalState(handoff);
    const auto mapped = physicalBodies(before);
    for (std::size_t body = 0; body < mapped.size(); ++body) {
        for (std::size_t axis = 0; axis < 3; ++axis) {
            if (!(std::abs(mapped[body].q[axis] - handoff[body].q[axis]) <= 1e-10 &&
                  std::abs(mapped[body].v[axis] - handoff[body].v[axis]) <= 1e-10)) {
                throw std::runtime_error("Support release chart changed the physical handoff");
            }
        }
    }

    const double duration = dt - releaseTime;
    const std::vector<double> zero(contactCount, 0);
    const auto free = canonical_contact::solve(
        before, contactCount, duration,
        [&](const auto& state, const auto&) { return evaluate(state, zero, dt); },
        [](const auto&, const auto& reaction) { return reaction; },
        [&](const auto& increment, const auto& defect, double phase) {
            return normFrom(before, increment, defect, phase);
        }, 20 - chargedUpdates);

    const size_t pathCells = auditPath(before, free.stages, duration);
    const auto end = evaluate(free.state, zero, dt);
    const auto points = contacts(free.state, end.velocity);
    if (!std::all_of(points.begin(), points.end(), [](const auto& point) { return point.gap > 0; })) {
        throw std::runtime_error("Support release free endpoint is not separated");
    }
    double damping = prefix.dampingWork;
    double torque = prefix.angularImpulse;
    const director_planar::GaussTableau table;
    for (int stage = 0; stage < table.stages; ++stage) {
        const double weight = duration * table.weights[stage];
        damping += weight * free.stages[stage].dampingPower;
        torque += weight * (free.stages[stage].externalTorque + free.stages[stage].captureCouple);
    }
    const double energyChange = end.energy - prefix.startEnergy;
    const double work = energyChange - damping - prefix.impactWork;
    const double angular = angularMomentum(free.state) - prefix.startAngularMomentum - torque;
    const auto offset = internalSize();
    const double linear = std::hypot(
        free.state[offset + 2] - prefix.startLinearMomentum[0] -
            (prefix.impactImpulse + dt * mass() * definition.gravity),
        free.state[offset + 3] - prefix.startLinearMomentum[1]);
    if (!(energyChange <= 1 && damping <= 0 && prefix.impactImpulse >= 0 &&
          std::abs(work) <= 1e-6 && linear <= 1e-8 && std::abs(angular) <= 1e-8)) {
        throw std::runtime_error("Support release whole-step physical audit rejected without commit");
    }
    const auto freeAccelerations = capture_separation::freeCornerAccelerations(definition, handoffNormals);
    throw SupportReleaseTrace(physicalBodies(free.state), releaseTime, handoffNormals, freeAccelerations,
                              prefix.impactImpulse,
                              work, linear, angular, std::max(prefixResidual, free.residual),
                              chargedUpdates + free.updates, pathCells);
}

inline void ContactWorld::stepPersistentExponentialSupport(double dt) {
    const size_t offset = internalSize();
    const auto start = evaluate(committed, std::vector<double>(4, 0), dt);
    const SupportPrefixBalance prefix{start.energy, {committed[offset + 2], committed[offset + 3]},
                                       angularMomentum(committed), 0, 0, 0, 0, 0};
    continueExponentialSupport(dt, 0, committed, prefix, 0,
                               std::vector<Pair<double>>(definition.captures.size(), {0, 0}), 0, 0);
}

inline void ContactWorld::continueExponentialSupport(double dt, double fraction, const std::vector<double>& start,
                                                     const SupportPrefixBalance& prefix, double captureCouple,
                                                     std::vector<Pair<double>> captures, int chargedUpdates,
                                                     double prefixResidual) {
    if (!forest.joints.empty() || dt != 1. / 60) {
        throw std::invalid_argument("Exponential support requires free planar bodies at 60 Hz");
    }
    auto continuation = definition;
    continuation.bodies = physicalBodies(start);
    const capture_separation::Chart chart(continuation);
    const auto initial = chart.coordinates(continuation.bodies);
    const capture_separation::ExponentialField field(chart, continuation, initial);
    const auto& generator = field.frozenGenerator();
    const auto times = polynomial_exponential::forcingGrid(generator, initial.size(), dt * (1 - fraction));
    const polynomial_exponential::HermitePath path(generator, initial, times);
    const auto method = chargedUpdates == 0 ? polynomial_exponential::FixedPointUpdate::Anderson
                                            : polynomial_exponential::FixedPointUpdate::Picard;
    const auto trial = path.solve(field, 20 - chargedUpdates, method);
    if (!(trial.changes.back() <= 1e-12 && trial.fixedPointDefect <= 1e-12)) {
        std::fprintf(stderr, "support_exponential_convergence updates=%zu change=%.17g defect=%.17g\n",
                     trial.changes.size(), trial.changes.back(), trial.fixedPointDefect);
        throw std::runtime_error("Exponential support continuation did not converge without commit");
    }
    const auto balance = capture_separation::integrateBalance(continuation, chart, path, trial.values, times);
    const double energyChange = balance.end.energy - prefix.startEnergy;
    const double damping = prefix.dampingWork + balance.dampingWork;
    const double workDefect = energyChange - damping - prefix.impactWork;
    const double angularDefect = balance.end.angularMomentum - prefix.startAngularMomentum -
                                 (prefix.angularImpulse + balance.angularImpulse);
    const double normal = prefix.impactImpulse + balance.normalImpulse;
    const double linearDefect = std::hypot(
        balance.end.linearMomentum[0] - prefix.startLinearMomentum[0] -
            (normal + dt * mass() * definition.gravity),
        balance.end.linearMomentum[1] - prefix.startLinearMomentum[1]);
    const double startEnergy = evaluate(start, std::vector<double>(4, 0), dt).energy;
    if (!(energyChange <= 1 && std::isfinite(energyChange) && damping <= 0 &&
          std::abs(workDefect) <= 1e-6 && std::abs(angularDefect) <= 1e-8 && linearDefect <= 1e-8 &&
          std::abs(balance.start.energy - startEnergy) <= 1e-6)) {
        std::fprintf(stderr, "support_exponential_physical_rejection workJ=%.17g linearNs=%.17g "
                             "angular=%.17g minimumSampledNormalN=%.17g\n",
                     workDefect, linearDefect, angularDefect, balance.sampledMinimumNormal);
        throw std::runtime_error("Exponential support physical audit rejected without commit");
    }
    std::fprintf(stderr, "support_exponential_balance {\"energy_change_j\":%.17g,"
                         "\"damping_work_j\":%.17g,\"work_defect_j\":%.17g,"
                         "\"linear_defect_ns\":%.17g,\"angular_defect_kg_m2_per_s\":%.17g}\n",
                 energyChange, damping, workDefect, linearDefect, angularDefect);
    const char* trace = std::getenv("SPARK_SUPPORT_CONTINUATION");
    if ((!trace || !*trace) && supportDiagnostic == SupportDiagnostic::ExponentialContinuation) {
        throw std::invalid_argument("Exponential support diagnostic requires SPARK_SUPPORT_CONTINUATION");
    }
    if (trace && *trace) {
        std::ofstream output(trace);
        output.imbue(std::locale::classic());
        output.exceptions(std::ios::failbit | std::ios::badbit);
        capture_separation::writeContinuation(output, initial, field, times, trial, true);
        output.close();
    }
    const auto certificate = capture_separation::certifyReaction(continuation, chart, generator,
                                                                  initial, times, trial.values.coefficients);
    if (certificate.status != validated_flow::Sign::Nonnegative) {
        const SupportReactionRejection rejection(certificate, times, fraction * dt);
        const char* sign = certificate.status == validated_flow::Sign::Tensile ? "tensile" : "unresolved";
        std::fprintf(stderr, "support_exponential_reaction status=%s lowerN=%.17g upperWitnessN=%.17g "
                             "cells=%zu panel=%zu fraction=%.17g certifiedThroughSeconds=%.17g "
                             "witnessBySeconds=%.17g witnessRateUpperNps=%.17g minimumSampledNormalN=%.17g\n",
                     sign, certificate.lower, certificate.witnessUpper, certificate.cells,
                     certificate.panel, certificate.fraction, rejection.certifiedThroughSeconds,
                     rejection.witnessBySeconds, certificate.witnessRateUpper, balance.sampledMinimumNormal);
        if (rejection.witnessZeroSeconds) {
            std::fprintf(stderr, "support_exponential_witness_zero corner=%zu lowerSeconds=%.17g "
                                 "upperSeconds=%.17g otherCornerLowerN=%.17g\n",
                         certificate.witnessRow, rejection.witnessZeroSeconds->lower,
                         rejection.witnessZeroSeconds->upper, certificate.otherRowLower);
        }
        if (supportDiagnostic == SupportDiagnostic::ExponentialRelease && fraction == 0 &&
            certificate.status == validated_flow::Sign::Tensile && certificate.witnessRateUpper < 0 &&
            0 < rejection.certifiedThroughSeconds && rejection.certifiedThroughSeconds < rejection.witnessBySeconds &&
            rejection.witnessBySeconds < dt) {
            // The certificate's left bracket is a known nonnegative point,
            // not the true release instant. Compare this early-handoff
            // diagnostic to an independent reference; never commit it.
            const double handoffTime = rejection.certifiedThroughSeconds;
            const auto supported = capture_separation::integrateBalance(continuation, chart, path,
                                                                         trial.values, times, handoffTime);
            if (!(supported.sampledMinimumNormal >= 0)) {
                throw std::runtime_error("Support release prefix sampled a negative reaction");
            }
            const auto handoff = capture_separation::physicalBodies(
                continuation, chart, path.sample(trial.values, handoffTime).state);
            auto detachedPrefix = prefix;
            detachedPrefix.dampingWork += supported.dampingWork;
            detachedPrefix.impactImpulse += supported.normalImpulse;
            detachedPrefix.angularImpulse += supported.angularImpulse;
            std::fprintf(stderr, "support_release_handoff timeSeconds=%.17g cornerNormalsN=%.17g,%.17g\n",
                         handoffTime, supported.end.normalForce[0], supported.end.normalForce[1]);
            traceFreeAfterSupport(dt, handoffTime, handoff, supported.end.normalForce, detachedPrefix,
                                  chargedUpdates + static_cast<int>(trial.changes.size()),
                                  std::max(prefixResidual, trial.fixedPointDefect));
        }
        throw rejection;
    }
    // The enclosed stored flow and the binary64 physical readback are two
    // different checks. A certificate cannot override negative readback.
    if (!(balance.sampledMinimumNormal >= 0)) {
        throw std::runtime_error("Exponential support sampled reaction audit rejected without commit");
    }
    std::fprintf(stderr, "support_exponential_reaction {\"status\":\"nonnegative\","
                         "\"corner_reaction_lower_bound_n\":%.17g,\"cells\":%zu,\"panels\":%zu}\n",
                 certificate.lower, certificate.cells, times.size() - 1);
    if (supportDiagnostic == SupportDiagnostic::ExponentialContinuation) {
        throw std::runtime_error("Support exponential trace written without commit");
    }
    if (supportDiagnostic == SupportDiagnostic::ExponentialRelease) {
        throw std::runtime_error("Support release diagnostic found no crossing without commit");
    }

    // Change representation only. The fixed face was part of the entire path.
    const auto endpoint = capture_separation::physicalBodies(continuation, chart, trial.values.nodes.back());
    auto next = canonicalState(endpoint);
    const auto mapped = physicalBodies(next);
    for (size_t body = 0; body < mapped.size(); ++body) {
        for (size_t axis = 0; axis < 3; ++axis) {
            if (!(std::abs(mapped[body].q[axis] - endpoint[body].q[axis]) <= 1e-10 &&
                  std::abs(mapped[body].v[axis] - endpoint[body].v[axis]) <= 1e-10)) {
                throw std::runtime_error("Exponential support endpoint mapping changed physical state");
            }
        }
    }
    const auto endpointContacts = contacts(next, forest.evaluate(internal(next)).velocity);
    for (size_t corner = 0; corner < endpointContacts.size(); ++corner) {
        const auto& point = endpointContacts[corner];
        if (!(point.gap >= -1e-9 &&
              (corner >= 2 || (std::abs(point.gap) <= 1e-9 && std::abs(point.speed) <= 1e-8)))) {
            throw std::runtime_error("Exponential support endpoint boundary or velocity rejected without commit");
        }
    }
    for (size_t capture = 0; capture < captures.size(); ++capture) {
        for (size_t axis = 0; axis < 2; ++axis) {
            captures[capture][axis] += balance.captureImpulses[capture][axis];
            if (!std::isfinite(captures[capture][axis])) {
                throw std::runtime_error("Nonfinite integrated capture impulse");
            }
        }
    }
    committed = std::move(next);
    residual = std::max(prefixResidual, trial.fixedPointDefect);
    updates = chargedUpdates + static_cast<int>(trial.changes.size());
    workError = std::abs(workDefect);
    angularError = std::abs(angularDefect);
    dampingWork = damping;
    contactWork = prefix.impactWork;
    normalImpulse = normal;
    captureCoupleImpulse = captureCouple + balance.captureCoupleImpulse;
    captureImpulses = std::move(captures);
    lastEventFraction = fraction;
    lastImpactWork = prefix.impactWork;
    pathAuditCells = prefix.pathCells + certificate.cells;
}

// Keep the rejected native event available to independent trajectory audits.
// This trace is written before the reaction gate, not from installed state.
inline void traceSupportHandoff(double dt, double fraction, int predictionUpdates,
                                int eventUpdates, const std::vector<double>& impulses,
                                const std::vector<implicit_planar::Body>& before,
                                const std::vector<implicit_planar::Body>& after,
                                const SupportPrefixBalance* prefix = nullptr) {
    const char* path = std::getenv("SPARK_SUPPORT_HANDOFF");
    if (!path) {
        return;
    }
    FILE* file = std::fopen(path, "w");
    if (!file) {
        std::fprintf(stderr, "Could not write SPARK_SUPPORT_HANDOFF trace\n");
        return;
    }
    std::fprintf(file, "{\"dt\":%.17g,\"fraction\":%.17g,\"predictionUpdates\":%d,"
                       "\"eventUpdates\":%d,\"impulse\":[", dt, fraction, predictionUpdates, eventUpdates);
    for (size_t corner = 0; corner < impulses.size(); ++corner) {
        std::fprintf(file, corner == 0 ? "%.17g" : ",%.17g", impulses[corner]);
    }
    const auto writeBodies = [file](const auto& bodies) {
        for (size_t index = 0; index < bodies.size(); ++index) {
            const auto& body = bodies[index];
            std::fprintf(file, "%s{\"mass\":%.17g,\"inertia\":%.17g,"
                               "\"q\":[%.17g,%.17g,%.17g],\"v\":[%.17g,%.17g,%.17g]}",
                         index == 0 ? "" : ",", body.mass, body.inertia,
                         body.q[0], body.q[1], body.q[2], body.v[0], body.v[1], body.v[2]);
        }
    };
    std::fprintf(file, "],\"before\":[");
    writeBodies(before);
    std::fprintf(file, "],\"after\":[");
    writeBodies(after);
    std::fprintf(file, "]");
    if (prefix) {
        std::fprintf(file, ",\"prefix\":{\"startEnergyJ\":%.17g,\"startLinearMomentumNs\":[%.17g,%.17g],"
                           "\"startAngularMomentum\":%.17g,\"dampingWorkJ\":%.17g,\"impactWorkJ\":%.17g,"
                           "\"impactImpulseNs\":%.17g,\"angularImpulse\":%.17g,\"pathCells\":%zu}",
                     prefix->startEnergy, prefix->startLinearMomentum[0], prefix->startLinearMomentum[1],
                     prefix->startAngularMomentum, prefix->dampingWork, prefix->impactWork,
                     prefix->impactImpulse, prefix->angularImpulse, prefix->pathCells);
    }
    std::fprintf(file, "}\n");
    std::fclose(file);
}

inline void ContactWorld::stepSupportOnset(double dt, double seed,
                                          const std::array<bool, 4>& simultaneous,
                                          int predictionUpdates, bool initialEvent) {
    if (!simultaneous[0] || !simultaneous[1] || simultaneous[2] || simultaneous[3]) {
        throw std::invalid_argument("Support transition requires simultaneous lower-face contact");
    }
    const bool exponential = supportDiagnostic == SupportDiagnostic::ExponentialContinuation ||
                             supportDiagnostic == SupportDiagnostic::ExponentialRelease ||
                             supportOnset == SupportOnset::Exponential;
    const bool supportPrefixOnly = supportDiagnostic == SupportDiagnostic::Prefix || exponential;
    constexpr size_t contactCount = 4;
    const size_t count = forest.coordinates.dimension();
    const size_t offset = internalSize();
    const double supportMass = definition.bodies[definition.supportBody].mass;
    auto source = definition;
    source.bodies = physicalBodies(committed);
    const SupportHamiltonian supported(source, forest.joints, SupportAdmission::TrialCoordinates);
    const auto reference = supportPrefixOnly ? std::vector<double>{} : supported.initialState();
    const auto event = canonical_event::solvePhases(
        committed, contactCount, reference, 0, dt, seed, 20 - predictionUpdates, initialEvent,
        [this, dt](const auto& state, const auto& reaction) {
            return evaluate(state, reaction, dt);
        },
        [this, dt](const auto& start, const auto& states, const auto& forces) {
            return evaluateStages(start, states, forces, dt);
        },
        [supportPrefixOnly, &supported](const auto& start, const auto& states, const auto&) {
            if (supportPrefixOnly) {
                return std::array<SupportEvaluation, director_planar::GaussTableau::stages>{};
            }
            return supported.evaluateStages(start, states, true);
        },
        [this, supportPrefixOnly](const auto& state) {
            if (supportPrefixOnly) {
                return std::vector<double>{};
            }
            auto definition = this->definition;
            definition.bodies = physicalBodies(state);
            const SupportHamiltonian chart(definition, forest.joints, SupportAdmission::TrialCoordinates);
            return chart.initialState();
        },
        [this, supportPrefixOnly, &supported](const auto& state) {
            if (supportPrefixOnly) {
                return std::vector<double>{};
            }
            return canonicalState(supported.bodies(state));
        },
        [this, count, offset](const auto& state, const auto& impulse) {
            auto after = state;
            const auto points = contacts(state, forest.evaluate(internal(state)).velocity);
            for (size_t corner = 0; corner < contactCount; ++corner) {
                for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                    after[count + coordinate] += points[corner].row[coordinate] * impulse[corner];
                }
                after[offset + 2] += impulse[corner];
            }
            return after;
        },
        [this, dt, supportMass](const auto& before, const auto& after, const auto& impulse) {
            const auto pre = contacts(before, forest.evaluate(internal(before)).velocity);
            const auto post = contacts(after, forest.evaluate(internal(after)).velocity);
            std::vector<double> law(contactCount + 1);
            for (size_t corner = 0; corner < contactCount; ++corner) {
                law[corner] = corner < 2
                    ? std::min(impulse[corner] / supportMass, post[corner].speed)
                    : impulse[corner] / supportMass;
            }
            law[contactCount] = pre[0].gap / dt;
            return law;
        },
        [](const auto&, const auto&, const auto&, const auto&, double) {
            return std::vector<double>{};
        },
        [this](const auto& increments, const auto& defect, double step) {
            return norm(increments, defect, step);
        },
        [&supported, &reference](const auto& increments, const auto& equations, double step) {
            const size_t size = reference.size();
            if (size == 0) {
                // A prefix-only trial has no post-impact equations to map.
                return 0.0;
            }
            double maximum = 0;
            for (int stage = 0; stage < director_planar::GaussTableau::stages; ++stage) {
                auto state = reference;
                std::vector<double> defect(size);
                for (size_t component = 0; component < size; ++component) {
                    state[component] += step * increments[stage * size + component];
                    defect[component] = equations[stage * size + component];
                }
                maximum = std::max(maximum, supported.physicalNorm(state, defect, step));
            }
            return maximum;
        });

    if (supportPrefixOnly) {
        const std::vector<double> zero(contactCount, 0);
        const auto pre = contacts(event.eventBefore, forest.evaluate(internal(event.eventBefore)).velocity);
        const auto post = contacts(event.eventAfter, forest.evaluate(internal(event.eventAfter)).velocity);
        const double duration = dt * event.fraction;
        double impactWork = 0;
        double normal = 0;
        double torque = 0;
        for (size_t corner = 0; corner < contactCount; ++corner) {
            const double impulse = event.impulse[corner];
            if (pre[corner].gap < -1e-9 || impulse < -1e-8 ||
                (corner < 2 && (std::abs(pre[corner].gap) > 1e-9 || std::abs(post[corner].speed) > 1e-8)) ||
                (corner >= 2 && std::abs(impulse) > 1e-8)) {
                throw std::runtime_error("Support prefix impact geometry rejected without commit");
            }
            impactWork += .5 * (pre[corner].speed + post[corner].speed) * impulse;
            normal += impulse;
            torque -= pre[corner].worldZ * impulse;
        }
        double damping = 0;
        double couple = 0;
        std::vector<Pair<double>> captures(definition.captures.size(), {0, 0});
        const director_planar::GaussTableau table;
        for (int stage = 0; stage < table.stages; ++stage) {
            const auto& value = event.beforeStages[stage];
            const double weight = duration * table.weights[stage];
            damping += weight * value.dampingPower;
            torque += weight * (value.externalTorque + value.captureCouple);
            couple += weight * value.captureCouple;
            for (size_t capture = 0; capture < captures.size(); ++capture) {
                for (size_t axis = 0; axis < 2; ++axis) {
                    captures[capture][axis] += weight * value.captureForces[capture][axis];
                }
            }
        }
        const double startEnergy = evaluate(committed, zero, dt).energy;
        const double preEnergy = evaluate(event.eventBefore, zero, dt).energy;
        const double postEnergy = evaluate(event.eventAfter, zero, dt).energy;
        const double work = std::abs(preEnergy - startEnergy - damping);
        const double jump = std::abs(postEnergy - preEnergy - impactWork);
        const double angular = std::abs(angularMomentum(event.eventAfter) - angularMomentum(committed) - torque);
        const double linear = std::hypot(event.eventAfter[offset + 2] - committed[offset + 2] -
                                            duration * mass() * definition.gravity - normal,
                                        event.eventAfter[offset + 3] - committed[offset + 3]);
        if (!(work <= 1e-6 && jump <= 1e-6 && impactWork <= 1e-6 && damping <= 0 &&
              angular <= 1e-8 && linear <= 1e-8)) {
            throw std::runtime_error("Support prefix physical audit rejected without commit");
        }
        const auto cells = auditPath(committed, event.beforeStages, duration);
        const SupportPrefixBalance prefix{startEnergy, {committed[offset + 2], committed[offset + 3]},
                                           angularMomentum(committed), damping, impactWork, normal, torque, cells};
        if (std::getenv("SPARK_SUPPORT_HANDOFF")) {
            traceSupportHandoff(dt, event.fraction, predictionUpdates, event.updates, event.impulse,
                                physicalBodies(event.eventBefore), physicalBodies(event.eventAfter), &prefix);
        }
        std::fprintf(stderr, "support_prefix_audit workErrorJ=%.17g jumpErrorJ=%.17g angularError=%.17g "
                             "linearErrorNs=%.17g residual=%.17g fraction=%.17g pathCells=%zu updates=%d\n",
                      work, jump, angular, linear, event.residual, event.fraction, cells,
                      predictionUpdates + event.updates);
        if (exponential) {
            continueExponentialSupport(dt, event.fraction, event.eventAfter, prefix, couple,
                                       std::move(captures), predictionUpdates + event.updates, event.residual);
            return;
        }
        throw std::runtime_error("Support prefix audited without continuation or commit");
    }

    // The chart is merely an alternative coordinate representation of the
    // physical post-impact state. It cannot discard a residual normal velocity
    // or relocate a point in order to make the handoff compatible.
    auto handoff = definition;
    handoff.bodies = physicalBodies(event.eventAfter);
    const SupportHamiltonian admitted(handoff, forest.joints);
    const auto postStart = admitted.initialState();
    const auto original = handoff.bodies;
    const auto mapped = supported.bodies(postStart);
    if (std::getenv("SPARK_SUPPORT_HANDOFF")) {
        traceSupportHandoff(dt, event.fraction, predictionUpdates, event.updates, event.impulse,
                            physicalBodies(event.eventBefore), original);
    }
    double handoffError = 0;
    for (size_t body = 0; body < original.size(); ++body) {
        for (int axis = 0; axis < 3; ++axis) {
            handoffError = std::max({handoffError,
                std::abs(mapped[body].q[axis] - original[body].q[axis]),
                std::abs(mapped[body].v[axis] - original[body].v[axis])});
        }
    }
    const std::vector<double> zero(contactCount, 0);
    const double handoffEnergy = std::abs(supported.evaluate(postStart).energy -
                                         evaluate(event.eventAfter, zero, dt).energy);
    const auto pre = contacts(event.eventBefore, forest.evaluate(internal(event.eventBefore)).velocity);
    const auto post = contacts(event.eventAfter, forest.evaluate(internal(event.eventAfter)).velocity);
    double impact = 0;
    double normal = 0;
    double torque = 0;
    for (size_t corner = 0; corner < contactCount; ++corner) {
        impact += .5 * (pre[corner].speed + post[corner].speed) * event.impulse[corner];
        normal += event.impulse[corner];
        torque -= pre[corner].worldZ * event.impulse[corner];
        if (pre[corner].gap < -1e-9 || event.impulse[corner] < -1e-8 ||
            (corner < 2 && (std::abs(pre[corner].gap) > 1e-9 || std::abs(post[corner].speed) > 1e-8))) {
            throw std::runtime_error("Support onset original impact rows rejected without commit");
        }
    }
    const double jumpEnergy = evaluate(event.eventAfter, zero, dt).energy -
                               evaluate(event.eventBefore, zero, dt).energy;
    double damping = 0;
    double couple = 0;
    double minimumNormal = INFINITY;
    std::vector<Pair<double>> captures(definition.captures.size(), {0, 0});
    const director_planar::GaussTableau table;
    for (int stage = 0; stage < table.stages; ++stage) {
        const auto& before = event.beforeStages[stage];
        const auto& after = event.afterStages[stage];
        const double preWeight = dt * event.fraction * table.weights[stage];
        const double postWeight = dt * (1 - event.fraction) * table.weights[stage];
        damping += preWeight * before.dampingPower + postWeight * after.dampingPower;
        couple += preWeight * before.captureCouple + postWeight * after.captureCouple;
        torque += preWeight * (before.externalTorque + before.captureCouple) +
                  postWeight * (after.externalTorque + after.captureCouple + after.supportTorque);
        for (double force : after.normalForces) {
            minimumNormal = std::min(minimumNormal, force);
            normal += postWeight * force;
        }
        for (size_t capture = 0; capture < captures.size(); ++capture) {
            for (int axis = 0; axis < 2; ++axis) {
                captures[capture][axis] += preWeight * before.captureForces[capture][axis] +
                                           postWeight * after.captureForces[capture][axis];
            }
        }
    }
    const double beforeEnergy = evaluate(committed, zero, dt).energy;
    const double afterEnergy = evaluate(event.state, zero, dt).energy;
    const double work = std::abs(afterEnergy - beforeEnergy - damping - impact);
    const double angular = std::abs(angularMomentum(event.state) - angularMomentum(committed) - torque);
    const double linear = std::hypot(event.state[offset + 2] - committed[offset + 2] -
                                      dt * mass() * definition.gravity - normal,
                                    event.state[offset + 3] - committed[offset + 3]);
    if (std::getenv("SPARK_CANONICAL_TRACE")) {
        std::fprintf(stderr, "support_onset_audit handoffError=%.17g handoffEnergyJ=%.17g "
                             "workErrorJ=%.17g angularError=%.17g linearErrorNs=%.17g minimumNormalN=%.17g\n",
                     handoffError, handoffEnergy, work, angular, linear, minimumNormal);
    }
    if (!std::isfinite(work) || !std::isfinite(angular) || !std::isfinite(linear) ||
        handoffError > 1e-10 || handoffEnergy > 1e-6 || std::abs(jumpEnergy - impact) > 1e-6 ||
        impact > 1e-6 || damping > 0 || work > 1e-6 || angular > 1e-8 || linear > 1e-8 ||
        minimumNormal < 0 || afterEnergy - beforeEnergy > 1) {
        throw std::runtime_error("Support onset physical/reaction audit rejected without commit");
    }
    const size_t preCells = auditPath(committed, event.beforeStages, dt * event.fraction);
    const collocation_path::Polynomial trajectory(postStart, event.afterStages, dt * (1 - event.fraction));
    const size_t postCells = trajectory.requireNonpenetration(
        [&supported](const auto& state) { return supported.gaps(state); }, 1e-9);
    committed = event.state;
    residual = event.residual;
    updates = predictionUpdates + event.updates;
    workError = work;
    angularError = angular;
    dampingWork = damping;
    contactWork = impact;
    normalImpulse = normal;
    captureCoupleImpulse = couple;
    captureImpulses = std::move(captures);
    lastEventFraction = event.fraction;
    lastImpactWork = impact;
    pathAuditCells = preCells + postCells;
}

} // namespace reduced_planar
