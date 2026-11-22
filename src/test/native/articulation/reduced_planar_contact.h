// Common reduced forest, centroid dynamics and algebraic normal forces. Opt-in
// single-onset trials solve a normal impulse and both continuous-force intervals
// together. The historical predictive law remains available with its impact defect.
#pragma once

#include "canonical_contact_trial.h"
#include "canonical_event_trial.h"
#include "collocation_path.h"
#include "hamiltonian_line_integral.h"
#include "reduced_planar.h"
#include "planar_support_hamiltonian.h"

namespace reduced_planar {

struct ContactEvaluation : Evaluation {
    double contactPower = 0;
    double externalTorque = 0;
    double normalForce = 0;
    double centroidSpeed = 0;
};

enum class SupportDiagnostic { None, Prefix, ExponentialContinuation, ExponentialRelease };
enum class SupportOnset { Gauss, Exponential };
struct SupportPrefixBalance;

class ContactWorld {
    World forest;
    implicit_planar::World definition;
    std::vector<double> committed;
    bool resolveSingleOnset = false;
    bool lineIntegral = false;
    bool supportChart = false;
    SupportDiagnostic supportDiagnostic;
    SupportOnset supportOnset;

    void stepSupportOnset(double dt, double seed, const std::array<bool, 4>& simultaneous,
                          int predictionUpdates, bool initialEvent);
    void continueExponentialSupport(double dt, double fraction, const std::vector<double>& start,
                                    const SupportPrefixBalance& prefix, double captureCouple,
                                    std::vector<Pair<double>> captures, int chargedUpdates, double prefixResidual);
    void stepPersistentExponentialSupport(double dt);
    [[noreturn]] void traceFreeAfterSupport(double dt, double releaseTime,
                                          const std::vector<implicit_planar::Body>& handoff,
                                          Pair<double> handoffNormals,
                                          const SupportPrefixBalance& prefix, int chargedUpdates,
                                          double prefixResidual);

    std::vector<implicit_planar::Body> physicalBodies(const std::vector<double>& state) const {
        auto result = forest.bodies(internal(state));
        const size_t offset = internalSize();
        for (auto& body : result) {
            for (int axis = 0; axis < 2; ++axis) {
                body.q[axis] += state[offset + axis] - forest.center[axis];
                body.v[axis] += (state[offset + 2 + axis] - forest.linearMomentum[axis]) / mass();
            }
        }
        return result;
    }

    std::vector<double> canonicalState(const std::vector<implicit_planar::Body>& bodies) const {
        auto source = definition;
        source.bodies = bodies;
        const World rebuilt(unforced(source), forest.joints);
        auto result = rebuilt.canonical;
        result.insert(result.end(), {rebuilt.center[0], rebuilt.center[1],
                                      rebuilt.linearMomentum[0], rebuilt.linearMomentum[1]});
        return result;
    }

    size_t internalSize() const {
        return forest.canonical.size();
    }

    std::vector<double> internal(const std::vector<double>& state) const {
        return {state.begin(), state.begin() + internalSize()};
    }

    double mass() const {
        return forest.coordinates.mass();
    }

    struct Contact {
        double gap;
        double speed;
        double worldZ;
        std::vector<double> row;
    };

    std::array<Contact, 4> contacts(const std::vector<double>& state,
                                     const std::vector<double>& speed) const {
        const size_t count = forest.coordinates.dimension();
        const auto local = internal(state);
        const auto geometry = forest.coordinates.geometry(local);
        std::array<Contact, 4> result;
        for (int corner = 0; corner < 4; ++corner) {
            const auto point = forest.coordinates.localPoint(
                geometry, definition.supportBody, definition.corner(corner));
            const auto worldPoint = rotate(point, state[0]);
            const auto jacobian = forest.coordinates.pointJacobian(
                geometry, definition.supportBody, definition.corner(corner));
            auto& value = result[corner];
            value.gap = state[internalSize()] + worldPoint[0] - definition.floor;
            value.worldZ = state[internalSize() + 1] + worldPoint[1];
            value.speed = state[internalSize() + 2] / mass();
            value.row.resize(count);
            for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                value.row[coordinate] = rotate(jacobian[coordinate], state[0])[0];
                value.speed += value.row[coordinate] * speed[coordinate];
            }
        }
        return result;
    }

    ContactEvaluation evaluate(const std::vector<double>& state,
                                const std::vector<double>& reaction,
                                double dt) const {
        const auto local = internal(state);
        ContactEvaluation value;
        static_cast<Evaluation&>(value) = forest.evaluate(local);
        const size_t offset = internalSize();
        const size_t count = forest.coordinates.dimension();
        value.rate.resize(offset + 4, 0);
        value.energy -= dot(forest.linearMomentum, forest.linearMomentum) / (2 * mass());
        value.energy += (state[offset + 2] * state[offset + 2] +
                         state[offset + 3] * state[offset + 3]) / (2 * mass()) -
                        mass() * definition.gravity * state[offset];
        value.rate[offset] = state[offset + 2] / mass();
        value.centroidSpeed = value.rate[offset];
        value.rate[offset + 1] = state[offset + 3] / mass();
        value.rate[offset + 2] = mass() * definition.gravity;
        value.externalTorque = -state[offset + 1] * mass() * definition.gravity;
        if (definition.support) {
            const double supportMass = definition.bodies[definition.supportBody].mass;
            const auto points = contacts(state, value.velocity);
            for (int corner = 0; corner < 4; ++corner) {
                const auto& point = points[corner];
                const double force = supportMass * reaction[corner] / dt;
                for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                    value.rate[count + coordinate] += point.row[coordinate] * force;
                }
                value.rate[offset + 2] += force;
                value.contactPower += point.speed * force;
                value.normalForce += force;
                value.externalTorque -= point.worldZ * force;
            }
        }
        return value;
    }

    std::vector<double> gradient(const std::vector<double>& state) const {
        const size_t count = forest.coordinates.dimension();
        const auto value = forest.evaluate(internal(state), nullptr, true);
        std::vector<double> result(state.size(), 0);
        for (size_t coordinate = 0; coordinate < count; ++coordinate) {
            result[coordinate] = -value.rate[count + coordinate];
            result[count + coordinate] = value.rate[coordinate];
        }
        const size_t offset = internalSize();
        result[offset] = -mass() * definition.gravity;
        result[offset + 2] = state[offset + 2] / mass();
        result[offset + 3] = state[offset + 3] / mass();
        return result;
    }

    auto evaluateStages(const std::vector<double>& start,
                        const std::array<std::vector<double>, director_planar::GaussTableau::stages>& states,
                        const std::array<std::vector<double>, director_planar::GaussTableau::stages>& forces,
                        double dt) const {
        std::array<ContactEvaluation, director_planar::GaussTableau::stages> result;
        if (!lineIntegral) {
            for (int stage = 0; stage < director_planar::GaussTableau::stages; ++stage) {
                result[stage] = evaluate(states[stage], forces[stage], dt);
            }
            return result;
        }
        static const hamiltonian_line_integral::Projection projection;
        const auto gradients = projection.gradients(start, states,
            [this](const auto& state) { return gradient(state); });
        const size_t count = forest.coordinates.dimension();
        const size_t offset = internalSize();
        for (int stage = 0; stage < director_planar::GaussTableau::stages; ++stage) {
            const auto& state = states[stage];
            const auto& projected = gradients[stage];
            const std::vector<double> port(projected.begin() + count, projected.begin() + offset);
            auto damped = forest.evaluate(internal(state), &port);
            const auto conservative = forest.evaluate(internal(state), nullptr, true);
            auto& value = result[stage];
            static_cast<Evaluation&>(value) = damped;
            value.velocity = port;
            value.rate.resize(state.size(), 0);
            for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                value.rate[coordinate] = port[coordinate];
                value.rate[count + coordinate] = -projected[coordinate] +
                    (damped.rate[count + coordinate] - conservative.rate[count + coordinate]);
            }
            value.rate[offset] = projected[offset + 2];
            value.rate[offset + 1] = projected[offset + 3];
            value.rate[offset + 2] = -projected[offset];
            value.rate[offset + 3] = -projected[offset + 1];
            value.centroidSpeed = value.rate[offset];
            value.energy = evaluate(state, std::vector<double>(definition.support ? 4 : 0, 0), dt).energy;
            value.externalTorque = -state[offset + 1] * mass() * definition.gravity;
            if (definition.support) {
                const auto points = contacts(state, port);
                const double supportMass = definition.bodies[definition.supportBody].mass;
                for (int corner = 0; corner < 4; ++corner) {
                    const auto& point = points[corner];
                    const double force = supportMass * forces[stage][corner] / dt;
                    const double speed = point.speed - state[offset + 2] / mass() + value.centroidSpeed;
                    for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                        value.rate[count + coordinate] += point.row[coordinate] * force;
                    }
                    value.rate[offset + 2] += force;
                    value.contactPower += speed * force;
                    value.normalForce += force;
                    value.externalTorque -= point.worldZ * force;
                }
            }
        }
        return result;
    }

    double norm(const std::vector<double>& increment,
                 const std::vector<double>& residual,
                 double dt) const {
        return normFrom(committed, increment, residual, dt);
    }

    double normFrom(const std::vector<double>& before, const std::vector<double>& increment,
                    const std::vector<double>& residual, double dt) const {
        if (!std::isfinite(implicit_planar::norm(residual))) {
            return INFINITY;
        }
        const size_t count = forest.coordinates.dimension();
        const size_t size = before.size();
        const size_t contacts = definition.support ? 4 : 0;
        const size_t stride = size + contacts;
        double result = 0;
        for (int stage = 0; stage < director_planar::GaussTableau::stages; ++stage) {
            auto state = before;
            for (size_t component = 0; component < size; ++component) {
                state[component] += dt * increment[stage * stride + component];
            }
            const auto geometry = forest.coordinates.geometry(internal(state));
            std::vector<double> load(count);
            for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                load[coordinate] = dt * residual[stage * stride + count + coordinate];
            }
            const auto delta = implicit_planar::linear(forest.coordinates.inertia(geometry), load);
            const Pair<double> centroidKinematic = {
                residual[stage * stride + internalSize()],
                residual[stage * stride + internalSize() + 1]
            };
            const Pair<double> centroidDynamic = {
                dt * residual[stage * stride + internalSize() + 2] / mass(),
                dt * residual[stage * stride + internalSize() + 3] / mass()
            };
            for (size_t body = 0; body < definition.bodies.size(); ++body) {
                Pair<double> kinematic{0, 0};
                Pair<double> dynamic{0, 0};
                double angularKinematic = 0;
                double angularDynamic = 0;
                for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                    for (int axis = 0; axis < 2; ++axis) {
                        kinematic[axis] += geometry.linearJacobian[body][coordinate][axis] *
                                           residual[stage * stride + coordinate];
                        dynamic[axis] += geometry.linearJacobian[body][coordinate][axis] * delta[coordinate];
                    }
                    angularKinematic += geometry.angularJacobian[body][coordinate] *
                                        residual[stage * stride + coordinate];
                    angularDynamic += geometry.angularJacobian[body][coordinate] * delta[coordinate];
                }
                kinematic = rotate(kinematic, state[0]);
                dynamic = rotate(dynamic, state[0]);
                result = std::max({result,
                    std::hypot(kinematic[0] + centroidKinematic[0], kinematic[1] + centroidKinematic[1]),
                    std::hypot(dynamic[0] + centroidDynamic[0], dynamic[1] + centroidDynamic[1]),
                    std::abs(angularKinematic), std::abs(angularDynamic)});
            }
            for (size_t contact = 0; contact < contacts; ++contact) {
                result = std::max(result, std::abs(residual[stage * stride + size + contact]));
            }
        }
        return result;
    }

    double angularMomentum(const std::vector<double>& state) const {
        const size_t offset = internalSize();
        return state[forest.coordinates.dimension()] +
               state[offset] * state[offset + 3] - state[offset + 1] * state[offset + 2];
    }

    template <class Evaluations>
    size_t auditPath(const std::vector<double>& start, const Evaluations& stages,
                      double duration) const {
        if (!resolveSingleOnset || !definition.support) {
            return 0;
        }
        const collocation_path::Polynomial trajectory(start, stages, duration);
        return trajectory.requireNonpenetration(
            [this](const std::vector<collocation_path::Enclosure>& state) {
                using collocation_path::Enclosure;
                const auto geometry = forest.coordinates.geometry(state);
                std::array<Enclosure, 4> gaps;
                for (int corner = 0; corner < 4; ++corner) {
                    const auto local = forest.coordinates.localPoint(
                        geometry, definition.supportBody, definition.corner(corner));
                    gaps[corner] = state[internalSize()] + rotate(local, state[0])[0] -
                                   Enclosure(definition.floor);
                }
                return gaps;
            }, 1e-9);
    }

    static implicit_planar::World unforced(implicit_planar::World source) {
        source.support = false;
        source.gravity = 0;
        return source;
    }

public:
    double residual = 0;
    double workError = 0;
    double angularError = 0;
    double dampingWork = 0;
    double contactWork = 0;
    double normalImpulse = 0;
    double captureCoupleImpulse = 0;
    std::vector<Pair<double>> captureImpulses;
    int updates = 0;
    double lastEventFraction = 0;
    double lastImpactWork = 0;
    size_t pathAuditCells = 0;

    explicit ContactWorld(implicit_planar::World source,
                          std::vector<director_planar::Prismatic> joints = {},
                          bool singleOnset = false, bool useLineIntegral = false,
                          bool useSupportChart = false, SupportDiagnostic diagnostic = SupportDiagnostic::None,
                          SupportOnset onset = SupportOnset::Gauss)
        : forest(unforced(source), std::move(joints)), definition(std::move(source)),
          resolveSingleOnset(singleOnset), lineIntegral(useLineIntegral), supportChart(useSupportChart),
          supportDiagnostic(diagnostic), supportOnset(onset) {
        definition.validate(1. / 60);
        committed = forest.canonical;
        committed.insert(committed.end(), {forest.center[0], forest.center[1],
                                            forest.linearMomentum[0], forest.linearMomentum[1]});
    }

    void step(double dt) {
        definition.validate(dt);
        if (supportOnset == SupportOnset::Exponential && !(dt == 1. / 60 && forest.joints.empty() &&
                                                         supportChart && resolveSingleOnset)) {
            throw std::invalid_argument("Exponential onset requires one 60 Hz step with free planar bodies");
        }
        const size_t contacts = definition.support ? 4 : 0;
        std::array<double, 4> limits{};
        if (definition.support) {
            const auto points = this->contacts(committed, forest.evaluate(internal(committed)).velocity);
            for (size_t corner = 0; corner < contacts; ++corner) {
                limits[corner] = std::max(0., points[corner].gap) / dt;
            }
            if (resolveSingleOnset) {
                int incoming = -1;
                std::array<bool, 4> touching{};
                for (size_t corner = 0; corner < contacts; ++corner) {
                    touching[corner] = std::abs(points[corner].gap) <= 1e-10;
                    if (touching[corner] && points[corner].speed < -1e-8) {
                        incoming = int(corner);
                    }
                }
                if (incoming >= 0) {
                    stepOnset(dt, 0, incoming, touching, 0, true);
                    return;
                }
                if (supportOnset == SupportOnset::Exponential &&
                    std::any_of(touching.begin(), touching.end(), [](bool value) { return value; })) {
                    if (touching[0] && touching[1] && !touching[2] && !touching[3] &&
                        std::abs(points[0].speed) <= 1e-10 && std::abs(points[1].speed) <= 1e-10 &&
                        points[2].gap > 0 && points[3].gap > 0) {
                        stepPersistentExponentialSupport(dt);
                        return;
                    }
                    throw std::runtime_error("Exponential support requires a compatible two-corner face");
                }
            }
        }
        // An opt-in single-onset branch is selected by geometry, never by a
        // scene identifier. A preceding free trial predicts an event only;
        // its updates count against the same twenty-update world budget.
        if (resolveSingleOnset && definition.support &&
            *std::min_element(limits.begin(), limits.end()) > 1e-10 / dt) {
            const auto free = canonical_contact::solve(
                committed, contacts, dt,
                [this, dt, contacts](const auto& state, const auto&) {
                    return evaluate(state, std::vector<double>(contacts, 0), dt);
                },
                [](const auto&, const auto& reactions) { return reactions; },
                [this](const auto& increment, const auto& residual, double step) {
                    return norm(increment, residual, step);
                });
            const auto endpoint = this->contacts(free.state, forest.evaluate(internal(free.state)).velocity);
            double seed = 1;
            int first = -1;
            std::array<double, 4> crossingFractions{};
            crossingFractions.fill(INFINITY);
            for (size_t corner = 0; corner < contacts; ++corner) {
                if (endpoint[corner].gap <= 0) {
                    const double initialGap = dt * limits[corner];
                    const double fraction = initialGap / (initialGap - endpoint[corner].gap);
                    crossingFractions[corner] = fraction;
                    if (fraction < seed) {
                        seed = fraction;
                        first = int(corner);
                    }
                }
            }
            if (first >= 0) {
                std::array<bool, 4> simultaneous{};
                for (size_t corner = 0; corner < contacts; ++corner) {
                    simultaneous[corner] = std::abs(crossingFractions[corner] - seed) <= 1e-10;
                }
                stepOnset(dt, seed, first, simultaneous, free.updates);
                return;
            }
            // No onset predicted: do not re-solve with premature predictive
            // forces. Audit and commit the same freely falling trial once.
            acceptSmooth(free, dt);
            return;
        }
        const auto trial = canonical_contact::solve(
            committed, contacts, dt,
            [this, dt](const auto& state, const auto& reaction) {
                return evaluate(state, reaction, dt);
            },
            [this, limits, contacts](const auto& state, const auto& reaction) {
                std::vector<double> values(contacts);
                if (contacts == 0) {
                    return values;
                }
                const auto points = this->contacts(state, forest.evaluate(internal(state)).velocity);
                for (size_t corner = 0; corner < contacts; ++corner) {
                    values[corner] = std::min(reaction[corner], points[corner].speed + limits[corner]);
                }
                return values;
            },
            [this](const auto& increment, const auto& residual, double step) {
                return norm(increment, residual, step);
            });
        acceptSmooth(trial, dt);
    }

private:
    template <class Trial>
    void acceptSmooth(const Trial& trial, double dt) {
        const size_t contacts = definition.support ? 4 : 0;
        const director_planar::GaussTableau table;
        double damping = 0;
        double contact = 0;
        double torque = 0;
        double normal = 0;
        double couple = 0;
        std::vector<Pair<double>> captures(definition.captures.size(), {0, 0});
        for (int stage = 0; stage < table.stages; ++stage) {
            const auto& value = trial.stages[stage];
            const double weight = dt * table.weights[stage];
            damping += weight * value.dampingPower;
            contact += weight * value.contactPower;
            torque += weight * (value.externalTorque + value.captureCouple);
            normal += weight * value.normalForce;
            couple += weight * value.captureCouple;
            for (size_t capture = 0; capture < captures.size(); ++capture) {
                for (int axis = 0; axis < 2; ++axis) {
                    captures[capture][axis] += weight * value.captureForces[capture][axis];
                }
            }
        }
        const std::vector<double> zero(contacts, 0);
        const double before = evaluate(committed, zero, dt).energy;
        const double after = evaluate(trial.state, zero, dt).energy;
        const double work = std::abs(after - before - damping - contact);
        const double angular = std::abs(angularMomentum(trial.state) - angularMomentum(committed) - torque);
        if (!std::isfinite(work) || !std::isfinite(angular) || work > 1e-6 || angular > 1e-8 ||
            damping > 0 || contact > 1e-6 || after - before > 1) {
            throw std::runtime_error("Common contact physical audit rejected without commit");
        }
        const size_t cells = auditPath(committed, trial.stages, dt);
        committed = trial.state;
        residual = trial.residual;
        updates = trial.updates;
        workError = work;
        angularError = angular;
        dampingWork = damping;
        contactWork = contact;
        normalImpulse = normal;
        captureCoupleImpulse = couple;
        captureImpulses = std::move(captures);
        lastEventFraction = 0;
        lastImpactWork = 0;
        pathAuditCells = cells;
    }

    void stepOnset(double dt, double seed, int first,
                   const std::array<bool, 4>& simultaneous, int predictionUpdates,
                   bool initialEvent = false) {
        if (supportChart) {
            stepSupportOnset(dt, seed, simultaneous, predictionUpdates, initialEvent);
            return;
        }
        constexpr size_t contactCount = 4;
        const size_t count = forest.coordinates.dimension();
        const size_t offset = internalSize();
        const double supportMass = definition.bodies[definition.supportBody].mass;
        const auto event = canonical_event::solve(
            committed, contactCount, dt, seed, 20 - predictionUpdates, initialEvent,
            [this, dt](const auto& state, const auto& reaction) {
                return evaluate(state, reaction, dt);
            },
            [this, dt](const auto& start, const auto& states, const auto& forces) {
                return evaluateStages(start, states, forces, dt);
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
            [this, dt, first, supportMass, simultaneous](const auto& before, const auto& after,
                                                  const auto& impulse) {
                const auto pre = contacts(before, forest.evaluate(internal(before)).velocity);
                const auto post = contacts(after, forest.evaluate(internal(after)).velocity);
                std::vector<double> residual(contactCount + 1);
                for (size_t corner = 0; corner < contactCount; ++corner) {
                    // Membership is fixed throughout a trial: changing it when
                    // a Newton perturbation crosses g=epsilon makes the event
                    // equations discontinuous. Validate actual event geometry
                    // for every retained row before committing the trial.
                    residual[corner] = simultaneous[corner]
                        ? std::min(impulse[corner] / supportMass, post[corner].speed)
                        : impulse[corner] / supportMass;
                }
                residual[contactCount] = pre[first].gap / dt;
                return residual;
            },
            [this](const auto& eventState, const auto& state, const auto& reaction,
                    const auto& value, double duration) {
                const auto start = contacts(eventState, forest.evaluate(internal(eventState)).velocity);
                const auto now = contacts(state, value.velocity);
                std::vector<double> result(contactCount);
                for (size_t corner = 0; corner < contactCount; ++corner) {
                    result[corner] = std::min(reaction[corner],
                        now[corner].speed - state[internalSize() + 2] / mass() + value.centroidSpeed +
                        std::max(0., start[corner].gap) / duration);
                }
                return result;
            },
            [this](const auto& increment, const auto& residual, double step) {
                return norm(increment, residual, step);
            });
        if (const char* path = std::getenv("SPARK_EVENT_PATH")) {
            if (FILE* file = std::fopen(path, "w")) {
                auto vector = [&](const auto& values) {
                    std::fprintf(file, "[");
                    for (size_t component = 0; component < values.size(); ++component) {
                        std::fprintf(file, component ? ",%.17g" : "%.17g", values[component]);
                    }
                    std::fprintf(file, "]");
                };
                std::fprintf(file, "{\"dt\":%.17g,\"fraction\":%.17g,\"before\":", dt, event.fraction);
                vector(committed);
                std::fprintf(file, ",\"eventBefore\":");
                vector(event.eventBefore);
                std::fprintf(file, ",\"eventAfter\":");
                vector(event.eventAfter);
                std::fprintf(file, ",\"after\":");
                vector(event.state);
                for (int interval = 0; interval < 2; ++interval) {
                    std::fprintf(file, interval == 0 ? ",\"preRates\":[" : ",\"postRates\":[");
                    for (int stage = 0; stage < director_planar::GaussTableau::stages; ++stage) {
                        if (stage != 0) {
                            std::fprintf(file, ",");
                        }
                        vector(interval == 0 ? event.beforeStages[stage].rate : event.afterStages[stage].rate);
                    }
                    std::fprintf(file, "]");
                }
                std::fprintf(file, "}\n");
                std::fclose(file);
            }
        }
        const auto pre = contacts(event.eventBefore, forest.evaluate(internal(event.eventBefore)).velocity);
        const auto post = contacts(event.eventAfter, forest.evaluate(internal(event.eventAfter)).velocity);
        const std::vector<double> zero(contactCount, 0);
        const double impactEnergy = evaluate(event.eventAfter, zero, dt).energy -
                                    evaluate(event.eventBefore, zero, dt).energy;
        double impactWork = 0;
        double torque = 0;
        double normal = 0;
        for (size_t corner = 0; corner < contactCount; ++corner) {
            impactWork += .5 * (pre[corner].speed + post[corner].speed) * event.impulse[corner];
            torque -= pre[corner].worldZ * event.impulse[corner];
            normal += event.impulse[corner];
        }
        double damping = 0;
        double contact = impactWork;
        double couple = 0;
        std::vector<Pair<double>> captures(definition.captures.size(), {0, 0});
        const director_planar::GaussTableau table;
        for (int stage = 0; stage < table.stages; ++stage) {
            for (int interval = 0; interval < 2; ++interval) {
                const auto& value = interval == 0 ? event.beforeStages[stage] : event.afterStages[stage];
                const double weight = dt * table.weights[stage] *
                                      (interval == 0 ? event.fraction : 1 - event.fraction);
                damping += weight * value.dampingPower;
                contact += weight * value.contactPower;
                torque += weight * (value.externalTorque + value.captureCouple);
                normal += weight * value.normalForce;
                couple += weight * value.captureCouple;
                for (size_t capture = 0; capture < captures.size(); ++capture) {
                    for (int axis = 0; axis < 2; ++axis) {
                        captures[capture][axis] += weight * value.captureForces[capture][axis];
                    }
                }
            }
        }
        const double before = evaluate(committed, zero, dt).energy;
        const double after = evaluate(event.state, zero, dt).energy;
        const double work = std::abs(after - before - damping - contact);
        const double angular = std::abs(angularMomentum(event.state) - angularMomentum(committed) - torque);
        if (std::getenv("SPARK_CANONICAL_TRACE")) {
            std::fprintf(stderr, "canonical_event_audit energyBeforeJ=%.17g energyAfterJ=%.17g "
                                 "dampingJ=%.17g contactJ=%.17g impactWorkJ=%.17g impactEnergyJ=%.17g "
                                 "workErrorJ=%.17g angularError=%.17g\n",
                         before, after, damping, contact, impactWork, impactEnergy, work, angular);
        }
        if (!std::isfinite(work) || !std::isfinite(angular) || work > 1e-6 || angular > 1e-8 ||
            std::abs(impactEnergy - impactWork) > 1e-6 || impactWork > 1e-6 ||
            damping > 0 || contact > 1e-6 || after - before > 1) {
            throw std::runtime_error("Common onset physical audit rejected without commit");
        }
        const auto endpoint = contacts(event.state, forest.evaluate(internal(event.state)).velocity);
        for (size_t corner = 0; corner < contactCount; ++corner) {
            if (pre[corner].gap < -1e-9 || endpoint[corner].gap < -1e-9 ||
                (simultaneous[corner] && std::abs(pre[corner].gap) > 1e-9) ||
                event.impulse[corner] < -1e-8 ||
                (event.impulse[corner] > 1e-8 && std::abs(post[corner].speed) > 1e-8)) {
                throw std::runtime_error("Common onset boundary/restitution audit rejected without commit");
            }
        }
        const size_t cells = auditPath(committed, event.beforeStages, event.fraction * dt) +
                             auditPath(event.eventAfter, event.afterStages, (1 - event.fraction) * dt);
        committed = event.state;
        residual = event.residual;
        updates = predictionUpdates + event.updates;
        workError = work;
        angularError = angular;
        dampingWork = damping;
        contactWork = contact;
        normalImpulse = normal;
        captureCoupleImpulse = couple;
        captureImpulses = std::move(captures);
        lastEventFraction = event.fraction;
        lastImpactWork = impactWork;
        pathAuditCells = cells;
    }

public:

    double energy() const {
        return evaluate(committed, std::vector<double>(definition.support ? 4 : 0, 0), 1. / 60).energy;
    }

    std::vector<implicit_planar::Body> bodies() const {
        return physicalBodies(committed);
    }
};

} // namespace reduced_planar

#include "support_contact_transition.h"
