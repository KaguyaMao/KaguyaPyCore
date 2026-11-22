// Persistent active-face trial. Geometry supplies exact support, while the
// recovered physical reaction must remain compressive at both corners. This
// isolated world rejects a topology change instead of silently holding a face.
#pragma once

#include "canonical_gauss.h"
#include "planar_support_hamiltonian.h"

namespace reduced_planar {

class SupportWorld {
    SupportHamiltonian hamiltonian;
    std::vector<double> committed;

    static std::array<double, 3> momentum(const std::vector<implicit_planar::Body>& bodies) {
        std::array<double, 3> result{};
        for (const auto& body : bodies) {
            result[0] += body.mass * body.v[0];
            result[1] += body.mass * body.v[1];
            result[2] += body.inertia * body.v[2] + body.mass *
                         (body.q[0] * body.v[1] - body.q[1] * body.v[0]);
        }
        return result;
    }

public:
    double residual = 0;
    double workError = 0;
    double angularError = 0;
    double linearError = 0;
    double dampingWork = 0;
    double normalImpulse = 0;
    double minimumNormalForce = 0;
    int updates = 0;
    std::vector<Pair<double>> captureImpulses;

    SupportWorld(implicit_planar::World source,
                 std::vector<director_planar::Prismatic> joints = {})
        : hamiltonian(std::move(source), std::move(joints)), committed(hamiltonian.initialState()) {}

    void step(double dt) {
        const size_t count = committed.size();
        const auto trial = canonical_gauss::solve(
            committed, dt,
            [this](const auto& state) { return hamiltonian.reactions(state, hamiltonian.evaluate(state)); },
            [this, count](const auto& increments, const auto& equations, double duration) {
                double maximum = 0;
                for (int stage = 0; stage < director_planar::GaussTableau::stages; ++stage) {
                    auto state = committed;
                    std::vector<double> defect(count);
                    for (size_t component = 0; component < count; ++component) {
                        state[component] += duration * increments[stage * count + component];
                        defect[component] = equations[stage * count + component];
                    }
                    maximum = std::max(maximum, hamiltonian.physicalNorm(state, defect, duration));
                }
                return maximum;
            });
        const director_planar::GaussTableau table;
        double damping = 0;
        double angularImpulse = 0;
        double normal = 0;
        double minimumNormal = INFINITY;
        const size_t captureCount = trial.stages[0].captureForces.size();
        std::vector<Pair<double>> captures(captureCount, {0, 0});
        for (int stage = 0; stage < table.stages; ++stage) {
            const auto& value = trial.stages[stage];
            const double weight = dt * table.weights[stage];
            damping += weight * value.dampingPower;
            angularImpulse += weight * (value.externalTorque + value.captureCouple +
                                         value.supportTorque);
            for (double force : value.normalForces) {
                normal += weight * force;
                minimumNormal = std::min(minimumNormal, force);
            }
            for (size_t capture = 0; capture < captureCount; ++capture) {
                for (int axis = 0; axis < 2; ++axis) {
                    captures[capture][axis] += weight * value.captureForces[capture][axis];
                }
            }
        }
        const auto next = hamiltonian.bodies(trial.state);
        const auto old = hamiltonian.bodies(committed);
        const auto oldMomentum = momentum(old);
        const auto nextMomentum = momentum(next);
        const double work = std::abs(hamiltonian.evaluate(trial.state).energy -
                                      hamiltonian.evaluate(committed).energy - damping);
        const double angular = std::abs(nextMomentum[2] - oldMomentum[2] - angularImpulse);
        double gravityImpulse = 0;
        for (const auto& body : old) {
            gravityImpulse += dt * body.mass * hamiltonian.gravity();
        }
        const double linear = std::hypot(nextMomentum[0] - oldMomentum[0] - normal - gravityImpulse,
                                          nextMomentum[1] - oldMomentum[1]);
        if (std::getenv("SPARK_CANONICAL_TRACE")) {
            std::fprintf(stderr, "support_trial_audit workErrorJ=%.17g angularError=%.17g "
                                 "linearErrorNs=%.17g minimumNormalN=%.17g\n",
                         work, angular, linear, minimumNormal);
        }
        if (!std::isfinite(work) || !std::isfinite(angular) || !std::isfinite(linear) ||
            work > 1e-6 || angular > 1e-8 || linear > 1e-8 || damping > 0 || minimumNormal < 0) {
            throw std::runtime_error("Persistent support physical/reaction audit rejected without commit");
        }
        committed = trial.state;
        residual = trial.residual;
        updates = trial.updates;
        workError = work;
        angularError = angular;
        linearError = linear;
        dampingWork = damping;
        normalImpulse = normal;
        minimumNormalForce = minimumNormal;
        captureImpulses = std::move(captures);
    }

    double energy() const {
        return hamiltonian.evaluate(committed).energy;
    }

    std::vector<implicit_planar::Body> bodies() const {
        return hamiltonian.bodies(committed);
    }
};

} // namespace reduced_planar
