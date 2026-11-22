// Common planar forest Hamiltonian: free roots, prismatic suspension and finite
// captures share canonical coordinates/momenta and full transpose reactions.
// Contact/friction and 3D remain unsupported and are rejected at admission.
#pragma once

#include "canonical_gauss.h"
#include "reduced_planar_geometry.h"

namespace reduced_planar {

struct Evaluation {
    std::vector<double> rate;
    std::vector<double> velocity;
    std::vector<Pair<double>> captureForces; // global-angle frame, N
    double energy = 0;
    double dampingPower = 0;
    double captureCouple = 0;
};

class World {
    friend class ContactWorld;
    implicit_planar::World model;
    std::vector<director_planar::Prismatic> joints;
    Coordinates coordinates;
    std::vector<double> canonical;
    Pair<double> center{};
    Pair<double> linearMomentum{};

    double physicalResidual(const std::vector<double>& increments,
                            const std::vector<double>& equations,
                            double dt) const {
        const size_t count = coordinates.dimension();
        const size_t stageSize = 2 * count;
        const int stages = director_planar::GaussTableau::stages;
        double result = 0;
        for (int stage = 0; stage < stages; ++stage) {
            auto state = canonical;
            std::vector<double> kinematicDefect(count);
            std::vector<double> impulseDefect(count);
            for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                state[coordinate] += dt * increments[stage * stageSize + coordinate];
                kinematicDefect[coordinate] = equations[stage * stageSize + coordinate];
                // Momentum-rate residual has units N (or N*m). Integrate over
                // this physical interval, then apply the actual inverse metric.
                impulseDefect[coordinate] = dt * equations[stage * stageSize + count + coordinate];
            }
            const auto geometry = coordinates.geometry(state);
            const auto velocityDefect = implicit_planar::linear(coordinates.inertia(geometry), impulseDefect);
            for (size_t body = 0; body < model.bodies.size(); ++body) {
                Pair<double> positionSpeed{0, 0};
                Pair<double> momentumSpeed{0, 0};
                double angleSpeed = 0;
                double angularVelocity = 0;
                for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                    for (int axis = 0; axis < 2; ++axis) {
                        positionSpeed[axis] += geometry.linearJacobian[body][coordinate][axis] * kinematicDefect[coordinate];
                        momentumSpeed[axis] += geometry.linearJacobian[body][coordinate][axis] * velocityDefect[coordinate];
                    }
                    angleSpeed += geometry.angularJacobian[body][coordinate] * kinematicDefect[coordinate];
                    angularVelocity += geometry.angularJacobian[body][coordinate] * velocityDefect[coordinate];
                }
                // The physical norm is invariant to a rotation of the world
                // frame. Keep linear m/s and angular rad/s observable defects,
                // with the same 1e-8 ceiling as the original planar oracle.
                result = std::max({result, std::hypot(positionSpeed[0], positionSpeed[1]),
                                    std::hypot(momentumSpeed[0], momentumSpeed[1]),
                                    std::abs(angleSpeed), std::abs(angularVelocity)});
            }
        }
        return result;
    }

    Evaluation evaluate(const std::vector<double>& state,
                         const std::vector<double>* portVelocity = nullptr,
                         bool conservative = false) const {
        const size_t count = coordinates.dimension();
        const auto geometry = coordinates.geometry(state);
        const auto matrix = coordinates.inertia(geometry);
        const std::vector<double> momenta(state.begin() + count, state.end());
        Evaluation result;
        result.velocity = implicit_planar::linear(matrix, momenta);
        const auto& dampingVelocity = portVelocity ? *portVelocity : result.velocity;
        result.rate.resize(2 * count, 0);
        result.energy = dot(linearMomentum, linearMomentum) / (2 * coordinates.mass());
        for (size_t coordinate = 0; coordinate < count; ++coordinate) {
            result.rate[coordinate] = result.velocity[coordinate];
            result.energy += .5 * momenta[coordinate] * result.velocity[coordinate];
        }
        // Kinematic/inertia expressions are analytic: complex-step gives
        // dM/dq without subtractive cancellation or a finite perturbation scale.
        // The inverse metric derivative is .5*v^T*(dM/dq)*v in p_dot.
        constexpr double increment = 1e-30;
        for (size_t coordinate = 1; coordinate < count; ++coordinate) {
            std::vector<std::complex<double>> perturbed(state.begin(), state.end());
            perturbed[coordinate] += std::complex<double>(0, increment);
            const auto derivativeMatrix = coordinates.inertia(coordinates.geometry(perturbed));
            double kineticDerivative = 0;
            for (size_t row = 0; row < count; ++row) {
                for (size_t column = 0; column < count; ++column) {
                    kineticDerivative += .5 * result.velocity[row] * result.velocity[column] *
                                         derivativeMatrix[row * count + column].imag() / increment;
                }
            }
            result.rate[count + coordinate] = kineticDerivative;
        }
        for (const auto& joint : joints) {
            const size_t coordinate = coordinates.sliderCoordinate(joint.child);
            const double displacement = state[coordinate];
            const double speed = dampingVelocity[coordinate];
            const double damping = conservative ? 0 : joint.damping;
            result.rate[count + coordinate] -= joint.stiffness * displacement + damping * speed;
            result.energy += .5 * joint.stiffness * displacement * displacement;
            result.dampingPower -= damping * speed * speed;
        }
        for (const auto& capture : model.captures) {
            const auto a = coordinates.localPoint(geometry, capture.a, capture.pa);
            const auto b = coordinates.localPoint(geometry, capture.b, capture.pb);
            const auto jacobianA = coordinates.pointJacobian(geometry, capture.a, capture.pa);
            const auto jacobianB = coordinates.pointJacobian(geometry, capture.b, capture.pb);
            const Pair<double> separation = {a[0] - b[0], a[1] - b[1]};
            Pair<double> speed{0, 0};
            for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                for (int axis = 0; axis < 2; ++axis) {
                    speed[axis] += (jacobianA[coordinate][axis] - jacobianB[coordinate][axis]) *
                                   dampingVelocity[coordinate];
                }
            }
            const double damping = conservative ? 0 : model.damping;
            const Pair<double> force = {
                -model.stiffness * separation[0] - damping * speed[0],
                -model.stiffness * separation[1] - damping * speed[1]
            };
            result.captureForces.push_back(rotate(force, state[0]));
            for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                const Pair<double> row = {jacobianA[coordinate][0] - jacobianB[coordinate][0],
                                          jacobianA[coordinate][1] - jacobianB[coordinate][1]};
                result.rate[count + coordinate] += dot(row, force);
            }
            result.energy += .5 * model.stiffness * dot(separation, separation);
            result.dampingPower -= damping * dot(speed, speed);
            result.captureCouple += separation[0] * force[1] - separation[1] * force[0];
        }
        return result;
    }

    std::vector<implicit_planar::Body> bodies(const std::vector<double>& state) const {
        auto result = model.bodies;
        const auto geometry = coordinates.geometry(state);
        const auto velocity = evaluate(state).velocity;
        for (size_t body = 0; body < result.size(); ++body) {
            const auto position = rotate(geometry.relative[body], state[0]);
            Pair<double> localVelocity{0, 0};
            double omega = 0;
            for (size_t coordinate = 0; coordinate < coordinates.dimension(); ++coordinate) {
                for (int axis = 0; axis < 2; ++axis) {
                    localVelocity[axis] += geometry.linearJacobian[body][coordinate][axis] * velocity[coordinate];
                }
                omega += geometry.angularJacobian[body][coordinate] * velocity[coordinate];
            }
            const auto worldVelocity = rotate(localVelocity, state[0]);
            result[body].q = {center[0] + position[0], center[1] + position[1], state[0] + geometry.angles[body]};
            result[body].v = {linearMomentum[0] / coordinates.mass() + worldVelocity[0],
                              linearMomentum[1] / coordinates.mass() + worldVelocity[1], omega};
        }
        return result;
    }

public:
    double residual = 0;
    double rawResidual = 0;
    int updates = 0;
    double workError = 0;
    double angularError = 0;
    double dampingWork = 0;
    double captureCoupleImpulse = 0;
    std::vector<Pair<double>> captureImpulses;

    explicit World(implicit_planar::World definition,
                   std::vector<director_planar::Prismatic> prismatic = {})
        : model(std::move(definition)), joints(std::move(prismatic)), coordinates(model.bodies, joints) {
        model.validate(1. / 60);
        if (model.support || model.gravity != 0) {
            throw std::invalid_argument("Common reduced planar oracle has no contact/gravity adapter");
        }
        const size_t count = coordinates.dimension();
        canonical = coordinates.initialPositions();
        const auto velocity = coordinates.initialVelocities();
        canonical.resize(2 * count, 0);
        for (const auto& body : model.bodies) {
            for (int axis = 0; axis < 2; ++axis) {
                center[axis] += body.mass * body.q[axis] / coordinates.mass();
                linearMomentum[axis] += body.mass * body.v[axis];
            }
        }
        const auto matrix = coordinates.inertia(coordinates.geometry(canonical));
        for (size_t row = 0; row < count; ++row) {
            for (size_t column = 0; column < count; ++column) {
                canonical[count + row] += matrix[row * count + column] * velocity[column];
            }
        }
        const auto actual = bodies(canonical);
        for (size_t body = 0; body < actual.size(); ++body) {
            for (int axis = 0; axis < 3; ++axis) {
                if (std::abs(actual[body].q[axis] - model.bodies[body].q[axis]) > 1e-12 ||
                    std::abs(actual[body].v[axis] - model.bodies[body].v[axis]) > 1e-12) {
                    if (std::getenv("SPARK_CANONICAL_TRACE")) {
                        std::fprintf(stderr, "canonical_initial_mismatch body=%zu axis=%d "
                                             "positionError=%.17g velocityError=%.17g\n", body, axis,
                                     actual[body].q[axis] - model.bodies[body].q[axis],
                                     actual[body].v[axis] - model.bodies[body].v[axis]);
                    }
                    throw std::invalid_argument("Common reduced initial geometry/velocity violates topology");
                }
            }
        }
    }

    void step(double dt) {
        const auto trial = canonical_gauss::solve(
            canonical, dt,
            [this](const auto& state) { return evaluate(state); },
            [this](const auto& increments, const auto& equations, double step) {
                return physicalResidual(increments, equations, step);
            });
        const director_planar::GaussTableau tableau;
        double damping = 0;
        double couple = 0;
        std::vector<Pair<double>> impulses(model.captures.size(), {0, 0});
        for (int stage = 0; stage < tableau.stages; ++stage) {
            damping += dt * tableau.weights[stage] * trial.stages[stage].dampingPower;
            couple += dt * tableau.weights[stage] * trial.stages[stage].captureCouple;
            for (size_t capture = 0; capture < impulses.size(); ++capture) {
                for (int axis = 0; axis < 2; ++axis) {
                    impulses[capture][axis] += dt * tableau.weights[stage] * trial.stages[stage].captureForces[capture][axis];
                }
            }
        }
        const double energyBefore = evaluate(canonical).energy;
        const double energyAfter = evaluate(trial.state).energy;
        const double trialWorkError = std::abs(energyAfter - energyBefore - damping);
        const size_t angularMomentumIndex = coordinates.dimension();
        const double trialAngularError =
            std::abs(trial.state[angularMomentumIndex] - canonical[angularMomentumIndex] - couple);
        // Convergence alone is insufficient. Enforce the independent physical
        // contract before changing canonical/COM state or accepted reactions.
        // The original absolute gates are intentionally not scaled by energy.
        if (!std::isfinite(energyAfter) || !std::isfinite(damping) ||
            !std::isfinite(trialWorkError) || !std::isfinite(trialAngularError) ||
            trialWorkError > 1e-6 || trialAngularError > 1e-8 || damping > 0 ||
            energyAfter - energyBefore > 1) {
            throw std::runtime_error("Common reduced physical audit rejected without commit");
        }
        workError = trialWorkError;
        angularError = trialAngularError;
        residual = trial.residual;
        rawResidual = trial.rawResidual;
        updates = trial.updates;
        dampingWork = damping;
        captureCoupleImpulse = couple;
        captureImpulses = std::move(impulses);
        canonical = trial.state;
        for (int axis = 0; axis < 2; ++axis) {
            center[axis] += dt * linearMomentum[axis] / coordinates.mass();
        }
    }

    std::vector<implicit_planar::Body> bodies() const {
        return bodies(canonical);
    }

    double energy() const {
        return evaluate(canonical).energy;
    }

    std::vector<double> state() const {
        return canonical;
    }

    Evaluation inspect(const std::vector<double>& state) const {
        if (state.size() != canonical.size() || !std::isfinite(implicit_planar::norm(state))) {
            throw std::invalid_argument("Finite matching reduced state required");
        }
        return evaluate(state);
    }
};

} // namespace reduced_planar
