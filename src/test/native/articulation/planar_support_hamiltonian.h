// Persistent two-corner support Hamiltonian. All positions and velocities come
// from one exact chart; spring/capture compliance remains finite. Reactions are
// recovered from physical momentum rates and must remain unilateral.
#pragma once

#include "planar_support_coordinates.h"
#include "hamiltonian_line_integral.h"

namespace reduced_planar {

struct SupportEvaluation {
    std::vector<double> rate;
    std::vector<double> velocity;
    std::vector<Pair<double>> captureForces;
    double energy = 0;
    double dampingPower = 0;
    double captureCouple = 0;
    double externalTorque = 0;
    double supportTorque = 0;
    std::array<double, 2> normalForces{};
};

class SupportHamiltonian {
    implicit_planar::World definition;
    std::vector<director_planar::Prismatic> joints;
    SupportCoordinates chart;

public:
    SupportHamiltonian(implicit_planar::World source,
                       std::vector<director_planar::Prismatic> authoredJoints = {},
                       SupportAdmission admission = SupportAdmission::PhysicalState)
        : definition(std::move(source)), joints(std::move(authoredJoints)),
          chart(definition, joints, admission) {
        if (admission == SupportAdmission::PhysicalState) {
            chart.requireCompatibleState();
        }
    }

    void requireCompatibleState() const {
        chart.requireCompatibleState();
    }

    size_t dimension() const {
        return chart.dimension();
    }

    double gravity() const {
        return definition.gravity;
    }

    std::vector<double> initialState() const {
        auto result = chart.initialPositions();
        const auto speed = chart.initialVelocities();
        const auto metric = chart.inertia(chart.geometry(result));
        const size_t count = dimension();
        result.resize(2 * count, 0);
        for (size_t row = 0; row < count; ++row) {
            for (size_t column = 0; column < count; ++column) {
                result[count + row] += metric[row * count + column] * speed[column];
            }
        }
        return result;
    }

    SupportEvaluation evaluate(const std::vector<double>& state,
                               const std::vector<double>* portVelocity = nullptr,
                               bool conservative = false) const {
        const size_t count = dimension();
        const auto geometry = chart.geometry(state);
        const auto metric = chart.inertia(geometry);
        const std::vector<double> momentum(state.begin() + count, state.end());
        SupportEvaluation value;
        value.velocity = implicit_planar::linear(metric, momentum);
        const auto& port = portVelocity ? *portVelocity : value.velocity;
        value.rate.resize(2 * count, 0);
        for (size_t coordinate = 0; coordinate < count; ++coordinate) {
            value.rate[coordinate] = value.velocity[coordinate];
            value.energy += .5 * momentum[coordinate] * value.velocity[coordinate];
        }
        constexpr double increment = 1e-30;
        for (size_t coordinate = 0; coordinate < count; ++coordinate) {
            std::vector<std::complex<double>> changed(state.begin(), state.end());
            changed[coordinate] += std::complex<double>(0, increment);
            const auto derivative = chart.inertia(chart.geometry(changed));
            for (size_t row = 0; row < count; ++row) {
                for (size_t column = 0; column < count; ++column) {
                    value.rate[count + coordinate] += .5 * value.velocity[row] * value.velocity[column] *
                        derivative[row * count + column].imag() / increment;
                }
            }
        }
        for (size_t body = 0; body < definition.bodies.size(); ++body) {
            const double gravity = definition.bodies[body].mass * definition.gravity;
            value.energy -= gravity * geometry.position[body][0];
            value.externalTorque -= gravity * geometry.position[body][1];
            for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                value.rate[count + coordinate] += gravity * geometry.linear[body][coordinate][0];
            }
        }
        for (const auto& joint : joints) {
            const size_t coordinate = chart.sliderCoordinate(joint.child);
            const double damping = conservative ? 0 : joint.damping;
            value.rate[count + coordinate] -= joint.stiffness * state[coordinate] + damping * port[coordinate];
            value.energy += .5 * joint.stiffness * state[coordinate] * state[coordinate];
            value.dampingPower -= damping * port[coordinate] * port[coordinate];
        }
        for (const auto& capture : definition.captures) {
            const auto a = chart.point(geometry, capture.a, capture.pa);
            const auto b = chart.point(geometry, capture.b, capture.pb);
            const auto ja = chart.pointJacobian(geometry, capture.a, capture.pa);
            const auto jb = chart.pointJacobian(geometry, capture.b, capture.pb);
            const Pair<double> error{a[0] - b[0], a[1] - b[1]};
            Pair<double> speed{0, 0};
            for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                for (int axis = 0; axis < 2; ++axis) {
                    speed[axis] += (ja[coordinate][axis] - jb[coordinate][axis]) * port[coordinate];
                }
            }
            const double damping = conservative ? 0 : definition.damping;
            const Pair<double> force{-definition.stiffness * error[0] - damping * speed[0],
                                      -definition.stiffness * error[1] - damping * speed[1]};
            value.captureForces.push_back(force);
            value.energy += .5 * definition.stiffness * dot(error, error);
            value.dampingPower -= damping * dot(speed, speed);
            value.captureCouple += error[0] * force[1] - error[1] * force[0];
            for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                value.rate[count + coordinate] +=
                    (ja[coordinate][0] - jb[coordinate][0]) * force[0] +
                    (ja[coordinate][1] - jb[coordinate][1]) * force[1];
            }
        }
        return value;
    }

    std::vector<implicit_planar::Body> bodies(const std::vector<double>& state) const {
        const auto geometry = chart.geometry(state);
        const auto value = evaluate(state);
        auto result = definition.bodies;
        for (size_t body = 0; body < result.size(); ++body) {
            result[body].q = {geometry.position[body][0], geometry.position[body][1], geometry.angle[body]};
            result[body].v = {};
            for (size_t coordinate = 0; coordinate < dimension(); ++coordinate) {
                result[body].v[0] += geometry.linear[body][coordinate][0] * value.velocity[coordinate];
                result[body].v[1] += geometry.linear[body][coordinate][1] * value.velocity[coordinate];
                result[body].v[2] += geometry.angular[body][coordinate] * value.velocity[coordinate];
            }
        }
        return result;
    }

    auto evaluateStages(const std::vector<double>& start,
                        const std::array<std::vector<double>, director_planar::GaussTableau::stages>& states,
                        bool useLineIntegral) const {
        std::array<SupportEvaluation, director_planar::GaussTableau::stages> result;
        if (!useLineIntegral) {
            for (int stage = 0; stage < director_planar::GaussTableau::stages; ++stage) {
                result[stage] = reactions(states[stage], evaluate(states[stage]));
            }
            return result;
        }
        static const hamiltonian_line_integral::Projection projection;
        const size_t count = dimension();
        const auto gradients = projection.gradients(start, states, [this, count](const auto& state) {
            const auto value = evaluate(state, nullptr, true);
            std::vector<double> gradient(2 * count);
            for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                gradient[coordinate] = -value.rate[count + coordinate];
                gradient[count + coordinate] = value.rate[coordinate];
            }
            return gradient;
        });
        for (int stage = 0; stage < director_planar::GaussTableau::stages; ++stage) {
            const auto& gradient = gradients[stage];
            const std::vector<double> port(gradient.begin() + count, gradient.end());
            auto value = evaluate(states[stage], &port);
            const auto conservative = evaluate(states[stage], nullptr, true);
            for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                value.rate[coordinate] = port[coordinate];
                value.rate[count + coordinate] = -gradient[coordinate] +
                    (value.rate[count + coordinate] - conservative.rate[count + coordinate]);
            }
            result[stage] = reactions(states[stage], std::move(value));
        }
        return result;
    }

    template <class Scalar>
    auto gaps(const std::vector<Scalar>& state) const {
        const auto geometry = chart.geometry(state);
        std::array<Scalar, 4> result;
        for (int corner = 0; corner < 4; ++corner) {
            result[corner] = chart.point(geometry, definition.supportBody, definition.corner(corner))[0] -
                             Scalar(definition.floor);
        }
        return result;
    }

    // Recover reaction from d/dt of the actual physical momentum. No force is
    // invented by the coordinate elimination: negative corner reactions reject
    // this active face and require a different contact topology.
    SupportEvaluation reactions(const std::vector<double>& state,
                                 SupportEvaluation value) const {
        const size_t count = dimension();
        const auto geometry = chart.geometry(state);
        constexpr double increment = 1e-30;
        std::vector<std::complex<double>> changed(state.begin(), state.end());
        for (size_t coordinate = 0; coordinate < count; ++coordinate) {
            changed[coordinate] += std::complex<double>(0, increment * value.rate[coordinate]);
        }
        const auto derivativeGeometry = chart.geometry(changed);
        const auto derivativeMetric = chart.inertia(derivativeGeometry);
        std::vector<double> accelerationLoad(count);
        for (size_t row = 0; row < count; ++row) {
            accelerationLoad[row] = value.rate[count + row];
            for (size_t column = 0; column < count; ++column) {
                accelerationLoad[row] -= derivativeMetric[row * count + column].imag() /
                                          increment * value.velocity[column];
            }
        }
        const auto acceleration = implicit_planar::linear(chart.inertia(geometry), accelerationLoad);
        double verticalRate = 0;
        double angularRate = 0;
        double totalGravity = 0;
        for (size_t body = 0; body < definition.bodies.size(); ++body) {
            Pair<double> speed{0, 0};
            Pair<double> linearAcceleration{0, 0};
            double alpha = 0;
            for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                for (int axis = 0; axis < 2; ++axis) {
                    speed[axis] += geometry.linear[body][coordinate][axis] * value.velocity[coordinate];
                    linearAcceleration[axis] += geometry.linear[body][coordinate][axis] * acceleration[coordinate] +
                        derivativeGeometry.linear[body][coordinate][axis].imag() / increment * value.velocity[coordinate];
                }
                alpha += geometry.angular[body][coordinate] * acceleration[coordinate] +
                    derivativeGeometry.angular[body][coordinate].imag() / increment * value.velocity[coordinate];
            }
            const auto& material = definition.bodies[body];
            verticalRate += material.mass * linearAcceleration[0];
            totalGravity += material.mass * definition.gravity;
            angularRate += material.inertia * alpha + material.mass *
                (geometry.position[body][0] * linearAcceleration[1] -
                 geometry.position[body][1] * linearAcceleration[0]);
        }
        const double normal = verticalRate - totalGravity;
        const double torque = angularRate - value.externalTorque - value.captureCouple;
        const double moment = torque + geometry.position[definition.supportBody][1] * normal;
        value.supportTorque = torque;
        value.normalForces = {.5 * (normal + moment / definition.halfExtent),
                               .5 * (normal - moment / definition.halfExtent)};
        return value;
    }

    double physicalNorm(const std::vector<double>& state,
                         const std::vector<double>& defect, double dt) const {
        const size_t count = dimension();
        const auto geometry = chart.geometry(state);
        std::vector<double> load(count);
        for (size_t coordinate = 0; coordinate < count; ++coordinate) {
            load[coordinate] = dt * defect[count + coordinate];
        }
        const auto dynamic = implicit_planar::linear(chart.inertia(geometry), load);
        double result = 0;
        for (size_t body = 0; body < definition.bodies.size(); ++body) {
            Pair<double> kinematic{0, 0};
            Pair<double> velocity{0, 0};
            double angle = 0;
            double angular = 0;
            for (size_t coordinate = 0; coordinate < count; ++coordinate) {
                for (int axis = 0; axis < 2; ++axis) {
                    kinematic[axis] += geometry.linear[body][coordinate][axis] * defect[coordinate];
                    velocity[axis] += geometry.linear[body][coordinate][axis] * dynamic[coordinate];
                }
                angle += geometry.angular[body][coordinate] * defect[coordinate];
                angular += geometry.angular[body][coordinate] * dynamic[coordinate];
            }
            result = std::max({result, std::hypot(kinematic[0], kinematic[1]),
                               std::hypot(velocity[0], velocity[1]), std::abs(angle), std::abs(angular)});
        }
        return result;
    }
};

} // namespace reduced_planar
