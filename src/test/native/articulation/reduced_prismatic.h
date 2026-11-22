// Isolated planar slider-tree Hamiltonian. Global COM and angle are symmetry
// coordinates, so their conjugate momenta are conserved without projection.
// No contact, fixed-base, revolute/spherical joint or deforming geometry adapter.
#pragma once

#include "gauss_tableau.h"
#include "implicit_planar.h"
#include "planar_prismatic.h"

namespace reduced_prismatic {

using Pair = std::array<double, 2>;

inline Pair rotate(const Pair& value, double angle) {
    const double cosine = std::cos(angle);
    const double sine = std::sin(angle);
    return {cosine * value[0] - sine * value[1], sine * value[0] + cosine * value[1]};
}

inline double dot(const Pair& a, const Pair& b) {
    return a[0] * b[0] + a[1] * b[1];
}

inline Pair perpendicular(const Pair& value) {
    return {-value[1], value[0]};
}

struct Geometry {
    std::vector<Pair> relative;
    std::vector<std::vector<Pair>> derivatives;
    Pair center{};
    std::vector<Pair> centerDerivatives;
};

struct HamiltonianEvaluation {
    std::vector<double> rate;
    std::vector<double> velocity;
    double energy = 0;
    double dampingPower = 0;
};

class World {
    director_planar::GaussTableau tableau;
    implicit_planar::World definition;
    std::vector<director_planar::Prismatic> joints;
    std::vector<double> canonical; // theta,s_1..s_n, L_COM,p_1..p_n
    Pair center{};
    Pair momentum{};
    double totalMass = 0;

    size_t dimension() const {
        return joints.size() + 1;
    }

    Geometry geometry(const std::vector<double>& state) const {
        Geometry result;
        result.relative.resize(definition.bodies.size(), {0, 0});
        result.derivatives.resize(definition.bodies.size(), std::vector<Pair>(joints.size(), {0, 0}));
        result.centerDerivatives.resize(joints.size(), {0, 0});
        for (size_t index = 0; index < joints.size(); ++index) {
            const auto& joint = joints[index];
            const auto parent = result.relative[joint.parent];
            result.relative[joint.child] = {
                parent[0] + joint.offset[0] + state[index + 1] * joint.axis[0],
                parent[1] + joint.offset[1] + state[index + 1] * joint.axis[1]
            };
            result.derivatives[joint.child] = result.derivatives[joint.parent];
            result.derivatives[joint.child][index] = joint.axis;
        }
        for (size_t body = 0; body < definition.bodies.size(); ++body) {
            const double fraction = definition.bodies[body].mass / totalMass;
            for (int axis = 0; axis < 2; ++axis) {
                result.center[axis] += fraction * result.relative[body][axis];
                for (size_t joint = 0; joint < joints.size(); ++joint) {
                    result.centerDerivatives[joint][axis] += fraction * result.derivatives[body][joint][axis];
                }
            }
        }
        for (size_t body = 0; body < definition.bodies.size(); ++body) {
            for (int axis = 0; axis < 2; ++axis) {
                result.relative[body][axis] -= result.center[axis];
                for (size_t joint = 0; joint < joints.size(); ++joint) {
                    result.derivatives[body][joint][axis] -= result.centerDerivatives[joint][axis];
                }
            }
        }
        return result;
    }

    std::vector<double> metric(const Geometry& geometry) const {
        const size_t count = dimension();
        std::vector<double> matrix(count * count, 0);
        for (size_t body = 0; body < definition.bodies.size(); ++body) {
            const auto& material = definition.bodies[body];
            matrix[0] += material.inertia;
            std::vector<Pair> columns = {perpendicular(geometry.relative[body])};
            columns.insert(columns.end(), geometry.derivatives[body].begin(), geometry.derivatives[body].end());
            for (size_t row = 0; row < count; ++row) {
                for (size_t column = 0; column < count; ++column) {
                    matrix[row * count + column] += material.mass * dot(columns[row], columns[column]);
                }
            }
        }
        return matrix;
    }

    HamiltonianEvaluation evaluate(const std::vector<double>& state) const {
        const size_t count = dimension();
        const auto data = geometry(state);
        const auto matrix = metric(data);
        const std::vector<double> momenta(state.begin() + count, state.end());
        HamiltonianEvaluation result;
        result.velocity = implicit_planar::linear(matrix, momenta);
        result.rate.resize(2 * count, 0);
        result.energy = dot(momentum, momentum) / (2 * totalMass);
        for (size_t coordinate = 0; coordinate < count; ++coordinate) {
            result.rate[coordinate] = result.velocity[coordinate];
            result.energy += .5 * momenta[coordinate] * result.velocity[coordinate];
        }
        for (size_t index = 0; index < joints.size(); ++index) {
            double kineticDerivative = 0;
            for (size_t body = 0; body < definition.bodies.size(); ++body) {
                Pair localVelocity = perpendicular(data.relative[body]);
                for (int axis = 0; axis < 2; ++axis) {
                    localVelocity[axis] *= result.velocity[0];
                    for (size_t shape = 0; shape < joints.size(); ++shape) {
                        localVelocity[axis] += data.derivatives[body][shape][axis] * result.velocity[shape + 1];
                    }
                }
                const auto derivative = perpendicular(data.derivatives[body][index]);
                kineticDerivative += definition.bodies[body].mass * result.velocity[0] *
                                     dot(localVelocity, derivative);
            }
            const auto& joint = joints[index];
            const double coordinate = state[index + 1];
            const double speed = result.velocity[index + 1];
            result.rate[count + index + 1] = kineticDerivative - joint.stiffness * coordinate - joint.damping * speed;
            result.energy += .5 * joint.stiffness * coordinate * coordinate;
            result.dampingPower -= joint.damping * speed * speed;
        }
        // theta is cyclic; L_COM'=0. Global translations are also cyclic and
        // their momenta/COM are advanced exactly outside the internal solve.
        return result;
    }

    std::vector<double> equations(const std::vector<double>& increments, double dt) const {
        const size_t count = canonical.size();
        std::array<HamiltonianEvaluation, director_planar::GaussTableau::stages> stages;
        for (int stage = 0; stage < tableau.stages; ++stage) {
            auto trial = canonical;
            for (size_t component = 0; component < count; ++component) {
                trial[component] += dt * increments[stage * count + component];
            }
            stages[stage] = evaluate(trial);
        }
        auto residual = increments;
        for (int stage = 0; stage < tableau.stages; ++stage) {
            for (size_t component = 0; component < count; ++component) {
                for (int other = 0; other < tableau.stages; ++other) {
                    residual[stage * count + component] -=
                        tableau.coefficients[stage][other] * stages[other].rate[component];
                }
            }
        }
        return residual;
    }

public:
    double residual = 0;
    double workError = 0;
    double dampingWork = 0;
    int updates = 0;

    World(implicit_planar::World model, std::vector<director_planar::Prismatic> authoredJoints)
        : definition(std::move(model)), joints(std::move(authoredJoints)) {
        definition.validate(1. / 60);
        if (definition.support || definition.gravity != 0 || !definition.captures.empty() ||
            joints.size() + 1 != definition.bodies.size()) {
            throw std::invalid_argument("Reduced slider oracle supports one unforced free prismatic tree");
        }
        const size_t count = dimension();
        canonical.resize(2 * count, 0);
        canonical[0] = definition.bodies[0].q[2];
        std::vector<double> velocities(count, 0);
        velocities[0] = definition.bodies[0].v[2];
        for (const auto& body : definition.bodies) {
            totalMass += body.mass;
            for (int axis = 0; axis < 2; ++axis) {
                center[axis] += body.mass * body.q[axis];
                momentum[axis] += body.mass * body.v[axis];
            }
        }
        for (double& coordinate : center) {
            coordinate /= totalMass;
        }
        for (size_t index = 0; index < joints.size(); ++index) {
            const auto& joint = joints[index];
            if (joint.parent < 0 || joint.child != int(index + 1) || joint.parent >= joint.child ||
                !(joint.stiffness >= 0) || !std::isfinite(joint.stiffness) ||
                !(joint.damping >= 0) || !std::isfinite(joint.damping) ||
                !std::isfinite(joint.axis[0]) || !std::isfinite(joint.axis[1]) ||
                std::abs(std::hypot(joint.axis[0], joint.axis[1]) - 1) > 1e-12 ||
                !std::isfinite(joint.offset[0]) || !std::isfinite(joint.offset[1])) {
                throw std::invalid_argument("Invalid ordered prismatic tree definition");
            }
            const auto& parent = definition.bodies[joint.parent];
            const auto& child = definition.bodies[joint.child];
            const auto delta = rotate({child.q[0] - parent.q[0], child.q[1] - parent.q[1]}, -canonical[0]);
            canonical[index + 1] = (delta[0] - joint.offset[0]) * joint.axis[0] +
                                   (delta[1] - joint.offset[1]) * joint.axis[1];
            auto localVelocity = rotate({child.v[0] - parent.v[0], child.v[1] - parent.v[1]}, -canonical[0]);
            const auto orbital = perpendicular(delta);
            for (int axis = 0; axis < 2; ++axis) {
                localVelocity[axis] -= velocities[0] * orbital[axis];
            }
            velocities[index + 1] = dot(localVelocity, joint.axis);
        }
        const auto matrix = metric(geometry(canonical));
        for (size_t row = 0; row < count; ++row) {
            for (size_t column = 0; column < count; ++column) {
                canonical[count + row] += matrix[row * count + column] * velocities[column];
            }
        }
        const auto reconstructed = bodies();
        for (size_t body = 0; body < reconstructed.size(); ++body) {
            for (int axis = 0; axis < 3; ++axis) {
                if (std::abs(reconstructed[body].q[axis] - definition.bodies[body].q[axis]) > 1e-12 ||
                    std::abs(reconstructed[body].v[axis] - definition.bodies[body].v[axis]) > 1e-12) {
                    throw std::invalid_argument("Initial state violates authored prismatic geometry/velocity");
                }
            }
        }
    }

    void step(double dt) {
        if (!(dt > 0) || !std::isfinite(dt)) {
            throw std::invalid_argument("Positive finite reduced time step required");
        }
        const size_t count = canonical.size();
        std::vector<double> increments(tableau.stages * count, 0);
        for (updates = 0; updates < 20; ++updates) {
            auto values = equations(increments, dt);
            residual = implicit_planar::norm(values);
            if (residual <= 1e-10) {
                break;
            }
            std::vector<double> matrix(values.size() * values.size());
            for (size_t column = 0; column < increments.size(); ++column) {
                auto plus = increments;
                auto minus = increments;
                const double delta = 1e-6 * std::max(1., std::abs(increments[column]));
                plus[column] += delta;
                minus[column] -= delta;
                const auto upper = equations(plus, dt);
                const auto lower = equations(minus, dt);
                for (size_t row = 0; row < values.size(); ++row) {
                    matrix[row * values.size() + column] = (upper[row] - lower[row]) / (2 * delta);
                }
            }
            for (double& value : values) {
                value = -value;
            }
            const auto update = implicit_planar::linear(matrix, values);
            for (size_t component = 0; component < increments.size(); ++component) {
                increments[component] += update[component];
            }
        }
        residual = implicit_planar::norm(equations(increments, dt));
        if (!std::isfinite(residual) || residual > 1e-8) {
            throw std::runtime_error("Reduced prismatic solve rejected without commit");
        }
        auto next = canonical;
        double damping = 0;
        for (int stage = 0; stage < tableau.stages; ++stage) {
            auto trial = canonical;
            for (size_t component = 0; component < count; ++component) {
                trial[component] += dt * increments[stage * count + component];
            }
            const auto value = evaluate(trial);
            damping += dt * tableau.weights[stage] * value.dampingPower;
            for (size_t component = 0; component < count; ++component) {
                next[component] += dt * tableau.weights[stage] * value.rate[component];
            }
        }
        workError = std::abs(evaluate(next).energy - evaluate(canonical).energy - damping);
        dampingWork = damping;
        canonical = std::move(next);
        for (int axis = 0; axis < 2; ++axis) {
            center[axis] += dt * momentum[axis] / totalMass;
        }
    }

    double energy() const {
        return evaluate(canonical).energy;
    }

    // Detached diagnostic values. They expose the physical Hamiltonian rather
    // than an alternate trajectory or an impulse-installation interface.
    std::vector<double> state() const {
        return canonical;
    }

    HamiltonianEvaluation inspect(const std::vector<double>& state) const {
        if (state.size() != canonical.size() || implicit_planar::norm(state) == INFINITY) {
            throw std::invalid_argument("Finite reduced state of matching size required");
        }
        return evaluate(state);
    }

    std::vector<double> inertia() const {
        return metric(geometry(canonical));
    }

    std::vector<implicit_planar::Body> bodies() const {
        auto result = definition.bodies;
        const auto data = geometry(canonical);
        const auto velocity = evaluate(canonical).velocity;
        for (size_t body = 0; body < result.size(); ++body) {
            const auto position = rotate(data.relative[body], canonical[0]);
            auto localVelocity = perpendicular(data.relative[body]);
            for (int axis = 0; axis < 2; ++axis) {
                localVelocity[axis] *= velocity[0];
                for (size_t shape = 0; shape < joints.size(); ++shape) {
                    localVelocity[axis] += data.derivatives[body][shape][axis] * velocity[shape + 1];
                }
            }
            const auto worldVelocity = rotate(localVelocity, canonical[0]);
            result[body].q = {center[0] + position[0], center[1] + position[1], canonical[0]};
            result[body].v = {momentum[0] / totalMass + worldVelocity[0],
                              momentum[1] / totalMass + worldVelocity[1], velocity[0]};
        }
        return result;
    }
};

} // namespace reduced_prismatic
