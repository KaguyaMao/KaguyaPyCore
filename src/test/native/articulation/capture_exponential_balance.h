#pragma once

#include "capture_separation_chart.h"
#include "gauss_tableau.h"
#include "hermite_exponential_path.h"

namespace capture_separation {

struct PhysicalSample {
    double energy = 0;
    Arm linearMomentum{};
    double angularMomentum = 0;
    double dampingPower = 0;
    Arm normalForce{};
    double angularRate = 0;
    double captureCouple = 0;
    std::vector<Arm> captureForces;
};

// At a fixed horizontal face the support body has zero vertical and angular
// acceleration, and zero angular velocity. Removing both normals leaves the
// opposite of their net force and moment, with no change to the body's state.
inline Arm freeCornerAccelerations(const implicit_planar::World& definition, const Arm& normals) {
    const auto& body = definition.bodies.at(definition.supportBody);
    const double vertical = -(normals[0] + normals[1]) / body.mass;
    const double angular = -definition.halfExtent * (normals[0] - normals[1]) / body.inertia;
    const double edgeAcceleration = definition.halfExtent * angular;
    return {vertical + edgeAcceleration, vertical - edgeAcceleration};
}

inline std::vector<implicit_planar::Body> physicalBodies(const implicit_planar::World& definition,
                                                        const Chart& chart, const Vector& state) {
    auto bodies = definition.bodies;
    const auto geometry = chart.lift(state);
    const auto count = chart.dimension();
    for (std::size_t row = 0; row < geometry.pose.size(); ++row) {
        auto& body = bodies[row / 3];
        body.q[row % 3] = geometry.pose[row];
        double speed = 0;
        for (std::size_t column = 0; column < count; ++column) {
            speed += geometry.jacobian[row * count + column] * state[count + column];
        }
        body.v[row % 3] = speed;
    }
    return bodies;
}

// Rebuild the physical loads from the original body endpoints, without using
// the frozen operator or inferring forces from the trial's acceleration.
inline PhysicalSample observe(const implicit_planar::World& definition, const Chart& chart,
                              const Vector& state) {
    auto world = definition;
    world.bodies = physicalBodies(definition, chart, state);

    PhysicalSample result;
    result.energy = world.energy();
    const std::size_t supported = world.supportBody;
    const auto& support = world.bodies[supported];
    implicit_planar::Vec supportLoad{support.mass * world.gravity, 0, 0};
    for (const auto& body : world.bodies) {
        for (std::size_t axis = 0; axis < 2; ++axis) {
            result.linearMomentum[axis] += body.mass * body.v[axis];
        }
        result.angularMomentum += body.inertia * body.v[2] +
                                  body.mass * (body.q[0] * body.v[1] - body.q[1] * body.v[0]);
        result.angularRate -= body.q[1] * body.mass * world.gravity;
    }
    for (const auto& capture : world.captures) {
        const auto a = implicit_planar::point(world.bodies[capture.a], capture.pa);
        const auto b = implicit_planar::point(world.bodies[capture.b], capture.pb);
        const auto va = implicit_planar::speed(world.bodies[capture.a], a);
        const auto vb = implicit_planar::speed(world.bodies[capture.b], b);
        const Arm separation{a.y - b.y, a.z - b.z};
        const Arm relativeVelocity{va[0] - vb[0], va[1] - vb[1]};
        const Arm force{-world.stiffness * separation[0] - world.damping * relativeVelocity[0],
                        -world.stiffness * separation[1] - world.damping * relativeVelocity[1]};
        result.dampingPower -= world.damping * (relativeVelocity[0] * relativeVelocity[0] +
                                               relativeVelocity[1] * relativeVelocity[1]);
        const double couple = separation[0] * force[1] - separation[1] * force[0];
        result.angularRate += couple;
        result.captureCouple += couple;
        result.captureForces.push_back(force);
        if (static_cast<std::size_t>(capture.a) == supported) {
            supportLoad[0] += force[0];
            supportLoad[2] += a.ry * force[1] - a.rz * force[0];
        }
        if (static_cast<std::size_t>(capture.b) == supported) {
            supportLoad[0] -= force[0];
            supportLoad[2] -= b.ry * force[1] - b.rz * force[0];
        }
    }
    if (const auto held = chart.retainedCornerIndex()) {
        // Moment balance about the retained corner eliminates the reaction.
        // Use the centre's resulting vertical acceleration to read it back.
        const auto point = implicit_planar::point(support, world.corner(static_cast<int>(*held)));
        const double heightBias = point.ry * (support.v[2] * support.v[2]);
        const double cornerInertia = support.inertia + support.mass * point.rz * point.rz;
        const double tiltAcceleration = (supportLoad[2] + point.rz * (supportLoad[0] - support.mass * heightBias)) /
                                       cornerInertia;
        const double normal = support.mass * (point.rz * tiltAcceleration + heightBias) - supportLoad[0];
        result.normalForce[*held] = normal;
        result.angularRate -= point.z * normal;
        return result;
    }
    // The chart fixes normal and angular motion. Recover each corner's
    // reaction from the supported body's two physical balance equations.
    const double normal = -supportLoad[0];
    const double moment = -supportLoad[2];
    result.normalForce = {.5 * (normal + moment / world.halfExtent),
                          .5 * (normal - moment / world.halfExtent)};
    result.angularRate += moment - support.q[1] * normal;
    return result;
}

struct ContinuousBalance {
    PhysicalSample start;
    PhysicalSample end;
    double dampingWork = 0;
    double normalImpulse = 0;
    double angularImpulse = 0;
    double captureCoupleImpulse = 0;
    std::vector<Arm> captureImpulses;
    // Sampling can reject an active face but cannot certify continuous support.
    double sampledMinimumNormal = std::numeric_limits<double>::infinity();
};

inline ContinuousBalance integrateBalance(const implicit_planar::World& definition, const Chart& chart,
                                          const polynomial_exponential::HermitePath& path,
                                          const polynomial_exponential::PathValues& trial,
                                          const Vector& times, double endTime) {
    if (!(endTime > 0 && endTime <= times.back())) {
        throw std::invalid_argument("Invalid exponential support balance duration");
    }
    ContinuousBalance result;
    result.start = observe(definition, chart, trial.nodes.front());
    result.end = observe(definition, chart, endTime == times.back() ? trial.nodes.back()
                                                                     : path.sample(trial, endTime).state);
    result.captureImpulses.resize(definition.captures.size());
    result.sampledMinimumNormal = std::min({result.start.normalForce[0], result.start.normalForce[1],
                                            result.end.normalForce[0], result.end.normalForce[1]});
    const director_planar::GaussTableau table;
    for (std::size_t panel = 1; panel < times.size() && times[panel - 1] < endTime; ++panel) {
        const double width = std::min(times[panel], endTime) - times[panel - 1];
        for (int node = 0; node < table.stages; ++node) {
            const double time = times[panel - 1] + width * table.nodes[node];
            const double weight = width * table.weights[node];
            const auto sample = observe(definition, chart, path.sample(trial, time).state);
            if (!std::isfinite(sample.normalForce[0]) || !std::isfinite(sample.normalForce[1])) {
                throw std::runtime_error("Nonfinite exponential support reaction");
            }
            result.dampingWork += weight * sample.dampingPower;
            result.normalImpulse += weight * (sample.normalForce[0] + sample.normalForce[1]);
            result.angularImpulse += weight * sample.angularRate;
            result.captureCoupleImpulse += weight * sample.captureCouple;
            for (std::size_t capture = 0; capture < result.captureImpulses.size(); ++capture) {
                for (std::size_t axis = 0; axis < 2; ++axis) {
                    result.captureImpulses[capture][axis] += weight * sample.captureForces[capture][axis];
                }
            }
            result.sampledMinimumNormal = std::min({result.sampledMinimumNormal,
                                                    sample.normalForce[0], sample.normalForce[1]});
        }
    }
    return result;
}

inline ContinuousBalance integrateBalance(const implicit_planar::World& definition, const Chart& chart,
                                          const polynomial_exponential::HermitePath& path,
                                          const polynomial_exponential::PathValues& trial,
                                          const Vector& times) {
    return integrateBalance(definition, chart, path, trial, times, times.back());
}

} // namespace capture_separation
