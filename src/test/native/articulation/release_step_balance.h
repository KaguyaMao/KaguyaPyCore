#pragma once

#include "capture_exponential_balance.h"
#include "validated_planar_geometry.h"

namespace capture_separation {

// Integrate the original Cartesian spring and contact loads on all phases
// for comparison with endpoint momenta. The integration limits used for
// this numerical readback are the centres of the validated event windows.
struct ReleaseStepBalance {
    std::vector<Arm> captures;
    std::vector<implicit_planar::Vec> bodies;
    double normal = 0;
    double angular = 0;
    double couple = 0;

    explicit ReleaseStepBalance(const implicit_planar::World& world)
        : captures(world.captures.size()), bodies(world.bodies.size()) {}

    void accumulate(const implicit_planar::World& world, const std::vector<implicit_planar::Body>& pose,
                    const Arm& reactions, double weight) {
        for (std::size_t i = 0; i < pose.size(); ++i) {
            const double gravityImpulse = weight * pose[i].mass * world.gravity;
            bodies[i][0] += gravityImpulse;
            angular -= pose[i].q[1] * gravityImpulse;
        }
        for (std::size_t i = 0; i < world.captures.size(); ++i) {
            const auto& edge = world.captures[i];
            const auto a = implicit_planar::point(pose[edge.a], edge.pa);
            const auto b = implicit_planar::point(pose[edge.b], edge.pb);
            const auto va = implicit_planar::speed(pose[edge.a], a);
            const auto vb = implicit_planar::speed(pose[edge.b], b);
            const double y = weight * (world.stiffness * (b.y - a.y) + world.damping * (vb[0] - va[0]));
            const double z = weight * (world.stiffness * (b.z - a.z) + world.damping * (vb[1] - va[1]));
            captures[i][0] += y;
            captures[i][1] += z;
            implicit_planar::add(bodies, edge.a, a, y, z);
            implicit_planar::add(bodies, edge.b, b, -y, -z);
            const double moment = (a.y - b.y) * z - (a.z - b.z) * y;
            angular += moment;
            couple += moment;
        }
        for (std::size_t i = 0; i < reactions.size(); ++i) {
            if (!(reactions[i] >= 0)) {
                throw std::runtime_error("Negative physical normal load in release step quadrature");
            }
            const auto point = implicit_planar::point(pose[world.supportBody], world.corner(static_cast<int>(i)));
            const double impulse = weight * reactions[i];
            implicit_planar::add(bodies, world.supportBody, point, impulse, 0);
            angular -= point.z * impulse;
            normal += impulse;
        }
    }

    template<class Sample>
    void integrate(const Vector& times, double until, Sample sample) {
        if (!(until > 0 && until <= times.back())) {
            throw std::invalid_argument("Invalid release load quadrature duration");
        }
        const director_planar::GaussTableau table;
        for (std::size_t i = 0; i + 1 < times.size() && times[i] < until; ++i) {
            const double width = std::min(until, times[i + 1]) - times[i];
            for (int j = 0; j < table.stages; ++j) {
                sample(times[i] + width * table.nodes[j], width * table.weights[j]);
            }
        }
    }

    void supported(const implicit_planar::World& world, const Chart& chart,
                   const polynomial_exponential::HermitePath& path, const polynomial_exponential::PathValues& values,
                   const Vector& times, double until) {
        integrate(times, until, [&](double time, double weight) {
            const auto x = path.sample(values, time).state;
            accumulate(world, physicalBodies(world, chart, x), observe(world, chart, x).normalForce, weight);
        });
    }
};

inline double intervalCenter(validated_flow::Interval x) {
    return x.lower + .5 * (x.upper - x.lower);
}

template<class Scalar>
inline std::vector<Scalar> releaseCartesianState(const implicit_planar::World& world, std::size_t released,
                                                std::vector<Scalar> state) {
    using std::cos;
    using std::sin;
    const auto pivot = 3 * std::size_t(world.supportBody);
    const auto count = 3 * world.bodies.size();
    const auto angle = state[pivot + 2];
    const auto c = cos(angle);
    const auto s = sin(angle);
    const auto local = world.corner(static_cast<int>(released));
    state[pivot] = state[pivot] + world.floor - (c * local[0] - s * local[1]);
    state[count + pivot] += (s * local[0] + c * local[1]) * state[count + pivot + 2];
    return state;
}

inline std::vector<implicit_planar::Body> releaseBodies(const implicit_planar::World& world, const Vector& cartesian) {
    auto bodies = world.bodies;
    for (std::size_t i = 0; i < 3 * bodies.size(); ++i) {
        bodies[i / 3].q[i % 3] = cartesian.at(i);
        bodies[i / 3].v[i % 3] = cartesian.at(3 * bodies.size() + i);
    }
    return bodies;
}

} // namespace capture_separation
