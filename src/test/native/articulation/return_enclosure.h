#pragma once

#include "single_corner_certificate.h"

namespace capture_separation {

// Apply the single frictionless normal impulse to every possible state
// at the descending root. The row in centre coordinates is (1, 0, -rz).
inline validated_flow::Values inelasticCornerState(const implicit_planar::World& world, const Chart& chart,
                                                  validated_flow::Values state, double chosenImpulse) {
    using namespace validated_flow;
    const auto rows = 3 * world.bodies.size();
    const auto owner = std::size_t(world.supportBody);
    const auto row = 3 * owner;
    const auto local = world.corner(*chart.retainedCornerIndex());
    const auto [s, c] = planarSinCos(state.at(row + 2));
    const auto rz = s * local[0] + c * local[1];
    const auto& body = world.bodies.at(owner);
    const auto incoming = state.at(rows + row) - rz * state.at(rows + row + 2);
    const auto response = Interval(1) / body.mass + square(rz) / body.inertia;
    const auto impulse = -incoming / response;
    if (!(incoming.upper < 0 && chosenImpulse >= impulse.lower && chosenImpulse <= impulse.upper)) {
        throw std::runtime_error("Installed impulse outside enclosing inelastic response");
    }
    state[rows + row] += impulse / body.mass;
    state[rows + row + 2] -= rz * impulse / body.inertia;
    return chart.eventCoordinates(state);
}

// Bound the stored forced path at every admissible endpoint time, including
// windows that straddle knots. The affine coordinate is not a dynamic row.
inline validated_flow::Values cornerEndpointWindow(const Chart& chart, const Vector& generator,
                                                   validated_flow::Values anchor, const Vector& times,
                                                   const polynomial_exponential::Samples& coefficients,
                                                   validated_flow::Interval duration) {
    using namespace validated_flow;
    if (!(duration.lower > 0 && duration.upper <= times.back())) {
        throw std::invalid_argument("Corner endpoint time beyond stored path");
    }
    Values endpoint;
    for (std::size_t i = 0; i < coefficients.size(); ++i) {
        const double width = times[i + 1] - times[i];
        const auto panel = hermitePanel(generator, anchor, coefficients[i], width);
        if (duration.lower <= times[i + 1] && duration.upper >= times[i]) {
            const auto range = (duration - times[i]) / width;
            const auto box = panel.stateRange(std::max(0., range.lower), std::min(1., range.upper));
            if (!box) {
                throw std::runtime_error("Unresolved endpoint interval on retained corner");
            }
            if (endpoint.empty()) {
                endpoint = *box;
            } else {
                for (std::size_t j = 0; j < endpoint.size(); ++j) {
                    endpoint[j] = {std::min(endpoint[j].lower, (*box)[j].lower),
                                   std::max(endpoint[j].upper, (*box)[j].upper)};
                }
            }
        }
        anchor = panel.endpoint();
    }
    endpoint.emplace_back(1);
    const auto geom = chart.lift(endpoint);
    auto physical = geom.pose;
    for (std::size_t i = 0; i < geom.pose.size(); ++i) {
        Interval speed;
        for (std::size_t j = 0; j < chart.dimension(); ++j) {
            speed += geom.jacobian[i * chart.dimension() + j] * endpoint[chart.dimension() + j];
        }
        physical.push_back(speed);
    }
    return physical;
}

} // namespace capture_separation
