#pragma once

#include "capture_separation_chart.h"
#include <complex>

namespace capture_separation {

// Free motion in world centre coordinates except for the previously held
// body's vertical coordinate: store its corner gap and normal velocity.
// This is an invertible change of variables, including after separation.
class FreeReleaseField {
    const implicit_planar::World& world;
    const std::size_t corner;

public:
    FreeReleaseField(const implicit_planar::World& definition, std::size_t released)
        : world(definition), corner(released) {
        if (corner >= 2 || world.damping != 0) {
            throw std::invalid_argument("Free release derivative requires undamped captures and a lower corner");
        }
    }

    template<class Scalar>
    std::vector<Scalar> acceleration(const std::vector<Scalar>& state) const {
        using std::cos;
        using std::sin;
        const auto count = 3 * world.bodies.size();
        const auto row = 3 * std::size_t(world.supportBody);
        auto position = state;
        const auto rotate = [&](std::size_t bodyRow, const Arm& arm) {
            const auto angle = position[bodyRow + 2];
            const auto c = cos(angle);
            const auto s = sin(angle);
            return std::array<Scalar, 2>{c * arm[0] - s * arm[1], s * arm[0] + c * arm[1]};
        };
        const auto pivot = rotate(row, world.corner(static_cast<int>(corner)));
        position[row] = world.floor + state[row] - pivot[0];
        std::vector<Scalar> load(count);
        for (std::size_t b = 0; b < world.bodies.size(); ++b) {
            load[3 * b] = Scalar(world.gravity) * world.bodies[b].mass;
        }
        for (const auto& edge : world.captures) {
            const auto a = 3 * std::size_t(edge.a);
            const auto b = 3 * std::size_t(edge.b);
            const auto ra = rotate(a, edge.pa);
            const auto rb = rotate(b, edge.pb);
            const auto fy = world.stiffness * (position[b] + rb[0] - position[a] - ra[0]);
            const auto fz = world.stiffness * (position[b + 1] + rb[1] - position[a + 1] - ra[1]);
            load[a] += fy;
            load[a + 1] += fz;
            load[a + 2] += ra[0] * fz - ra[1] * fy;
            load[b] -= fy;
            load[b + 1] -= fz;
            load[b + 2] -= rb[0] * fz - rb[1] * fy;
        }
        for (std::size_t i = 0; i < count; ++i) {
            const auto& body = world.bodies[i / 3];
            load[i] = load[i] / (i % 3 == 2 ? body.inertia : body.mass);
        }
        const auto omega = state[count + row + 2];
        load[row] -= pivot[1] * load[row + 2] + pivot[0] * (omega * omega);
        return load;
    }

    Vector accelerationTangent(const Vector& initial) const {
        const auto count = initial.size() / 2;
        constexpr double increment = 1e-25;
        Vector tangent(count * 2 * count);
        std::vector<std::complex<double>> perturbed(initial.begin(), initial.end());
        for (std::size_t j = 0; j < 2 * count; ++j) {
            perturbed[j].imag(increment);
            const auto value = acceleration(perturbed);
            for (std::size_t i = 0; i < count; ++i) {
                tangent[i * 2 * count + j] = value[i].imag() / increment;
            }
            perturbed[j].imag(0);
        }
        return tangent;
    }

    std::pair<Vector, Vector> valueAndSlope(const Vector& state, bool zeroLoadHandoff) const {
        const auto count = state.size() / 2;
        auto value = acceleration(state);
        if (zeroLoadHandoff) {
            // The incoming retained reaction is zero at this event. Free and
            // constrained normal acceleration therefore agree exactly there.
            value[3 * world.supportBody] = 0;
        }
        constexpr double increment = 1e-25;
        std::vector<std::complex<double>> changed(state.size());
        for (std::size_t i = 0; i < count; ++i) {
            changed[i] = {state[i], increment * state[count + i]};
            changed[count + i] = {state[count + i], increment * value[i]};
        }
        changed.back() = 1;
        const auto differentiated = acceleration(changed);
        Vector slope(count);
        for (std::size_t i = 0; i < count; ++i) {
            slope[i] = differentiated[i].imag() / increment;
        }
        return {std::move(value), std::move(slope)};
    }
};

} // namespace capture_separation
