#pragma once

#include "free_release_field.h"
#include "validated_planar_geometry.h"

namespace capture_separation {

// Position and velocity on a stored free panel. Its acceleration is a
// polynomial in normalized time. Integrate that polynomial twice exactly,
// with interval evaluation for the event-time and state uncertainty.
inline validated_flow::Values freePanelState(const validated_flow::Values& start, const Vector& coefficients,
                                            double width, validated_flow::Interval fraction) {
    using namespace validated_flow;
    const auto count = start.size() / 2;
    auto state = start;
    const auto elapsed = fraction * width;
    for (std::size_t i = 0; i < count; ++i) {
        Interval impulse;
        Interval displacement;
        for (std::size_t k = coefficients.size() / count; k-- > 0;) {
            const auto force = Interval(coefficients[k * count + i]) / double(k + 1);
            impulse = impulse * fraction + force;
            displacement = displacement * fraction + force / double(k + 2);
        }
        state[i] += elapsed * (start[count + i] + elapsed * displacement);
        state[count + i] += elapsed * impulse;
    }
    return state;
}



// A value and its first two derivatives along the stored trajectory. All
// components enclose the full cell. This bounds how quickly the residual
// may change after evaluating it more tightly at the left endpoint.
struct TimeDerivative {
    validated_flow::Interval value;
    validated_flow::Interval rate;
    validated_flow::Interval second;
    TimeDerivative(double value = 0) : value(value) {}
    TimeDerivative(validated_flow::Interval value, validated_flow::Interval rate, validated_flow::Interval second = 0)
        : value(value), rate(rate), second(second) {}
    friend TimeDerivative operator-(TimeDerivative a) {
        return {-a.value, -a.rate, -a.second};
    }
    friend TimeDerivative operator+(TimeDerivative a, TimeDerivative b) {
        return {a.value + b.value, a.rate + b.rate, a.second + b.second};
    }
    friend TimeDerivative operator-(TimeDerivative a, TimeDerivative b) {
        return {a.value - b.value, a.rate - b.rate, a.second - b.second};
    }
    friend TimeDerivative operator*(TimeDerivative a, TimeDerivative b) {
        return {a.value * b.value, a.value * b.rate + a.rate * b.value,
                a.second * b.value + 2 * a.rate * b.rate + a.value * b.second};
    }
    friend TimeDerivative operator/(TimeDerivative a, double divisor) {
        return {a.value / divisor, a.rate / divisor, a.second / divisor};
    }
    TimeDerivative& operator+=(TimeDerivative other) {
        return *this = *this + other;
    }
    TimeDerivative& operator-=(TimeDerivative other) {
        return *this = *this - other;
    }
    friend TimeDerivative sin(TimeDerivative a) {
        const auto [s, c] = validated_flow::planarSinCos(a.value);
        return {s, c * a.rate, c * a.second - s * validated_flow::square(a.rate)};
    }
    friend TimeDerivative cos(TimeDerivative a) {
        const auto [s, c] = validated_flow::planarSinCos(a.value);
        return {c, -s * a.rate, -s * a.second - c * validated_flow::square(a.rate)};
    }
};

struct FreeBodyDefect {
    validated_flow::Values impulses;
    validated_flow::Interval work;
};

inline void accumulateFreePanelDefect(const implicit_planar::World& world, const FreeReleaseField& field,
                                 std::size_t released, const validated_flow::Values& state, const Vector& polynomial,
                                 double width, FreeBodyDefect& result, unsigned cells) {
    using namespace validated_flow;
    const auto count = state.size() / 2;
    const auto terms = polynomial.size() / count;
    const auto pivot = 3 * std::size_t(world.supportBody);
    for (unsigned cell = 0; cell < cells; ++cell) {
        const double left = double(cell) / cells;
        const double right = double(cell + 1) / cells;
        const Interval range(left, right);
        const auto time = Interval(width) / double(cells);
        const auto start = freePanelState(state, polynomial, width, left);
        const auto box = freePanelState(state, polynomial, width, range);
        std::vector<TimeDerivative> startJet(state.size());
        std::vector<TimeDerivative> jet(state.size());
        Values residual(count);
        Values snap(count);
        Values initialJerk(count);
        for (std::size_t i = 0; i < count; ++i) {
            Interval startAcceleration;
            Interval acceleration;
            Interval jerk;
            for (std::size_t k = terms; k-- > 0;) {
                const Interval coefficient(polynomial[k * count + i]);
                acceleration = acceleration * range + coefficient;
                startAcceleration = startAcceleration * left + coefficient;
                if (k > 0) {
                    jerk = jerk * range + coefficient * double(k);
                    initialJerk[i] = initialJerk[i] * left + coefficient * double(k);
                }
                if (k > 1) {
                    snap[i] = snap[i] * range + coefficient * double(k * (k - 1));
                }
            }
            jerk = jerk / width;
            initialJerk[i] = initialJerk[i] / width;
            snap[i] = snap[i] / width / width;
            startJet[i] = {start[i], start[count + i]};
            startJet[count + i] = {start[count + i], startAcceleration};
            jet[i] = {box[i], box[count + i], acceleration};
            jet[count + i] = {box[count + i], acceleration, jerk};
            residual[i] = startAcceleration;
        }
        const auto initialField = field.acceleration(startJet);
        const auto derivative = field.acceleration(jet);
        const Interval elapsed(0, time.upper);
        for (std::size_t i = 0; i < count; ++i) {
            residual[i] -= initialField[i].value;
            residual[i] += elapsed * (initialJerk[i] - initialField[i].rate) +
                           square(elapsed) / 2 * (snap[i] - derivative[i].second);
        }
        const auto [sine, cosine] = planarSinCos(box[pivot + 2]);
        const auto local = world.corner(static_cast<int>(released));
        const auto rz = sine * local[0] + cosine * local[1];
        residual[pivot] += rz * residual[pivot + 2];
        Interval power;
        for (std::size_t i = 0; i < count; ++i) {
            const auto& body = world.bodies.at(i / 3);
            const double inertia = i % 3 == 2 ? body.inertia : body.mass;
            const auto force = Interval(inertia) * residual[i];
            auto velocity = box[count + i];
            if (i == pivot) {
                velocity += rz * box[count + pivot + 2];
            }
            power += force * velocity;
            result.impulses[i] += time * force.magnitude();
        }
        result.work += time * power.magnitude();
    }
}

// Only the proof mesh is refined. The fitted forcing, event state, and
// physical update count are identical at every resolution. Use the fraction
// of audited time as the panel's share of the impulse/work budget; the
// caller still applies its combined multi-phase norm and endpoint checks.
inline void boundFreePanelDefect(const implicit_planar::World& world, const FreeReleaseField& field,
                                 std::size_t released, const validated_flow::Values& state, const Vector& polynomial,
                                 double width, FreeBodyDefect& total, double horizon = 0) {
    const auto rows = state.size() / 2;
    for (unsigned cells = 16; ; cells *= 4) {
        FreeBodyDefect panel{validated_flow::Values(rows), {}};
        accumulateFreePanelDefect(world, field, released, state, polynomial, width, panel, cells);
        const double share = horizon > 0 ? width / horizon : 1.;
        bool fits = panel.work.upper <= share * 1e-6;
        for (std::size_t i = 0; i < rows; i += 3) {
            fits = fits && std::hypot(panel.impulses[i].upper, panel.impulses[i + 1].upper) <= share * 1e-8 &&
                   panel.impulses[i + 2].upper <= share * 1e-8;
        }
        if (fits || cells >= 256 || horizon == 0) {
            for (std::size_t i = 0; i < rows; ++i) {
                total.impulses[i] += panel.impulses[i];
            }
            total.work += panel.work;
            return;
        }
    }
}

} // namespace capture_separation
