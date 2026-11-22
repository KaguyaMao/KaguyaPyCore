#pragma once

#include "capture_reaction_certificate.h"
#include "validated_planar_geometry.h"

namespace capture_separation {

// Return a point result only if this addition is exact in binary64.
inline std::optional<double> exactSum(double a, double b) {
    const double sum = a + b;
    if (!std::isfinite(sum)) {
        return std::nullopt;
    }
    const double large = std::abs(a) >= std::abs(b) ? a : b;
    const double small = std::abs(a) >= std::abs(b) ? b : a;
    return (sum - large) == small ? std::optional(sum) : std::nullopt;
}

// Compare exact binary products without overflow or underflow. Nonzero
// mantissas multiply in [.25,1); the fma residual recovers rounding error.
struct BinaryProduct {
    double high;
    double low;
    int exponent;

    static BinaryProduct of(double a, double b) {
        if (a == 0 || b == 0) {
            return {0, 0, 0};
        }
        int ea;
        int eb;
        const double ma = std::frexp(a, &ea);
        const double mb = std::frexp(b, &eb);
        const double high = ma * mb;
        const double low = std::fma(ma, mb, -high);
        int normalize;
        const double fraction = std::frexp(high, &normalize);
        return {fraction, std::ldexp(low, -normalize), ea + eb + normalize};
    }
    bool operator==(const BinaryProduct& other) const {
        return high == other.high && low == other.low && exponent == other.exponent;
    }
};

inline std::optional<double> exactProduct(double a, double b) {
    const double rounded = a * b;
    if (std::isfinite(rounded) && BinaryProduct::of(a, b) == BinaryProduct::of(rounded, 1)) {
        return rounded;
    }
    return std::nullopt;
}

// In horizontal corner coordinates the incoming force times 2*h is
// -m*g*h + sum[(-h +/- arm_z)*F_y -/+ arm_y*F_z]. Its zero defines the
// event. Prove the stored outgoing angular acceleration vanishes there
// by exact proportionality of the two affine rows. If arithmetic cannot
// represent a load coefficient exactly this sufficient test is inconclusive.
inline bool zeroAngularAccelerationAtRelease(const implicit_planar::World& world, const Chart& corner,
                                            const SingleCornerReleaseEvent& event, const Vector& generator,
                                            const Vector& firstPolynomial) {
    const auto count = corner.dimension();
    const auto size = 2 * count + 1;
    const auto tilt = corner.supportTiltIndex().value();
    if (event.releasedCorner != 1 - corner.retainedCornerIndex().value() ||
        event.cornerState.size() + 1 != size || generator.size() != size * size ||
        firstPolynomial.size() < count || !event.cornerState[tilt].zero() ||
        !event.cornerState[count + tilt].zero()) {
        return false;
    }
    Vector load(size);
    const auto weight = exactProduct(world.bodies.at(world.supportBody).mass, -world.gravity);
    const auto constant = weight ? exactProduct(*weight, world.halfExtent) : std::nullopt;
    if (!constant || *constant == 0) {
        return false;
    }
    load.back() = *constant;
    bool represented = true;
    const double sign = event.releasedCorner == 0 ? 1 : -1;
    corner.visitSupportCaptures([&](std::size_t first, const Arm& arm) {
        const auto y = exactSum(-world.halfExtent, sign * arm[1]);
        const std::array factors{y, std::optional(-sign * arm[0])};
        for (std::size_t axis = 0; axis < 2; ++axis) {
            if (!factors[axis]) {
                represented = false;
                continue;
            }
            const auto elastic = exactProduct(*factors[axis], world.stiffness);
            const auto viscous = exactProduct(*factors[axis], world.damping);
            if (!elastic || !viscous) {
                represented = false;
                continue;
            }
            load[first + axis] = *elastic;
            load[count + first + axis] = *viscous;
        }
    });
    const auto* row = generator.data() + (count + tilt) * size;
    const auto affine = exactSum(row[size - 1], firstPolynomial[tilt]);
    if (!represented || !affine) {
        return false;
    }
    for (std::size_t j = 0; j + 1 < size; ++j) {
        if (!event.cornerState[j].zero() &&
            !(BinaryProduct::of(row[j], *constant) == BinaryProduct::of(load[j], *affine))) {
            return false;
        }
    }
    return true;
}

// For zero initial angle, angular speed and angular acceleration, an
// outward angular jerk fixes the sign throughout the first panel. The
// endpoint bounds integrate that jerk three times with outward rounding.
struct InitialTiltBounds {
    validated_flow::Interval angle;
    validated_flow::Interval speed;
    validated_flow::Interval jerk;
};

inline std::optional<InitialTiltBounds> initialTiltBounds(
    const Chart& corner, const validated_flow::Panel& panel, const Vector& generator,
    const Vector& polynomial, double duration) {
    using namespace validated_flow;
    const auto count = corner.dimension();
    const auto size = 2 * count + 1;
    const auto tilt = corner.supportTiltIndex().value();
    const auto* kinematic = generator.data() + tilt * size;
    for (std::size_t j = 0; j < size; ++j) {
        if (kinematic[j] != (j == count + tilt ? 1 : 0)) {
            return std::nullopt;
        }
    }
    const double sign = *corner.retainedCornerIndex() == 0 ? -1 : 1;
    std::vector<std::array<double, 2>> pending{{0, 1}};
    std::optional<Interval> panelJerk;
    unsigned visited = 0;
    while (!pending.empty()) {
        const auto [left, right] = pending.back();
        pending.pop_back();
        if (++visited > 8192) {
            return std::nullopt;
        }
        const auto box = panel.stateRange(left, right);
        if (box && (*box)[tilt].magnitude() <= 1) {
            const auto rates = panel.stateRates(*box, left, right);
            Interval jerk;
            // Normalized derivative d(alpha)/ds = A*x_s + p_s.
            for (std::size_t degree = polynomial.size() / count; --degree > 0;) {
                jerk = jerk * Interval(left, right) + Interval(polynomial[degree * count + tilt]) * double(degree);
            }
            for (std::size_t j = 0; j < rates.size(); ++j) {
                jerk += Interval(generator[(count + tilt) * size + j]) * rates[j];
            }
            jerk = jerk / duration;
            const auto oriented = Interval(sign) * jerk;
            if (oriented.lower > 0) {
                panelJerk = panelJerk ? Interval(std::min(panelJerk->lower, jerk.lower),
                                                  std::max(panelJerk->upper, jerk.upper)) : jerk;
                continue;
            }
            if (oriented.upper <= 0) {
                return std::nullopt;
            }
        }
        const double middle = left + .5 * (right - left);
        if (middle == left || middle == right) {
            return std::nullopt;
        }
        pending.push_back({middle, right});
        pending.push_back({left, middle});
    }
    const Interval jerk = panelJerk.value();
    const auto squareTime = Interval(duration) * duration;
    return InitialTiltBounds{jerk * squareTime * duration / 6, jerk * squareTime / 2, jerk};
}

} // namespace capture_separation
