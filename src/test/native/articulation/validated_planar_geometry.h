#pragma once

#include "validated_linear_flow.h"

namespace validated_flow {

inline Interval square(Interval x) {
    const double near = x.lower <= 0 && x.upper >= 0 ? 0 : std::min(std::abs(x.lower), std::abs(x.upper));
    const auto lower = std::max(0., (Interval(near) * near).lower);
    const auto upper = (Interval(x.magnitude()) * x.magnitude()).upper;
    return {lower, upper};
}

// On [-1,1] the alternating tails of sin(x)/x and cos(x) start with
// -x^14/15! and -x^14/14!. Both lie between that first term and zero.
inline std::array<Interval, 2> planarSinCos(Interval angle) {
    if (angle.magnitude() > 1) {
        throw std::invalid_argument("Validated planar trigonometry requires |angle| <= 1 rad");
    }
    const Interval x2 = square(angle);
    Interval sine = Interval(1) / 6227020800.;
    Interval cosine = Interval(1) / 479001600.;
    constexpr std::array<double, 6> odd{1, 6, 120, 5040, 362880, 39916800};
    constexpr std::array<double, 6> even{1, 2, 24, 720, 40320, 3628800};
    for (int k = 5; k >= 0; --k) {
        const int sign = k % 2 == 0 ? 1 : -1;
        sine = sine * x2 + Interval(sign) / odd[k];
        cosine = cosine * x2 + Interval(sign) / even[k];
    }
    const auto x4 = x2 * x2;
    const auto x14 = x4 * x4 * x4 * x2;
    const auto tail = Interval(-1, 0) * x14;
    return {angle * (sine + tail / 1307674368000.), cosine + tail / 87178291200.};
}

inline Interval sin(Interval angle) {
    return planarSinCos(angle)[0];
}

inline Interval cos(Interval angle) {
    return planarSinCos(angle)[1];
}

} // namespace validated_flow
