#pragma once

#include "distributed_patch_friction.h"
#include <algorithm>

namespace material_surface {
// Independent 1-D integral for the rectangular test support. Uniform
// pressure along the track gives a constant friction bound per metre.
inline PatchTraction rectangularSlidingTraction(double begin, double end, double outer, double fold,
                                                double supportSpeed, double initialRate, double endRate,
                                                double limitPerMetre) {
    const double a = std::max(begin, std::min(outer, fold));
    const double b = std::min(end, std::max(outer, fold));
    if (!(a < b)) {
        return {};
    }
    const double zero = endRate == 0 ? a : outer + supportSpeed * (fold - outer) / endRate;
    const double cut = std::clamp(zero, a, b);
    PatchTraction expected;
    double start = a;
    for (const double finish : {cut, b}) {
        const double weight = ((start + finish) / 2 - outer) / (fold - outer);
        const double slip = weight * endRate - supportSpeed;
        const double impulse = -std::copysign(limitPerMetre, slip) * (finish - start);
        expected.impulse += impulse;
        expected.jointImpulse += weight * impulse;
        start = finish;
    }
    expected.relativeWork = expected.jointImpulse * (initialRate + endRate) / 2 - supportSpeed * expected.impulse;
    return expected;
}
} // namespace material_surface
