#pragma once

#include "capture_separation_chart.h"
#include "validated_linear_flow.h"

#include <optional>

namespace capture_separation {

template<class Scalar>
struct ReleaseRateResponse {
    std::array<Scalar, 2> cornerGapJerk;
    std::array<Scalar, 2> reactionRate;
};

// Local response at an exact horizontal-face handoff. Removed reactions must
// be zero at the event; then the two paths have the same q, v and acceleration.
// Differentiating the change in contact acceleration gives W*(lambda'-N'),
// where W=J*M^-1*J^T. The change in W contributes zero at that instant because
// lambda=N there. This does not prove the event or a continuous outgoing path.
namespace detail {

template<class Scalar>
inline ReleaseRateResponse<Scalar> releaseRateResponse(const implicit_planar::World& world,
                                                      const std::array<Scalar, 2>& fixedFaceRate,
                                                      std::optional<std::size_t> retainedCorner) {
    const auto& body = world.bodies.at(world.supportBody);
    const Scalar hSquared = Scalar(world.halfExtent) * world.halfExtent;
    const Scalar translation = Scalar(1) / body.mass;
    const Scalar rotation = hSquared / body.inertia;
    const Scalar diagonal = translation + rotation;
    const Scalar offDiagonal = translation - rotation;
    if (!retainedCorner) {
        return {{-diagonal * fixedFaceRate[0] - offDiagonal * fixedFaceRate[1],
                 -offDiagonal * fixedFaceRate[0] - diagonal * fixedFaceRate[1]}, {0, 0}};
    }

    const auto held = *retainedCorner;
    if (held >= 2) {
        throw std::invalid_argument("Retained face corner must be 0 or 1");
    }
    const auto released = 1 - held;
    // Eliminating the retained row gives the Schur complement. Evaluate it
    // without subtracting nominally equal terms when one inverse inertia is small.
    const Scalar releasedResponse = Scalar(4) / (body.mass + Scalar(body.inertia) / hSquared);
    ReleaseRateResponse<Scalar> result{};
    result.cornerGapJerk[released] = -releasedResponse * fixedFaceRate[released];
    result.reactionRate[held] = fixedFaceRate[held] + (offDiagonal / diagonal) * fixedFaceRate[released];
    return result;
}

} // namespace detail

inline ReleaseRateResponse<double> releaseRateResponse(const implicit_planar::World& world,
                                                      const Arm& fixedFaceRate,
                                                      std::optional<std::size_t> retainedCorner) {
    return detail::releaseRateResponse(world, fixedFaceRate, retainedCorner);
}

inline ReleaseRateResponse<validated_flow::Interval> boundReleaseRateResponse(
    const implicit_planar::World& world, const std::array<validated_flow::Interval, 2>& fixedFaceRate,
    std::optional<std::size_t> retainedCorner) {
    return detail::releaseRateResponse(world, fixedFaceRate, retainedCorner);
}

} // namespace capture_separation
