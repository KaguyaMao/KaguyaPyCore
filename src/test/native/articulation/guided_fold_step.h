#pragma once

#include "fold_approach.h"
#include "fold_supported_remainder.h"

namespace material_surface {
struct GuidedFoldStep {
    std::optional<FoldArrival> entrance;
    std::optional<FoldArrival> stop;
    std::optional<ContactPhaseResult> impact;
    SupportedRemainder remainder;
    int updates;
};

// The supported interval is expressed in the prismatic coordinate frame.
// The kinematic support translates along that axis throughout the step.
// Every impulse history is retained through the final shape installation.
template<class Sample>
GuidedFoldStep solveGuidedFold(const FoldMotion& start, double lower, double upper,
                              double nearLeft, double nearRight, double supportVelocity,
                              double axialMass, double normalForce, double friction, double dt,
                              int budget, Sample sample) {
    int remaining = budget;
    GuidedFoldStep result{};
    auto state = start;
    const double boundary = start.velocity > 0 ? upper : lower;
    // The same-direction remainder path proves the slip sign and rejects
    // a crossing excursion before allowing the state to be installed.
    if (std::abs(start.velocity) > std::abs(supportVelocity)) {
        const auto near = start.velocity > 0 ? nearLeft : nearRight;
        auto supported = [&](double time, double x, double v, double duration, int updates) {
            return sample(time, x, v, duration, updates, true);
        };
        if ((near - start.coordinate) * start.velocity > 0) {
            result.entrance = approachBoundary(state, near, supportVelocity, dt, axialMass, remaining, supported);
            state = result.entrance->state;
        }
        result.stop = approachBoundary(state, boundary, 0, dt, axialMass, remaining, supported);
        state = result.stop->state;
        // A contact first reached at the right boundary of this interval
        // is active at the start of the next Bullet step. All normal and
        // tangential loads up to arrival already belong to the approach.
        if (state.time == dt) {
            result.remainder.coordinate = state.coordinate;
            result.remainder.rate = state.velocity;
            result.updates = budget - remaining;
            return result;
        }
        if (remaining < 1) {
            throw std::domain_error("Missing update for stop impact");
        }
        result.impact = sample(state.time, boundary, state.velocity, dt - state.time, remaining, false);
        remaining -= result.impact->iterations;
        if (btFabs(result.impact->jointVelocity) > 1e-10) {
            throw std::domain_error("Prismatic stop impact did not close");
        }
        state.coordinate = boundary;
        state.velocity = result.impact->jointVelocity;
    }
    result.remainder = supportedRemainder(lower, upper, state.coordinate, state.velocity, axialMass,
            nearLeft + supportVelocity * state.time, nearRight + supportVelocity * state.time,
            supportVelocity, normalForce, friction, dt - state.time, remaining);
    result.updates = budget - remaining + result.remainder.evaluations;
    return result;
}
} // namespace material_surface
