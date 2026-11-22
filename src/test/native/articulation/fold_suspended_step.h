#pragma once

#include "fold_suspended_remainder.h"

namespace material_surface {
struct SuspendedPostImpact {
    ContactPhaseResult impact;
    SuspendedRemainder remainder;
};

struct SuspendedFoldStep {
    std::optional<FoldArrival> entrance;
    FoldArrival stop;
    std::optional<SuspendedPostImpact> afterArrival;
    int updates;
};

// The translating support's near edge may become active before the stop.
// Carry the same participant state, signed phase loads and remaining budget
// from one event to the next. Only detached phase worlds are stepped here.
template<class Sample>
SuspendedFoldStep suspendedFoldToStop(FoldMotion start, double lower, double upper, double nearEdge,
                                      double supportSpeed, double mass, double dt, int budget, Sample sample) {
    int remaining = budget;
    const double boundary = start.velocity > 0 ? upper : lower;
    const AttachmentResult* attachments = nullptr;
    auto supported = [&](double t, double x, double v, double h, int updates, std::optional<double> rate = std::nullopt) {
        return sample(t, x, v, h, updates, attachments, false, rate);
    };
    std::optional<FoldArrival> entrance;
    if ((nearEdge - start.coordinate) * start.velocity > 0) {
        entrance = approachWithAttachments(start, nearEdge, supportSpeed, dt, mass, remaining, supported);
        start = entrance->state;
        attachments = &entrance->impulses.attachments;
    }
    auto stop = approachWithAttachments(start, boundary, 0, dt, mass, remaining, supported);
    if (stop.state.time == dt) {
        return {std::move(entrance), std::move(stop), std::nullopt, budget - remaining};
    }
    if (remaining < 1) {
        throw std::domain_error("No update available for instantaneous stop");
    }
    auto impact = sample(stop.state.time, boundary, stop.state.velocity, dt - stop.state.time, remaining,
                         &stop.impulses.attachments, true, std::nullopt);
    remaining -= impact.iterations;
    if (btFabs(impact.jointVelocity) > 1e-10) {
        throw std::domain_error("Suspended fold impact failed stop closure");
    }
    attachments = &impact.attachments;
    auto tail = suspendedFoldRemainder({stop.state.time, boundary, impact.jointVelocity}, lower, upper,
                                       mass, dt, remaining, supported);
    return {std::move(entrance), std::move(stop), SuspendedPostImpact{std::move(impact), std::move(tail)}, budget - remaining};
}
} // namespace material_surface
