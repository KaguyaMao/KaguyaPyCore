#pragma once

#include "free_recontact.h"
#include "hermite_chord.h"
#include "single_corner_release_trial.h"

namespace capture_separation {

struct FreeReleaseTrial {
    validated_flow::Values endpoint;
    std::size_t updates;
    double gapLower;
    double speedLower;
    FreeBodyDefect defect;
    std::vector<implicit_planar::Body> physicalEndpoint;
    std::optional<validated_flow::Interval> hitSeconds;
};

inline FreeReleaseTrial freeTrialAfterSecondLoss(const implicit_planar::World& world, const Chart& corner,
                                               const SingleCornerReleaseEvent& first,
                                               const SingleCornerReleaseTrial& second, double dt,
                                               ReleaseStepBalance* balance = nullptr) {
    using namespace validated_flow;
    if (!second.certificate.reactionCrossing || second.updates >= 20) {
        throw std::runtime_error("Free trial needs a second release within the update budget");
    }
    const auto& event = *second.certificate.reactionCrossing;
    if (second.certificate.departingGap.status != Sign::Nonnegative ||
        second.certificate.departingGap.certifiedThroughSeconds < event.seconds.upper ||
        event.reactionRate.upper >= 0 || event.departingGap.lower <= 0 ||
        !event.freeFieldGapJerk || event.freeFieldGapJerk->lower <= 0) {
        throw std::runtime_error("Free trial needs a compatible outgoing second root");
    }
    const auto remaining = Interval(dt) - first.seconds - event.seconds;
    if (!(remaining.lower > 0 && remaining.upper <= dt)) {
        throw std::runtime_error("Free trial duration outside the physical step");
    }
    const auto count = 3 * world.bodies.size();
    const auto size = 2 * count + 1;
    const auto pivot = 3 * std::size_t(world.supportBody);
    auto constrained = event.state;
    constrained.emplace_back(1);
    const auto geometry = corner.lift(constrained);
    Values state(2 * count);
    for (std::size_t row = 0; row < count; ++row) {
        if (row != pivot) {
            state[row] = geometry.pose[row];
            for (std::size_t j = 0; j < corner.dimension(); ++j) {
                state[count + row] += geometry.jacobian[row * corner.dimension() + j] *
                                      event.state[corner.dimension() + j];
            }
        }
    }
    Vector reference;
    for (const auto& x : state) {
        reference.push_back(x.lower + .5 * (x.upper - x.lower));
    }
    reference.push_back(1);
    Vector generator(size * size);
    for (std::size_t i = 0; i < count; ++i) {
        generator[i * size + count + i] = 1;
    }
    const FreeReleaseField field(world, *corner.retainedCornerIndex());
    // The undamped free oscillator has no decaying startup timescale.
    // Uniform knots minimize the maximum interpolation span over the flight.
    constexpr unsigned panels = 96;
    Vector times(panels + 1);
    for (unsigned i = 0; i <= panels; ++i) {
        times[i] = remaining.upper * (double(i) / panels);
    }
    const polynomial_exponential::HermitePath path(generator, reference, times);
    polynomial_exponential::HermiteChord chord(times, field.accelerationTangent(reference), count);
    const auto used = second.updates + 1; // unforced predictor of the free path
    if (used >= 20) {
        throw std::runtime_error("No updates left after free predictor");
    }
    const auto trial = path.solveAtNodes([&](std::size_t i, const Vector& x) { return field.valueAndSlope(x, i == 0); },
                                         20 - int(used), polynomial_exponential::FixedPointUpdate::Picard,
                                         [&](const auto& x, const auto& y) { return chord.propose(x, y); });
    if (trial.changes.back() > 1e-12 || trial.fixedPointDefect > 1e-12) {
        throw std::runtime_error("Free trajectory forcing fit did not converge");
    }
    Values endpoint;
    std::optional<Interval> localHit;
    FreeBodyDefect defect{Values(count), {}};
    for (std::size_t i = 0; i + 1 < times.size(); ++i) {
        const auto& polynomial = trial.values.coefficients[i];
        const double width = times[i + 1] - times[i];
        const auto box = freePanelState(state, polynomial, width, {0, 1});
        const auto tilt = box[pivot + 2];
        const auto [sine, cosine] = planarSinCos(tilt);
        const double orientation = *corner.retainedCornerIndex() == 0 ? -1 : 1;
        if ((Interval(orientation) * sine).lower <= 0 || cosine.lower <= 0) {
            throw std::runtime_error("Another box corner can cross the released corner during free flight");
        }
        boundFreePanelDefect(world, field, *corner.retainedCornerIndex(), state, polynomial, width, defect, remaining.upper);
        if (const auto hit = firstFreeRecontact(state, polynomial, width, pivot)) {
            localHit = Interval(times[i]) + hit->fraction * width;
            if (!(localHit->lower > 0 && localHit->upper < remaining.lower && hit->state[count + pivot].upper < 0)) {
                throw std::runtime_error("Unresolved descending corner in free release");
            }
            endpoint = hit->state;
            break;
        }
        if (times[i + 1] >= remaining.lower) {
            const double from = std::max(0., ((Interval(remaining.lower) - times[i]) / width).lower);
            const auto part = freePanelState(state, polynomial, width, {from, 1});
            if (endpoint.empty()) {
                endpoint = part;
            } else {
                for (std::size_t j = 0; j < part.size(); ++j) {
                    endpoint[j] = {std::min(endpoint[j].lower, part[j].lower),
                                   std::max(endpoint[j].upper, part[j].upper)};
                }
            }
        }
        state = freePanelState(state, polynomial, width, 1);
    }
    if (endpoint.empty() || (!localHit && (endpoint[pivot].lower <= 0 || endpoint[count + pivot].lower <= 0))) {
        throw std::runtime_error("Free trajectory endpoint failed separation or velocity gates");
    }
    const double gap = endpoint[pivot].lower;
    const double speed = endpoint[count + pivot].lower;
    // The readback is a deterministic evaluation of the fitted path. Each
    // component must agree with the separately propagated event enclosure.
    const double readTime = localHit ? intervalCenter(*localHit) : dt - intervalCenter(first.seconds) - intervalCenter(event.seconds);
    const auto physical = [&](double time) {
        return releaseCartesianState(world, *corner.retainedCornerIndex(), path.sample(trial.values, time).state);
    };
    if (balance) {
        balance->integrate(times, readTime, [&](double time, double weight) {
            balance->accumulate(world, releaseBodies(world, physical(time)), {0, 0}, weight);
        });
    }
    const auto readback = physical(readTime);
    const auto certified = releaseCartesianState(world, *corner.retainedCornerIndex(), endpoint);
    for (std::size_t i = 0; i < certified.size(); ++i) {
        if (!(readback[i] >= certified[i].lower && readback[i] <= certified[i].upper)) {
            throw std::runtime_error("Free readback lies outside the certified endpoint");
        }
    }
    return {std::move(endpoint), used + trial.changes.size(), gap, speed, std::move(defect),
            releaseBodies(world, readback), localHit ? std::optional(first.seconds + event.seconds + *localHit) : std::nullopt};
}

} // namespace capture_separation
