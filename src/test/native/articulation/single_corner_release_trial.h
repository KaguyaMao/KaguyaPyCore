#pragma once

#include "capture_exponential_field.h"
#include "exponential_forcing_grid.h"
#include "single_corner_certificate.h"
#include "stored_corner_balance.h"
#include "release_step_balance.h"

namespace capture_separation {

struct SingleCornerReleaseTrial {
    SingleCornerCertificate certificate;
    std::size_t updates;
    Vector generator;
    Vector firstPolynomial;
    std::optional<CornerImpulseDefect> impulseDefect;
};

// Fit a detached, fixed forcing to a representative trajectory. The proof
// applies that forcing to the correlated event state from the incoming face.
// A fixed-point bound for that constrained trajectory is a separate gate.
inline SingleCornerReleaseTrial trialFromSingleCornerRelease(const implicit_planar::World& world,
                                                            const SingleCornerReleaseEvent& event,
                                                            double dt, int used, ReleaseStepBalance* balance = nullptr) {
    if (used < 1 || used >= 20) {
        throw std::invalid_argument("Invalid incoming update count");
    }
    const Chart corner(world, 1 - event.releasedCorner);
    // Use the midpoint only to fit nonlinear forcing coefficients. The
    // trajectory being certified starts at the constrained incoming event.
    Vector reference;
    for (const auto& component : event.cornerState) {
        reference.push_back(component.lower + .5 * (component.upper - component.lower));
    }
    reference.push_back(1);
    const ExponentialField outgoing(corner, world, reference);
    const auto& outgoingGenerator = outgoing.frozenGenerator();
    const auto remaining = (validated_flow::Interval(dt) - event.seconds.lower).upper;
    const auto outgoingTimes = polynomial_exponential::forcingGrid(outgoingGenerator, reference.size(), remaining);
    const polynomial_exponential::HermitePath outgoingPath(outgoingGenerator, reference, outgoingTimes);
    // The unforced predictor is one trajectory update in this phase.
    ++used;
    if (used >= 20) {
        throw std::runtime_error("No updates left after corner predictor");
    }
    const auto fitted = outgoingPath.solve(outgoing, 20 - used);
    if (!(fitted.changes.back() <= 1e-12 && fitted.fixedPointDefect <= 1e-12)) {
        throw std::runtime_error("Outgoing reference forcing failed to converge");
    }
    const auto& polynomials = fitted.values.coefficients;
    if (!zeroAngularAccelerationAtRelease(world, corner, event, outgoingGenerator, polynomials.front())) {
        throw std::runtime_error("Outgoing acceleration is incompatible with the incoming zero load");
    }
    auto certificate = certifySingleCorner(world, corner, outgoingGenerator, reference, outgoingTimes,
                                           polynomials, 20, &event);
    std::optional<CornerImpulseDefect> impulseDefect;
    if (certificate.reactionCrossing && certificate.reactionCrossing->reactionRate.upper < 0) {
        impulseDefect = boundCornerImpulseDefect(world, corner, outgoingGenerator, event.cornerState,
                                                outgoingTimes, polynomials, certificate.reactionCrossing->seconds.upper);
    }
    if (balance && impulseDefect) {
        balance->supported(world, corner, outgoingPath, fitted.values, outgoingTimes,
                           intervalCenter(certificate.reactionCrossing->seconds));
    }
    return {std::move(certificate), used + fitted.changes.size(), outgoingGenerator, polynomials.front(),
            std::move(impulseDefect)};
}

} // namespace capture_separation
