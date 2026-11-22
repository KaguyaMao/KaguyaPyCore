#pragma once

#include "free_release_trial.h"
#include "retained_return_step.h"

namespace capture_separation {

struct ReleaseEndpointBalance {
    double energy;
    double bodyLinear;
    double bodyAngular;
    double totalLinear;
    double totalAngular;
};

inline ReleaseEndpointBalance releaseEndpointBalance(const implicit_planar::World& world, double dt,
                                                    const std::vector<implicit_planar::Body>& endpoint,
                                                    const ReleaseStepBalance& impulses) {
    auto after = world;
    after.bodies = endpoint;
    const double endpointWork = after.energy() - world.energy();
    double bodyLinear = 0;
    double bodyTorque = 0;
    double totalAngular = -impulses.angular;
    Arm totalLinear{};
    for (std::size_t i = 0; i < world.bodies.size(); ++i) {
        const auto& start = world.bodies[i];
        const auto& end = after.bodies[i];
        const double y = end.mass * (end.v[0] - start.v[0]) - impulses.bodies[i][0];
        const double z = end.mass * (end.v[1] - start.v[1]) - impulses.bodies[i][1];
        bodyLinear = std::max(bodyLinear, std::hypot(y, z));
        bodyTorque = std::max(bodyTorque, std::abs(end.inertia * (end.v[2] - start.v[2]) - impulses.bodies[i][2]));
        totalLinear[0] += end.mass * (end.v[0] - start.v[0] - world.gravity * dt);
        totalLinear[1] += end.mass * (end.v[1] - start.v[1]);
        totalAngular += end.inertia * (end.v[2] - start.v[2]) +
                        end.mass * ((end.q[0] * end.v[1] - end.q[1] * end.v[0]) -
                                    (start.q[0] * start.v[1] - start.q[1] * start.v[0]));
    }
    totalLinear[0] -= impulses.normal;
    const double totalImpulse = std::hypot(totalLinear[0], totalLinear[1]);
    return {endpointWork, bodyLinear, bodyTorque, totalImpulse, totalAngular};
}

inline ReleaseEndpointBalance releaseEndpointBalance(const implicit_planar::World& world, double dt,
                                                    const FreeReleaseTrial& free, const ReleaseStepBalance& impulses) {
    return releaseEndpointBalance(world, dt, free.physicalEndpoint, impulses);
}

struct PlanarReleaseStep {
    FreeReleaseTrial free;
    ReleaseStepBalance impulses;
    ReleaseEndpointBalance balance;
    std::size_t lastCorner;
    std::optional<PlanarFreeReturn> returned;

    const std::vector<implicit_planar::Body>& endpoint() const {
        return returned ? returned->endpoint : free.physicalEndpoint;
    }
};

inline PlanarReleaseStep solvePlanarReleaseStep(const implicit_planar::World& world, double dt) {
    world.validate(dt);
    if (dt != 1. / 60 || !world.support || world.damping != 0) {
        throw std::invalid_argument("Unsupported planar release step");
    }
    const auto& plate = world.bodies.at(world.supportBody);
    if (plate.q[2] != 0 || plate.v[2] != 0 || plate.v[0] != 0 ||
        plate.q[0] != world.floor + world.halfExtent) {
        throw std::invalid_argument("Release step requires an initially held horizontal face");
    }
    const Chart face(world);
    const auto initial = face.coordinates(world.bodies);
    const ExponentialField field(face, world, initial);
    const auto& generator = field.frozenGenerator();
    const auto times = polynomial_exponential::forcingGrid(generator, initial.size(), dt);
    const polynomial_exponential::HermitePath path(generator, initial, times);
    const auto prefix = path.solve(field, 19);
    if (!(prefix.changes.back() <= 1e-12 && prefix.fixedPointDefect <= 1e-12)) {
        throw std::runtime_error("Release prefix failed to converge");
    }
    std::optional<SingleCornerReleaseEvent> event;
    const auto covered = certifyReaction(world, face, generator, initial, times, prefix.values.coefficients, &event);
    if (!event || covered.status != validated_flow::Sign::Tensile || !(covered.otherRowLower > 0)) {
        throw std::runtime_error("Missing certified first single-corner release");
    }
    ReleaseStepBalance impulses(world);
    impulses.supported(world, face, path, prefix.values, times, intervalCenter(event->seconds));
    const auto used = static_cast<int>(prefix.changes.size()) + 1;
    const auto supported = trialFromSingleCornerRelease(world, *event, dt, used, &impulses);
    if (!supported.impulseDefect) {
        throw std::runtime_error("Missing single-corner impulse audit");
    }
    const auto last = 1 - event->releasedCorner;
    const Chart corner(world, last);
    auto free = freeTrialAfterSecondLoss(world, corner, *event, supported, dt, &impulses);
    std::optional<PlanarFreeReturn> returned;
    if (free.hitSeconds) {
        const auto duration = validated_flow::Interval(dt) - *free.hitSeconds;
        if (duration.lower <= 0) {
            throw std::runtime_error("Ambiguous end time for same-step return");
        }
        const auto bounds = releaseCartesianState(world, last, free.endpoint);
        const std::size_t rows = 3 * world.bodies.size();
        returned = PlanarFreeReturn{{}, impulses, {validated_flow::Values(rows), {}}, free.hitSeconds, {},
                                    int(last), int(free.updates)};
        finishInelasticReturn(world, free.physicalEndpoint, bounds, dt - intervalCenter(*free.hitSeconds), duration, *returned);
        impulses = returned->impulses;
    }
    const auto& endpoint = returned ? returned->endpoint : free.physicalEndpoint;
    const auto balance = releaseEndpointBalance(world, dt, endpoint, impulses);
    const auto impactWork = returned ? returned->impact.work : 0.;
    const auto supportedWork = returned ? returned->defect.work : validated_flow::Interval{};
    const auto& held = *supported.impulseDefect;
    for (std::size_t i = 0; i < world.bodies.size(); ++i) {
        const auto defect = [&](std::size_t axis) {
            const auto row = 3 * i + axis;
            return held.bodyImpulses[row] + free.defect.impulses[row] +
                   (returned ? returned->defect.impulses[row] : validated_flow::Interval{});
        };
        const auto squared = square(defect(0)) + square(defect(1));
        if (!(squared.upper <= 1e-16 && defect(2).upper <= 1e-8)) {
            throw std::runtime_error("Release body impulse bound exceeded");
        }
    }
    if (!((held.work + free.defect.work + supportedWork).upper <= 1e-6 && std::abs(balance.energy - impactWork) <= 1e-6 &&
          balance.bodyLinear <= 1e-8 && balance.bodyAngular <= 1e-8 && balance.totalLinear <= 1e-8 &&
          std::abs(balance.totalAngular) <= 1e-8 && impulses.normal > 0 && (returned ? returned->updates <= 20 : free.updates <= 20))) {
        throw std::runtime_error("Release step physical balance rejected");
    }
    return {std::move(free), std::move(impulses), balance, last, std::move(returned)};
}

} // namespace capture_separation
