#include "support_release_fixture.h"
#include "fixed_face_release_response.h"
#include "capture_exponential_field.h"
#include "capture_reaction_certificate.h"
#include "planar_release_step.h"
#include "validated_planar_geometry.h"

#include <cstdio>
#include <stdexcept>

namespace {

constexpr double step = 1. / 60;

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void checkReleaseOracle() {
    auto world = support_release_fixture::definition();
    const double initialEnergy = world.energy();
    // Both unit masses translate only along the normal. A centred capture
    // applies no moment, so both corners of the horizontal plate unload together.
    const double k = world.stiffness;
    const double gravity = world.gravity;
    const double release = support_release_fixture::analyticReleaseTime();
    const double supportedFrequency = std::sqrt(k);
    const double initialSpeed = world.bodies[1].v[0];
    const double supportedPhase = supportedFrequency * release;
    const double separation = (gravity / k) * (1 - std::cos(supportedPhase)) +
                              initialSpeed * std::sin(supportedPhase) / supportedFrequency;
    const double relativeSpeed = gravity / supportedFrequency * std::sin(supportedPhase) +
                                 initialSpeed * std::cos(supportedPhase);
    require(std::abs(k * separation + gravity) <= 1e-12 && relativeSpeed > 0,
            "Analytic event must unload both corners while their reaction is falling");
    const double loadRate = -.5 * k * relativeSpeed;
    const auto local = capture_separation::releaseRateResponse(world, {loadRate, loadRate}, std::nullopt);
    const double exactJerk = k * relativeSpeed;
    require(local.reactionRate == capture_separation::Arm{} &&
                std::abs(local.cornerGapJerk[0] - exactJerk) <= 1e-12 &&
                std::abs(local.cornerGapJerk[1] - exactJerk) <= 1e-12,
            "Simultaneous release did not preserve the analytic outward jerk");

    // With the plate released, the two masses move under equal gravity and
    // opposite spring forces. Match physical position and velocity exactly at
    // the interface: this transition has no impulse and adds no work.
    const double flight = step - release;
    const double omega = std::sqrt(2 * k);
    const double phase = omega * flight;
    const auto freeState = [&](double time) {
        const double angle = omega * time;
        const double distance = separation * std::cos(angle) + relativeSpeed * std::sin(angle) / omega;
        const double speed = relativeSpeed * std::cos(angle) - omega * separation * std::sin(angle);
        const double center = .5 * (separation + relativeSpeed * time + gravity * time * time);
        const double centerSpeed = .5 * relativeSpeed + gravity * time;
        return std::array<double, 4>{center - .5 * distance, center + .5 * distance,
                                     centerSpeed - .5 * speed, centerSpeed + .5 * speed};
    };
    const auto handoff = freeState(0);
    require(handoff == std::array<double, 4>{0, separation, 0, relativeSpeed},
            "Analytic free path changed the release state");

    // On the entire flight, cos(a) >= 1-a^2/2 and sin(a) <= a for
    // 0 <= a <= phase < 1. Thus s' > 0, and plate acceleration
    // g+K*s rises from zero. Starting at rest on the face, the plate
    // has positive gap and speed for every positive time, not just at samples.
    const double minimumSpeed = relativeSpeed * (1 - phase * phase / 2) - omega * separation * phase;
    require(flight > 0 && phase < 1 && minimumSpeed > 0,
            "Analytic control did not establish separation throughout the free path");

    const auto endpoint = freeState(flight);
    for (std::size_t body = 0; body < world.bodies.size(); ++body) {
        world.bodies[body].q[0] = endpoint[body];
        world.bodies[body].v[0] = endpoint[body + 2];
    }
    const double expectedImpulse = relativeSpeed - initialSpeed - 2 * gravity * release;
    const double momentumError = endpoint[2] + endpoint[3] - initialSpeed - 2 * gravity * step - expectedImpulse;
    const double workError = world.energy() - initialEnergy;
    require(expectedImpulse > 0 && endpoint[0] > 0 && endpoint[2] > 0 &&
                std::abs(momentumError) <= 1e-8 && std::abs(workError) <= 1e-6,
            "Analytic release control failed the continuous-path, work, or impulse check");
    std::printf("analytic_support_release timeSeconds=%.17g flightSeconds=%.17g minimumRelativeSpeedMps=%.17g "
                "plateGapM=%.17g plateSpeedMps=%.17g otherHeightM=%.17g otherSpeedMps=%.17g "
                "supportImpulseNs=%.17g workErrorJ=%.17g momentumErrorNs=%.17g\n",
                release, flight, minimumSpeed, endpoint[0], endpoint[2], endpoint[1], endpoint[3],
                expectedImpulse, workError, momentumError);
}

void checkStaggeredRelease() {
    const auto world = support_release_fixture::definition();
    const auto& body = world.bodies[world.supportBody];
    const double h = world.halfExtent;
    const double inertiaAboutCorner = body.inertia + body.mass * h * h;
    // The spring acts half a half-width from the centre, on the departing
    // corner's side. At takeoff the force is 16/3 N and the held load is 8/3 N.
    // Use energy in the original supported oscillator to get the spring rate.
    const double separation = 1. / 192;
    const double speed = std::sqrt(1 + 2 * world.gravity * separation - world.stiffness * separation * separation);
    const double forceRate = world.stiffness * speed;
    // Independent moment balance about the remaining corner: the differentiated
    // torque magnitude is (h+h/2)*forceRate and the departing corner sits 2*h away. Vertical
    // balance then gives the rate of the sole remaining reaction.
    const double angularJerk = (h + h / 2) * forceRate / inertiaAboutCorner;
    const double exactJerk = 2 * h * angularJerk;
    const double exactHeldRate = body.mass * h * angularJerk - forceRate;
    for (std::size_t held = 0; held < 2; ++held) {
        const auto released = 1 - held;
        capture_separation::Arm fixedRate;
        fixedRate[held] = -.25 * forceRate;
        fixedRate[released] = -.75 * forceRate;
        const auto local = capture_separation::releaseRateResponse(world, fixedRate, held);
        require(local.cornerGapJerk[held] == 0 && local.reactionRate[released] == 0 &&
                    local.cornerGapJerk[released] > 0 &&
                    std::abs(local.cornerGapJerk[released] - exactJerk) <= 1e-12 &&
                    std::abs(local.reactionRate[held] - exactHeldRate) <= 1e-12,
                "One-corner release response disagrees with independent moment balance");
        std::printf("analytic_staggered_release held=%zu releasedJerkMps3=%.17g heldRateNps=%.17g\n",
                    held, local.cornerGapJerk[released], local.reactionRate[held]);
    }

    auto coupled = world;
    coupled.bodies[coupled.supportBody].inertia = h * h / 4;
    const auto both = capture_separation::releaseRateResponse(coupled, {-1, -3}, std::nullopt);
    require(both.cornerGapJerk == capture_separation::Arm{-4, 12},
            "Descending loads alone must not certify simultaneous takeoff with an inward corner");
}

// Cartesian coordinates for the undamped offset oracle. Reflection across
// the plate centre gives the other retained corner with the same normal gap.
struct OffsetState {
    validated_flow::Interval tilt;
    validated_flow::Interval relativeZ;
    validated_flow::Interval childY;
    validated_flow::Interval tiltSpeed;
    validated_flow::Interval relativeZSpeed;
    validated_flow::Interval childYSpeed;
};

struct OffsetField {
    OffsetState rate;
    OffsetState rateDerivative;
    validated_flow::Interval retainedLoad;
    validated_flow::Interval retainedLoadRate;
    validated_flow::Interval departingGapJerk;
};

OffsetField offsetField(const implicit_planar::World& world, const OffsetState& x) {
    using namespace validated_flow;
    const double h = world.halfExtent;
    const auto [sine, cosine] = planarSinCos(x.tilt);
    const auto ry = -Interval(h) * (cosine - sine);
    const auto rz = -Interval(h) * (sine + cosine);
    const auto ay = -Interval(h / 2) * sine;
    const auto az = Interval(h / 2) * cosine;
    const auto& plate = world.bodies[0];
    const auto& child = world.bodies[1];
    const auto fy = Interval(world.stiffness) * (x.childY - world.floor + ry - ay);
    const auto fz = Interval(world.stiffness) * (x.relativeZ - az);
    const auto torque = ay * fz - az * fy;
    const auto omega = x.tiltSpeed;
    const auto omegaSquared = square(omega);
    const auto weightAndSpring = Interval(plate.mass) * world.gravity + fy;
    // Solve vertical force and moment balance with y_plate = floor - r_y.
    const auto inertia = Interval(plate.inertia) + Interval(plate.mass) * square(rz);
    const auto vertical = weightAndSpring - Interval(plate.mass) * ry * omegaSquared;
    const auto alpha = (torque + rz * vertical) / inertia;
    const auto normal = Interval(plate.mass) * (rz * alpha + ry * omegaSquared) - weightAndSpring;

    // Differentiate the same balances along the physical one-corner field.
    const auto fyRate = Interval(world.stiffness) * (x.childYSpeed - (rz - az) * omega);
    const auto fzRate = Interval(world.stiffness) * (x.relativeZSpeed - ay * omega);
    const auto torqueRate = ay * fzRate - az * fyRate - omega * (az * fz + ay * fy);
    const auto ryRate = -rz * omega;
    const auto rzRate = ry * omega;
    const auto verticalRate = fyRate - Interval(plate.mass) * (ryRate * omegaSquared + 2 * ry * omega * alpha);
    const auto inertiaRate = 2 * Interval(plate.mass) * rz * rzRate;
    const auto tiltJerk = (torqueRate + rzRate * vertical + rz * verticalRate - inertiaRate * alpha) / inertia;
    const auto normalRate = Interval(plate.mass) * (rzRate * alpha + rz * tiltJerk + ryRate * omegaSquared +
                                                   2 * ry * omega * alpha) - fyRate;
    // The inactive lower corner has gap -2*h*sin(tilt).
    const auto gapJerk = -2 * Interval(h) * (cosine * tiltJerk - 3 * sine * omega * alpha - cosine * omega * omegaSquared);
    const auto lateralResponse = Interval(1) / child.mass + Interval(1) / plate.mass;
    const auto relativeZAcceleration = -lateralResponse * fz;
    const auto childYAcceleration = Interval(world.gravity) - fy / child.mass;
    return {{omega, x.relativeZSpeed, x.childYSpeed, alpha, relativeZAcceleration, childYAcceleration},
            {alpha, relativeZAcceleration, childYAcceleration, tiltJerk, -lateralResponse * fzRate,
             -fyRate / child.mass}, normal, normalRate, gapJerk};
}

constexpr double rootNeighborhoodSeconds = .001;

OffsetState exactOffsetRoot(const implicit_planar::World& world) {
    using namespace validated_flow;
    // At the exact root the removed load is 4 - 768*q = 0. Keep q=1/192
    // enclosed as a rational value. The released gap and its first two
    // time derivatives vanish at that root by the two Cartesian balances.
    const auto separation = Interval(1) / 192;
    const auto speedSquared = Interval(8) / 9;
    const Interval releaseSpeed(.942809041582062, .942809041582065);
    require(square(Interval(releaseSpeed.lower)).upper < speedSquared.lower &&
                square(Interval(releaseSpeed.upper)).lower > speedSquared.upper,
            "The offset release speed enclosure missed the energy root");
    return {0, world.halfExtent / 2, separation, 0, 0, releaseSpeed};
}

void checkExactRootNeighborhood(const implicit_planar::World& world, OffsetState root) {
    using namespace validated_flow;
    // Preserve the originally tested, looser speed interval and state box.
    require(.9428 < root.childYSpeed.lower && root.childYSpeed.upper < .9429,
            "Exact speed enclosure must refine the original enclosure");
    root.childYSpeed = {.9428, .9429};
    const OffsetState box{{-1e-6, 1e-6}, {.062499, .062501}, {.005, .0063},
                          {-.0001, .0001}, {-.0001, .0001}, {.92, .96}};
    constexpr double duration = rootNeighborhoodSeconds;
    const Interval time(0, duration);
    const auto field = offsetField(world, box);
    const auto contains = [](Interval image, Interval bound) {
        return bound.lower < image.lower && image.upper < bound.upper;
    };
    const auto containsImage = [&](Interval x0, Interval rate, Interval bound) {
        return contains(x0 + time * rate, bound);
    };
    require(!containsImage(root.tiltSpeed, field.rate.tiltSpeed, box.tiltSpeed),
            "Original first-order enclosure no longer reproduces the angular-speed overestimate");
    // Tilt, angular speed and angular acceleration vanish at the exact root.
    // Integrating the jerk along the solution gives omega in [0,T^2/2]*jerk
    // and tilt in [0,T^3/6]*jerk as long as the solution is in the box.
    const auto timeSquared = square(time);
    const auto angularSpeedImage = (timeSquared / 2) * field.rateDerivative.tiltSpeed;
    const auto tiltImage = (timeSquared * time / 6) * field.rateDerivative.tiltSpeed;
    // Strict containment of all these images excludes a first exit by T.
    require(contains(tiltImage, box.tilt) &&
                contains(angularSpeedImage, box.tiltSpeed) &&
                containsImage(root.relativeZ, field.rate.relativeZ, box.relativeZ) &&
                containsImage(root.childY, field.rate.childY, box.childY) &&
                containsImage(root.relativeZSpeed, field.rate.relativeZSpeed, box.relativeZSpeed) &&
                containsImage(root.childYSpeed, field.rate.childYSpeed, box.childYSpeed),
            "The exact-root ODE state enclosure could not cover the proof interval");
    require(field.retainedLoad.lower > 0 && field.departingGapJerk.lower > 0,
            "The exact-root ODE tube could not establish retained load and continuous separation");
    const double gapLower = (Interval(field.departingGapJerk.lower) * duration * duration * duration / 6).lower;
    std::printf("analytic_offset_root_neighborhood durationSeconds=%.17g jerkLowerMps3=%.17g "
                "retainedLoadLowerN=%.17g endpointGapLowerM=%.17g tiltSpeedLowerRadps=%.17g\n",
                duration, field.departingGapJerk.lower, field.retainedLoad.lower, gapLower, angularSpeedImage.lower);
}

template<class State, class Field>
struct ProofCell {
    State endpoint;
    State enclosure;
    Field field;
};

template<class State, std::size_t Count, class Evaluate>
auto encloseCell(const State& start, double duration,
                 const std::array<validated_flow::Interval State::*, Count>& coordinates, Evaluate evaluate) {
    using namespace validated_flow;
    const Interval elapsed(0, duration);
    const auto startRate = evaluate(start).rate;
    auto box = start;
    // First-exit proof. Enlarge only the enclosure and discard it if the
    // first-order integral image never fits. The endpoint is never changed.
    auto updateBox = [&](const State& rate) {
        bool contained = true;
        for (auto member : coordinates) {
            const auto image = start.*member + elapsed * (rate.*member);
            auto& bound = box.*member;
            if (bound.lower < image.lower && image.upper < bound.upper) {
                continue;
            }
            contained = false;
            const double radius = std::max(1e-15, (elapsed * (rate.*member)).magnitude());
            bound = {std::min(bound.lower, image.lower), std::max(bound.upper, image.upper)};
            bound = bound + Interval(-radius, radius);
        }
        return contained;
    };
    updateBox(startRate);
    for (int attempt = 0; attempt < 6; ++attempt) {
        auto field = evaluate(box);
        if (!updateBox(field.rate)) {
            continue;
        }
        const auto taylorWeight = square(Interval(duration)) / 2;
        State endpoint;
        for (auto member : coordinates) {
            endpoint.*member = start.*member + Interval(duration) * (startRate.*member) +
                               taylorWeight * (field.rateDerivative.*member);
        }
        return ProofCell<State, decltype(field)>{endpoint, box, field};
    }
    throw std::runtime_error("Offset oracle could not enclose the physical flow");
}

constexpr std::array offsetCoordinates{&OffsetState::tilt, &OffsetState::relativeZ, &OffsetState::childY,
                                       &OffsetState::tiltSpeed, &OffsetState::relativeZSpeed, &OffsetState::childYSpeed};

struct SecondLoss {
    validated_flow::Interval time;
    OffsetState enclosure;
};

SecondLoss checkExactRootToSecondLoss(const implicit_planar::World& world, OffsetState state) {
    using namespace validated_flow;
    // The enclosure mesh subdivides only the independent oracle's time
    // bounds. It neither advances Bullet nor enters the solver update budget.
    constexpr int cellsInNeighborhood = 2048;
    constexpr double duration = rootNeighborhoodSeconds / cellsInNeighborhood;
    double lastPositiveTime = 0;
    double largestLoadRate = -Interval::infinity;
    OffsetState crossingStates;
    bool haveCrossingStates = false;
    const auto evaluate = [&](const OffsetState& x) { return offsetField(world, x); };
    constexpr int cellLimit = 4 * cellsInNeighborhood;
    for (int index = 0; index < cellLimit; ++index) {
        const auto cell = encloseCell(state, duration, offsetCoordinates, evaluate);
        largestLoadRate = std::max(largestLoadRate, cell.field.retainedLoadRate.upper);
        require(largestLoadRate < 0, "Physical retained reaction did not decrease throughout the oracle");
        if (index >= cellsInNeighborhood) {
            require(cell.enclosure.tilt.upper < 0, "Physical departing gap lost its positive bound after 1 ms");
        }
        state = cell.endpoint;
        const auto endTime = Interval(index + 1) * duration;
        const auto load = offsetField(world, state).retainedLoad;
        if (load.lower > 0) {
            lastPositiveTime = endTime.lower;
            haveCrossingStates = false;
            continue;
        }
        if (!haveCrossingStates) {
            crossingStates = cell.enclosure;
            haveCrossingStates = true;
        } else {
            for (auto member : offsetCoordinates) {
                auto& accumulated = crossingStates.*member;
                const auto current = cell.enclosure.*member;
                accumulated = {std::min(accumulated.lower, current.lower), std::max(accumulated.upper, current.upper)};
            }
        }
        if (load.upper < 0) {
            require(lastPositiveTime > rootNeighborhoodSeconds && endTime.upper - lastPositiveTime <= 2 * duration,
                    "Physical second loss of support was not isolated by the interval oracle");
            std::printf("analytic_offset_second_loss rootLocalSeconds=%.17g,%.17g loadRateUpperNps=%.17g cells=%d\n",
                        lastPositiveTime, endTime.upper, largestLoadRate, index + 1);
            return {{lastPositiveTime, endTime.upper}, crossingStates};
        }
    }
    throw std::runtime_error("Physical second loss of support fell outside the oracle time window");
}

struct FreeOffsetState {
    validated_flow::Interval tilt;
    validated_flow::Interval relativeZ;
    validated_flow::Interval relativeY;
    validated_flow::Interval tiltSpeed;
    validated_flow::Interval relativeZSpeed;
    validated_flow::Interval relativeYSpeed;
    validated_flow::Interval plateY;
    validated_flow::Interval plateYSpeed;
};

struct FreeOffsetField {
    FreeOffsetState rate;
    FreeOffsetState rateDerivative;
    validated_flow::Interval releasedGapJerk;
};

FreeOffsetField freeOffsetField(const implicit_planar::World& world, const FreeOffsetState& x) {
    using namespace validated_flow;
    const double h = world.halfExtent;
    const auto [sine, cosine] = planarSinCos(x.tilt);
    const auto ry = -Interval(h) * (cosine - sine);
    const auto rz = -Interval(h) * (sine + cosine);
    const auto ay = -Interval(h / 2) * sine;
    const auto az = Interval(h / 2) * cosine;
    const auto fy = Interval(world.stiffness) * (x.relativeY - ay);
    const auto fz = Interval(world.stiffness) * (x.relativeZ - az);
    const auto omega = x.tiltSpeed;
    const auto fyRate = Interval(world.stiffness) * (x.relativeYSpeed + az * omega);
    const auto fzRate = Interval(world.stiffness) * (x.relativeZSpeed - ay * omega);
    const auto& plate = world.bodies[0];
    const auto& child = world.bodies[1];
    const auto relativeResponse = Interval(1) / plate.mass + Interval(1) / child.mass;
    const auto alpha = (ay * fz - az * fy) / plate.inertia;
    const auto angularJerk = (ay * fzRate - az * fyRate - omega * (az * fz + ay * fy)) / plate.inertia;
    const auto plateYAcceleration = Interval(world.gravity) + fy / plate.mass;
    const auto plateYJerk = fyRate / plate.mass;
    const auto relativeZAcceleration = -relativeResponse * fz;
    const auto relativeYAcceleration = -relativeResponse * fy;
    const auto releasedGapJerk = plateYJerk - rz * angularJerk - 3 * ry * omega * alpha + rz * omega * square(omega);
    return {{omega, x.relativeZSpeed, x.relativeYSpeed, alpha, relativeZAcceleration,
             relativeYAcceleration, x.plateYSpeed, plateYAcceleration},
            {alpha, relativeZAcceleration, relativeYAcceleration, angularJerk, -relativeResponse * fzRate,
             -relativeResponse * fyRate, plateYAcceleration, plateYJerk}, releasedGapJerk};
}

validated_flow::Interval firstOffsetReleaseTime() {
    using namespace validated_flow;
    const Interval time(.00534855, .00534857);
    const auto phase = Interval(32) * Interval(0, time.upper);
    const auto [sine, cosine] = planarSinCos(phase);
    require((4 * cosine - sine).lower > 0, "First offset release must be the rising oscillator crossing");
    const auto residual = [](double t) {
        const auto [s, c] = planarSinCos(Interval(32) * t);
        return 4 * s + c - Interval(5) / 3;
    };
    require(residual(time.lower).upper < 0 && residual(time.upper).lower > 0,
            "First offset release time was not enclosed by the oscillator");
    return time;
}

void checkFreeOffsetContinuation(const implicit_planar::World& world, const SecondLoss& loss,
                                 validated_flow::Interval firstLossTime) {
    using namespace validated_flow;
    const auto& x = loss.enclosure;
    const auto [sine, cosine] = planarSinCos(x.tilt);
    const auto plateY = Interval(world.floor) + Interval(world.halfExtent) * (cosine - sine);
    const auto plateYSpeed = -Interval(world.halfExtent) * (sine + cosine) * x.tiltSpeed;
    FreeOffsetState state{x.tilt, x.relativeZ, x.childY - plateY, x.tiltSpeed,
                          x.relativeZSpeed, x.childYSpeed - plateYSpeed, plateY, plateYSpeed};
    // At the exact second loss, the retained reaction is zero. Position and
    // velocity come from the same constrained state and the free acceleration
    // agrees there. The old contact's gap, speed and acceleration start at zero.
    const auto timeRemaining = (Interval(1) / 60) - firstLossTime - loss.time;
    require(timeRemaining.lower > 0, "Second loss did not leave time for a free continuation");
    constexpr std::array coordinates{&FreeOffsetState::tilt, &FreeOffsetState::relativeZ, &FreeOffsetState::relativeY,
                                     &FreeOffsetState::tiltSpeed, &FreeOffsetState::relativeZSpeed,
                                     &FreeOffsetState::relativeYSpeed, &FreeOffsetState::plateY,
                                     &FreeOffsetState::plateYSpeed};
    const auto evaluate = [&](const FreeOffsetState& value) { return freeOffsetField(world, value); };
    constexpr double duration = 0x1p-21;
    const auto cellCount = static_cast<int>(std::ceil((Interval(timeRemaining.upper) / duration).upper));
    double jerkLower = Interval::infinity;
    for (int index = 0; index < cellCount; ++index) {
        const auto cell = encloseCell(state, duration, coordinates, evaluate);
        jerkLower = std::min(jerkLower, cell.field.releasedGapJerk.lower);
        // The other lower corner is above the released contact when tilt < 0.
        // The upper pair is above its lower counterparts while cos(tilt) > 0.
        require(jerkLower > 0 && cell.enclosure.tilt.upper < 0,
                "Free offset oracle did not establish separation throughout the continuation");
        state = cell.endpoint;
    }
    const auto endpointGap = Interval(jerkLower) * square(Interval(timeRemaining.lower)) * timeRemaining.lower / 6;
    const auto endpointGapSpeed = Interval(jerkLower) * square(Interval(timeRemaining.lower)) / 2;
    std::printf("analytic_offset_free_to_step_end durationSeconds=%.17g,%.17g jerkLowerMps3=%.17g "
                "endpointGapLowerM=%.17g endpointGapSpeedLowerMps=%.17g cells=%d\n",
                timeRemaining.lower, timeRemaining.upper, jerkLower, endpointGap.lower, endpointGapSpeed.lower, cellCount);
}

// Continue the original installed mirror, in Cartesian relative coordinates,
// to its first return. This independent flow includes spring load and rotation.
void checkFirstReturnAfterRelease(const implicit_planar::World& world,
                                  const std::vector<implicit_planar::Body>& bodies, int direction) {
    using namespace validated_flow;
    const auto& plate = bodies[0];
    const auto& child = bodies[1];
    const Interval mirror(direction);
    FreeOffsetState state{mirror * plate.q[2], mirror * (Interval(child.q[1]) - plate.q[1]),
                          Interval(child.q[0]) - plate.q[0], mirror * plate.v[2],
                          mirror * (Interval(child.v[1]) - plate.v[1]), Interval(child.v[0]) - plate.v[0],
                          plate.q[0], plate.v[0]};
    constexpr std::array coordinates{&FreeOffsetState::tilt, &FreeOffsetState::relativeZ, &FreeOffsetState::relativeY,
                                     &FreeOffsetState::tiltSpeed, &FreeOffsetState::relativeZSpeed,
                                     &FreeOffsetState::relativeYSpeed, &FreeOffsetState::plateY,
                                     &FreeOffsetState::plateYSpeed};
    const auto field = [&](const FreeOffsetState& value) { return freeOffsetField(world, value); };
    const Interval h(world.halfExtent);
    // Oracle cells enclose continuous time. Seconds are relative to the end of the first Bullet step.
    constexpr double width = 0x1p-15;
    double positiveThrough = 0;
    double incomingUpper = -Interval::infinity;
    for (int cellIndex = 0; cellIndex * width < .5; ++cellIndex) {
        const auto cell = encloseCell(state, width, coordinates, field);
        const auto& box = cell.enclosure;
        const auto [s, c] = planarSinCos(box.tilt);
        const Interval height = box.plateY - world.floor;
        const auto plus = height - h * (c + s);
        const auto minus = height - h * (c - s);
        require(c.lower > 0, "Offset return lost ordering of upper corners");
        if (plus.lower > 0 && minus.lower > 0) {
            positiveThrough = (cellIndex + 1) * width;
            incomingUpper = -Interval::infinity;
        } else {
            require(plus.lower > 0 || minus.lower > 0, "Offset return corner unresolved");
            const int side = plus.lower > 0 ? -1 : 1;
            const auto gap = side == 1 ? plus : minus;
            const auto normalSpeed = box.plateYSpeed + h * (s - Interval(side) * c) * box.tiltSpeed;
            incomingUpper = std::max(incomingUpper, normalSpeed.upper);
            require(incomingUpper < 0, "Offset return has no strictly approaching corner");
            if (gap.upper < 0) {
                const Interval time(positiveThrough, (cellIndex + 1) * width);
                require(int(time.lower / step) == int(time.upper / step), "Offset return not isolated to one step");
                std::printf("offset_first_return mirror=%d corner=%d afterReleaseStepSeconds=%.17g,%.17g "
                            "physicalStep=%d incomingUpperMps=%.17g\n", direction, side * direction,
                            time.lower, time.upper, 2 + int(time.lower / step), incomingUpper);
                return;
            }
        }
        state = cell.endpoint;
    }
    throw std::runtime_error("Offset return missing from physical oracle horizon");
}

// Exercise an incoming numerical trajectory and its outgoing Cartesian
// continuation in one call. The physical interval oracle checks the state
// transition independently of the outgoing Hermite solver.
void checkNumericalRootContinuation(int direction) {
    using namespace capture_separation;
    using validated_flow::Interval;
    auto world = support_release_fixture::definition();
    const double offset = direction * world.halfExtent / 2;
    world.captures.front().pa[1] = offset;
    world.bodies[1].q[1] = offset;
    const Chart face(world);
    const auto initial = face.coordinates(world.bodies);
    const ExponentialField field(face, world, initial);
    const auto& generator = field.frozenGenerator();
    const auto times = polynomial_exponential::forcingGrid(generator, initial.size(), step);
    const polynomial_exponential::HermitePath path(generator, initial, times);
    const auto trial = path.solve(field, 19);
    require(trial.changes.back() <= 1e-12 && trial.fixedPointDefect <= 1e-12,
            "Incoming prefix did not converge before release");
    std::optional<SingleCornerReleaseEvent> event;
    const auto audit = certifyReaction(world, face, generator, initial, times, trial.values.coefficients, &event);
    require(event && event->releasedCorner == std::size_t(direction > 0) && audit.otherRowLower > 0,
            "Missing unique offset release on the incoming path");
    // At zero tilt the supported centre height and speed are fixed.
    // The Cartesian oracle uses relative lateral centre displacement and
    // absolute child height. Reflect the lateral coordinate for the mirror.
    const Interval mirror(direction);
    const OffsetState root{0, mirror * (Interval(offset) + event->separations.at(1)),
                           Interval(world.floor) + Interval(world.halfExtent) + event->separations.at(0),
                           0, mirror * event->separationRates.at(1), event->separationRates.at(0)};
    // The released reaction vanishes at the root of this very trajectory.
    // Horizontal face kinematics give zero gap and normal velocity. Removing
    // a zero force preserves acceleration there (no change in q or v).
    // Certify both intervals adjacent to the next loss and free flight using
    // the incoming time window, without substituting analytic root values.
    checkExactRootNeighborhood(world, root);
    const auto second = checkExactRootToSecondLoss(world, root);
    checkFreeOffsetContinuation(world, second, event->seconds);
    const auto prefixUpdates = static_cast<int>(trial.changes.size()) + 1;
    ReleaseStepBalance impulses(world);
    impulses.supported(world, face, path, trial.values, times, intervalCenter(event->seconds));
    const auto stored = trialFromSingleCornerRelease(world, *event, step, prefixUpdates, &impulses);
    const auto& crossing = stored.certificate.reactionCrossing;
    require(stored.certificate.departingGap.status == validated_flow::Sign::Nonnegative && crossing &&
                crossing->departingGap.lower > 0 && crossing->reactionRate.upper < 0 &&
                stored.certificate.departingGap.certifiedThroughSeconds >= crossing->seconds.upper &&
                crossing->seconds.lower >= second.time.lower && crossing->seconds.upper <= second.time.upper,
            "Stored single-corner event is inconsistent with the independent second loss");
    const Chart corner(world, 1 - event->releasedCorner);
    const auto angle = *corner.supportTiltIndex();
    const auto count = corner.dimension();
    const auto y = corner.separationIndices().at(0);
    const auto z = corner.separationIndices().at(1);
    const auto& x = crossing->state;
    // Reflect into the independent Cartesian oracle's frame. The child
    // capture is at its centre, the supported eye at lateral offset h/2.
    const auto tilt = mirror * x.at(angle);
    const auto omega = mirror * x.at(count + angle);
    const auto [sine, cosine] = validated_flow::planarSinCos(tilt);
    const Interval h(world.halfExtent);
    const auto plateY = Interval(world.floor) + h * (cosine - sine);
    const auto plateSpeed = -h * (sine + cosine) * omega;
    OffsetState released{tilt, mirror * x.at(z) + h * cosine / 2, plateY - h * sine / 2 + x.at(y),
                         omega, mirror * x.at(count + z) - h * sine * omega / 2,
                         plateSpeed - h * cosine * omega / 2 + x.at(count + y)};
    // Compare Cartesian accelerations reconstructed from the stored path
    // with the independent mass and moment balances at the second root.
    const auto& rates = crossing->rates;
    const auto alpha = mirror * rates.at(count + angle);
    const auto plateAcceleration = -h * (sine + cosine) * alpha -
                                   h * (cosine - sine) * validated_flow::square(omega);
    const auto childAcceleration = plateAcceleration - h * cosine * alpha / 2 +
                                   h * sine * validated_flow::square(omega) / 2 + rates.at(count + y);
    const auto lateralAcceleration = mirror * rates.at(count + z) -
                                     h * (cosine * validated_flow::square(omega) + sine * alpha) / 2;
    const auto physical = offsetField(world, released);
    const auto angularDefect = alpha - physical.rate.tiltSpeed;
    const auto verticalDefect = childAcceleration - physical.rate.childYSpeed;
    const auto lateralDefect = lateralAcceleration - physical.rate.relativeZSpeed;
    const double localDuration = crossing->seconds.upper;
    std::printf("stored_second_acceleration direction=%d angularRadps2=%.17g,%.17g "
                "childVerticalMps2=%.17g,%.17g relativeLateralMps2=%.17g,%.17g\n", direction,
                angularDefect.lower, angularDefect.upper, verticalDefect.lower, verticalDefect.upper,
                lateralDefect.lower, lateralDefect.upper);
    // Diagnostic in velocity units, using the duration of this phase.
    // This checks the crossing window only; integration over the complete
    // trajectory has its own impulse and work gates.
    require((Interval(localDuration) * angularDefect).magnitude() <= 1e-8 &&
                (Interval(localDuration) * verticalDefect).magnitude() <= 1e-8 &&
                (Interval(localDuration) * lateralDefect).magnitude() <= 1e-8,
            "Stored crossing state failed the Cartesian acceleration check");
    checkFreeOffsetContinuation(world, SecondLoss{crossing->seconds, released}, event->seconds);
    const auto free = freeTrialAfterSecondLoss(world, corner, *event, stored, step, &impulses);
    const auto adapterTrial = solvePlanarReleaseStep(world, step);
    checkFirstReturnAfterRelease(world, adapterTrial.free.physicalEndpoint, direction);
    require(adapterTrial.lastCorner == *corner.retainedCornerIndex() && adapterTrial.free.updates == free.updates &&
                adapterTrial.impulses.captures == impulses.captures && adapterTrial.impulses.normal == impulses.normal &&
                adapterTrial.free.physicalEndpoint.size() == free.physicalEndpoint.size(),
            "Release step entry changed endpoint ownership, applied loads or update count");
    for (std::size_t body = 0; body < free.physicalEndpoint.size(); ++body) {
        const auto& expected = free.physicalEndpoint[body];
        const auto& actual = adapterTrial.free.physicalEndpoint[body];
        require(actual.q == expected.q && actual.v == expected.v, "Release step entry changed the body endpoint");
    }
    const auto [endpointWork, bodyLinear, bodyTorque, totalImpulse, totalAngular] =
        releaseEndpointBalance(world, step, free, impulses);
    std::printf("release_endpoint_balance direction=%d energyJ=%.17g bodyLinearNs=%.17g bodyTorqueNms=%.17g "
                "linearNs=%.17g angularNms=%.17g normalNs=%.17g\n", direction, endpointWork, bodyLinear,
                bodyTorque, totalImpulse, totalAngular, impulses.normal);
    require(std::abs(endpointWork) <= 1e-6 && bodyLinear <= 1e-8 && bodyTorque <= 1e-8 &&
                totalImpulse <= 1e-8 && std::abs(totalAngular) <= 1e-8 && impulses.normal > 0,
            "Complete mirrored release failed its independent endpoint balance");
    double linearUpper = 0;
    double angularUpper = 0;
    for (std::size_t body = 0; body < world.bodies.size(); ++body) {
        const auto& impulse = free.defect.impulses;
        const auto lengthSquared = square(impulse[3 * body]) + square(impulse[3 * body + 1]);
        const auto length = std::nextafter(std::sqrt(lengthSquared.upper), Interval::infinity);
        linearUpper = std::max(linearUpper, length);
        angularUpper = std::max(angularUpper, impulse[3 * body + 2].upper);
    }
    std::printf("stored_free_body_defect direction=%d linearUpperNs=%.17g angularUpperNms=%.17g "
                "workUpperJ=%.17g\n", direction, linearUpper, angularUpper, free.defect.work.upper);
    require(linearUpper <= 1e-8 && angularUpper <= 1e-8 && free.defect.work.upper <= 1e-6,
            "Free trajectory continuous body impulse or work bound exceeds the physical gate");
    std::printf("stored_free_endpoint direction=%d updates=%zu gapLowerM=%.17g speedLowerMps=%.17g\n",
                direction, free.updates, free.gapLower, free.speedLower);
    require(free.updates <= 20 && free.gapLower >= 7.11799e-5 && free.speedLower >= .02533999,
            "Stored free endpoint failed independent release lower bounds");
    std::printf("stored_second_to_physical_free direction=%d updates=%zu secondLocalSeconds=%.17g,%.17g "
                "departedGapLowerM=%.17g\n", direction, stored.updates, crossing->seconds.lower,
                crossing->seconds.upper, crossing->departingGap.lower);
    std::printf("numerical_prefix_cartesian_continuation direction=%d prefixUpdates=%zu "
                "firstSeconds=%.17g,%.17g secondLocalSeconds=%.17g,%.17g\n", direction,
                trial.changes.size() + 1, event->seconds.lower, event->seconds.upper,
                second.time.lower, second.time.upper);
}

} // namespace

int main() {
    try {
        validated_flow::requireArithmetic();
        checkReleaseOracle();
        checkStaggeredRelease();
        auto offsetWorld = support_release_fixture::definition();
        offsetWorld.captures.front().pa[1] = offsetWorld.halfExtent / 2;
        const auto root = exactOffsetRoot(offsetWorld);
        checkExactRootNeighborhood(offsetWorld, root);
        const auto secondLoss = checkExactRootToSecondLoss(offsetWorld, root);
        checkFreeOffsetContinuation(offsetWorld, secondLoss, firstOffsetReleaseTime());
        checkNumericalRootContinuation(-1);
        checkNumericalRootContinuation(1);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
