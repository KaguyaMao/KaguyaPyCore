#include "capture_exponential_balance.h"
#include "capture_exponential_field.h"
#include "exponential_forcing_grid.h"
#include "single_corner_certificate.h"
#include "support_release_fixture.h"

#include <cstdio>
#include <string_view>

namespace {

using namespace capture_separation;

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void writeInitialGapRecord(std::size_t held, const implicit_planar::World& world, const Chart& chart,
                           const Vector& initial, const Vector& generator,
                           const polynomial_exponential::PathValues& trial) {
    const auto tilt = *chart.supportTiltIndex();
    const auto tiltVelocity = chart.dimension() + tilt;
    const auto separation = chart.separationIndices().front();
    require(initial[tilt] == 0 && initial[tiltVelocity] == 0 &&
                generator[tilt * initial.size() + tiltVelocity] == 1,
            "Initial gap record requires the horizontal, stationary handoff");
    const double gapSlope = (held == 0 ? -2 : 2) * world.halfExtent;
    std::printf("initial_gap_inputs %zu %a %a %a", held, initial[separation], gapSlope,
                trial.coefficients.front()[tilt]);
    for (std::size_t column = 0; column < initial.size(); ++column) {
        std::printf(" %a %a", generator[tiltVelocity * initial.size() + column], initial[column]);
    }
    std::printf("\n");
}

double cartesianFreeGapJerk(const implicit_planar::World& world,
                           const std::vector<implicit_planar::Body>& bodies, std::size_t corner) {
    using namespace implicit_planar;
    // This oracle uses the undamped two-body fixture. Differentiate the
    // original spring loads in world coordinates with no contact reaction.
    require(world.damping == 0, "Cartesian release oracle requires an undamped capture");
    double torque = 0;
    double torqueRate = 0;
    double verticalForceRate = 0;
    const auto supported = static_cast<std::size_t>(world.supportBody);
    const auto& plate = bodies.at(supported);
    for (const auto& capture : world.captures) {
        const bool supportIsA = static_cast<std::size_t>(capture.a) == supported;
        const bool supportIsB = static_cast<std::size_t>(capture.b) == supported;
        if (!supportIsA && !supportIsB) {
            continue;
        }
        const auto& other = bodies.at(supportIsA ? capture.b : capture.a);
        const auto a = point(plate, supportIsA ? capture.pa : capture.pb);
        const auto b = point(other, supportIsA ? capture.pb : capture.pa);
        const auto va = speed(plate, a);
        const auto vb = speed(other, b);
        const Arm force{world.stiffness * (b.y - a.y), world.stiffness * (b.z - a.z)};
        const Arm rate{world.stiffness * (vb[0] - va[0]), world.stiffness * (vb[1] - va[1])};
        torque += a.ry * force[1] - a.rz * force[0];
        verticalForceRate += rate[0];
        torqueRate += a.ry * rate[1] - a.rz * rate[0] - plate.v[2] * (a.rz * force[1] + a.ry * force[0]);
    }
    const auto held = point(plate, world.corner(static_cast<int>(corner)));
    const double omega = plate.v[2];
    const double angularAcceleration = torque / plate.inertia;
    const double angularJerk = torqueRate / plate.inertia;
    // Differentiate a_y - r_z*alpha - r_y*omega^2 at the corner.
    return verticalForceRate / plate.mass - held.rz * angularJerk -
           3 * held.ry * omega * angularAcceleration + held.rz * omega * omega * omega;
}

void runFirstHandoff(std::size_t held, bool writeExactInputs) {
    constexpr double dt = 1. / 60;
    // Match the earlier offset-release oracle. While both corners are held,
    // the free body is a forced oscillator. Its extension reaches 1/192 m
    // when 4*sin(32*t)+cos(32*t) = 5/3, at which the lighter reaction is zero.
    auto world = support_release_fixture::definition();
    const double offset = (held == 0 ? 1 : -1) * world.halfExtent / 2;
    world.captures.front().pa[1] = offset;
    world.bodies[1].q[1] = offset;
    const double releaseTime = (std::asin((5. / 3) / std::sqrt(17.)) - std::atan(.25)) / 32;
    const double separation = 1. / 192;
    const double speed = std::cos(32 * releaseTime) - .25 * std::sin(32 * releaseTime);
    world.bodies[1].q[0] = separation;
    world.bodies[1].v[0] = speed;

    const Chart face(world);
    const Chart corner(world, held);
    const auto initial = corner.coordinates(world.bodies);
    const auto faceLoad = observe(world, face, face.coordinates(world.bodies)).normalForce;
    const auto cornerLoad = observe(world, corner, initial).normalForce;
    require(std::abs(faceLoad[1 - held]) <= 1e-12 && std::abs(faceLoad[held] - 8. / 3) <= 1e-12 &&
                std::abs(faceLoad[held] - cornerLoad[held]) <= 1e-12,
            "Analytic single-corner initial state did not preserve the handoff load");

    const ExponentialField field(corner, world, initial);
    const auto& generator = field.frozenGenerator();
    const auto times = polynomial_exponential::forcingGrid(generator, initial.size(), dt - releaseTime);
    const polynomial_exponential::HermitePath path(generator, initial, times);
    // The incoming segment here is analytic. No prefix solve or production
    // event selection is credited; reserve one update for the step prediction.
    const auto trial = path.solve(field, 19);
    const auto balance = integrateBalance(world, corner, path, trial.values, times);
    const auto certificate = certifySingleCorner(world, corner, generator, initial, times, trial.values.coefficients);
    const auto witness = certificate.retainedReaction.witnessSeconds.value_or(std::pair{0., 0.});
    const double workDefect = balance.end.energy - balance.start.energy - balance.dampingWork;
    const double linearDefect = balance.end.linearMomentum[0] - balance.start.linearMomentum[0] -
                                (2 * world.gravity * times.back() + balance.normalImpulse);
    const double angularDefect = balance.end.angularMomentum - balance.start.angularMomentum - balance.angularImpulse;
    std::printf("single_corner_continuation held=%zu releaseSeconds=%.17g updates=%zu fixedPoint=%.17g "
                "workDefectJ=%.17g linearDefectNs=%.17g angularDefect=%.17g gapStatus=%d "
                "gapLowerM=%.17g certifiedReactionLocalSeconds=%.17g witnessLocalSeconds=%.17g,%.17g "
                "witnessUpperN=%.17g\n",
                held, releaseTime, trial.changes.size() + 1, trial.fixedPointDefect, workDefect, linearDefect,
                angularDefect, static_cast<int>(certificate.departingGap.status), certificate.departingGap.lower,
                certificate.retainedReaction.certifiedThroughSeconds, witness.first, witness.second,
                certificate.retainedReaction.witnessUpper);
    require(trial.changes.back() <= 1e-12 && trial.fixedPointDefect <= 1e-12 && trial.changes.size() + 1 <= 20,
            "Detached single-corner continuation exceeded the original update gate");
    require(std::abs(workDefect) <= 1e-6 && std::abs(linearDefect) <= 1e-8 && std::abs(angularDefect) <= 1e-8,
            "Detached single-corner continuation failed the original balance gates");
    require(certificate.retainedReaction.status == validated_flow::Sign::Tensile &&
                certificate.retainedReaction.witnessSeconds && 0 < witness.first && witness.second < times.back() &&
                0 < certificate.retainedReaction.certifiedThroughSeconds &&
                certificate.retainedReaction.certifiedThroughSeconds <= witness.first &&
                certificate.retainedReaction.witnessUpper < 0,
            "Detached continuation failed to locate the subsequent loss of support");

    const auto& crossing = certificate.reactionCrossing;
    require(crossing && crossing->reactionRate.upper < 0 && crossing->departingGap.lower > 0 &&
                crossing->releaseGapJerk.lower > 0 && crossing->freeFieldGapJerk &&
                crossing->freeFieldGapJerk->lower > 0 &&
                crossing->seconds.lower == certificate.retainedReaction.certifiedThroughSeconds &&
                crossing->seconds.upper <= witness.second,
            "Second loss of support did not establish a descending load and positive inactive gap in its bracket");
    std::printf("single_corner_crossing held=%zu localSeconds=%.17g,%.17g reactionRateNps=%.17g,%.17g "
                "departingGapLowerM=%.17g conditionalReleaseGapJerkMps3=%.17g,%.17g\n",
                held, crossing->seconds.lower, crossing->seconds.upper,
                crossing->reactionRate.lower, crossing->reactionRate.upper, crossing->departingGap.lower,
                crossing->releaseGapJerk.lower, crossing->releaseGapJerk.upper);

    // Sample only to cross-check the release response. The actual root
    // remains interval-valued and this trial has no installation path.
    const double crossingMidpoint = crossing->seconds.lower +
                                    .5 * (crossing->seconds.upper - crossing->seconds.lower);
    const auto crossingState = path.sample(trial.values, crossingMidpoint).state;
    const double physicalJerk = cartesianFreeGapJerk(world, physicalBodies(world, corner, crossingState), held);
    require(crossing->releaseGapJerk.lower <= physicalJerk && physicalJerk <= crossing->releaseGapJerk.upper,
            "Cartesian free gap jerk did not match the conditional release response in the crossing window");
    const auto& physicalBounds = *crossing->freeFieldGapJerk;
    require(physicalBounds.lower <= physicalJerk && physicalJerk <= physicalBounds.upper,
            "Cartesian free gap jerk fell outside the free-field window bound");
    std::printf("single_corner_cartesian_free_jerk held=%zu jerkMps3=%.17g windowMps3=%.17g,%.17g\n",
                held, physicalJerk, physicalBounds.lower, physicalBounds.upper);

    // Verify the interval witness in Cartesian coordinates using the moment
    // balance readback, independently of the interval reaction expression.
    const double witnessTime = witness.first + .5 * (witness.second - witness.first);
    const auto witnessState = path.sample(trial.values, witnessTime).state;
    const auto physical = observe(world, corner, witnessState);
    const auto bodies = physicalBodies(world, corner, witnessState);
    const auto departing = implicit_planar::point(bodies[world.supportBody], world.corner(static_cast<int>(1 - held)));
    require(physical.normalForce[held] <= certificate.retainedReaction.witnessUpper &&
                departing.y > world.floor,
            "Stored single-corner witness disagrees with Cartesian readback");
    std::printf("single_corner_witness held=%zu reactionN=%.17g departingGapM=%.17g\n",
                held, physical.normalForce[held], departing.y - world.floor);
    if (writeExactInputs) {
        writeInitialGapRecord(held, world, corner, initial, generator, trial.values);
    }
}

} // namespace

int main(int argc, char** argv) {
    try {
        const bool writeExactInputs = argc == 2 && std::string_view(argv[1]) == "exact-inputs";
        require(argc == 1 || writeExactInputs, "Unknown single-corner continuation mode");
        runFirstHandoff(0, writeExactInputs);
        runFirstHandoff(1, writeExactInputs);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
