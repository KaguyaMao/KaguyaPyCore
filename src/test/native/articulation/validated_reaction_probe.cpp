#include "capture_reaction_certificate.h"
#include "capture_exponential_field.h"
#include "exponential_forcing_grid.h"
#include "fixed_face_release_response.h"
#include "single_corner_release_trial.h"
#include "support_release_fixture.h"

#include <cstdio>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void scalarControls() {
    using namespace validated_flow;
    // y=(s-.5)^2-.01 solves y'=-y+(-.76+s+s^2). Sparse probes at
    // 0, .25, .75 and 1 see compression, but s=.5 has a tensile load.
    const Panel hidden({-1}, {.24}, {-.76, 1, 1});
    const Panel positive({-1}, {.26}, {-.74, 1, 1});
    const auto tensile = hidden.audit({{1}}, 0);
    const auto unresolved = positive.audit({{1}}, 0, 0);
    const auto nonnegative = positive.audit({{1}}, 0);
    require(tensile.status == Sign::Tensile && tensile.witnessUpper < 0,
            "Validated reaction missed the interior tensile witness");
    require(tensile.certifiedUntil <= .4 && tensile.fraction >= .4 &&
                tensile.fraction - tensile.certifiedUntil <= 1e-4 && tensile.witnessRow == 0,
            "Validated reaction failed to bracket the first loss of compression");
    require(unresolved.status == Sign::Unresolved, "Incomplete coverage passed the reaction gate");
    require(nonnegative.status == Sign::Nonnegative && nonnegative.lower >= 0 && nonnegative.lower <= .01000000000001,
            "Validated reaction failed the positive control");
    require(nonnegative.certifiedUntil == 1 && unresolved.certifiedUntil == 0,
            "Validated reaction misstated contiguous coverage");
    const Panel grazing({0}, {.25}, {-1, 2});
    require(grazing.rateUpper({1}, .49, .51) >= .02 && grazing.rateUpper({1}, .49, .51) < .021,
            "Validated rate mistook a grazing zero for a descending crossing");

    const Panel lastCell({0}, {.75}, {-1});
    const auto atEnd = lastCell.audit({{1}}, 0, 0);
    require(atEnd.status == Sign::Tensile && atEnd.certifiedUntil == 0 && atEnd.fraction == 1 &&
                atEnd.witnessUpper < 0,
            "Validated reaction missed tension at the final endpoint");

    // Starting slope is positive, but forcing turns it negative. Check both
    // the reaction gate and enclosure against the analytic endpoint.
    const Panel cancellation({-10}, {0}, {1, -30});
    const auto end = cancellation.endpoint().at(0);
    const double exact = -3 + .4 * (1 - std::exp(-10.));
    require(end.lower <= exact && end.upper >= exact, "Validated flow missed the cancelling analytic endpoint");
    require(cancellation.audit({{1}}, 0).status == Sign::Tensile,
            "Validated reaction missed the change of sign after derivative cancellation");
    std::printf("validated_reaction hiddenUpperN=%.17g positiveLowerN=%.17g positiveCells=%zu\n",
                tensile.witnessUpper, nonnegative.lower, nonnegative.cells);
}

void offsetCaptureControl() {
    using namespace validated_flow;
    implicit_planar::World world;
    world.support = true;
    world.supportBody = 0;
    world.halfExtent = .125;
    world.gravity = -10;
    world.stiffness = 1000;
    world.damping = 0;
    world.bodies = {{1, 1, {}, {}}, {1, 1, {}, {}}};
    // Reversed declaration verifies the chart's edge orientation. The
    // 2 N normal capture pull at a .25 m arm gives corner loads of 6/2 N.
    world.captures = {{1, 0, {0, 0}, {0, .25}}};
    const capture_separation::Chart chart(world);
    const auto count = chart.dimension();
    const auto size = 2 * count + 1;
    std::vector<double> state(size);
    state.back() = 1;
    state[chart.separationIndices().front()] = .002;
    std::vector<double> generator(size * size);
    const auto result = capture_separation::certifyReaction(world, chart, generator, state,
                                                            {0, 1. / 60}, {std::vector<double>(count)});
    require(result.status == Sign::Nonnegative && std::abs(result.lower - 2) <= 1e-10,
            "Fixed-face certificate disagrees with off-centre corner balance");
    // Apply a 6 N pull: the lighter corner now requires a tensile reaction.
    state[chart.separationIndices().front()] = .006;
    require(capture_separation::certifyReaction(world, chart, generator, state, {0, 1. / 60},
                                                {std::vector<double>(count)}).status == Sign::Tensile,
            "Fixed-face certificate missed an offset tensile reaction");
}

void releaseBracketControls() {
    using namespace capture_separation;
    using validated_flow::Sign;
    const auto world = support_release_fixture::definition();
    const Chart chart(world);
    const auto initial = chart.coordinates(world.bodies);
    const auto size = initial.size();
    const auto count = chart.dimension();
    const auto separation = chart.separationIndices().front();

    // Prescribed linear separation q=t. The first zero of (8-1024*q)/2
    // is exactly a panel boundary, which neither point sampling nor an
    // unresolved interval in the first panel can establish alone.
    const double boundary = 1. / 128;
    const Vector times{0, boundary, 2 * boundary};
    Vector linear(size * size);
    linear[separation * size + count + separation] = 1;
    const polynomial_exponential::Samples zeroForcing(2, Vector(count));
    const auto crossPanel = certifyReaction(world, chart, linear, initial, times, zeroForcing);
    require(crossPanel.status == Sign::Tensile && crossPanel.certifiedPanel == 0 && crossPanel.panel == 1 &&
                crossPanel.certifiedUntil >= 1 - 1e-4 && crossPanel.certifiedUntil < 1 &&
                crossPanel.fraction > 0 && crossPanel.fraction <= 1e-4 && crossPanel.witnessUpper < 0 &&
                crossPanel.witnessRateUpper >= -512 && crossPanel.witnessRateUpper < -511.999,
            "Validated reaction missed the first zero across a panel boundary");
    require(!crossPanel.witnessZeroFractions && !crossPanel.refinedCornerRates && crossPanel.otherRowLower <= 0,
            "Cross-panel certificate invented a local refinement or separated coincident rows");

    // With a half-width offset of either sign and the same prescribed q=t,
    // the rows are 4-256*t and 4-768*t, swapped when the offset is reversed.
    // The first zero is at 1/192 s, with the other corner still at 8/3 N.
    for (const int direction : {-1, 1}) {
        auto offset = world;
        offset.captures.front().pa[1] = direction * offset.halfExtent / 2;
        offset.bodies[1].q[1] = offset.captures.front().pa[1];
        const Chart offsetChart(offset);
        const auto distinct = certifyReaction(offset, offsetChart, linear,
                                              offsetChart.coordinates(offset.bodies), times, zeroForcing);
        require(distinct.status == Sign::Tensile && distinct.witnessRow == std::size_t(direction > 0) &&
                    distinct.witnessZeroFractions && distinct.otherRowLower > 2.66 &&
                    distinct.otherRowLower <= 8. / 3,
                "Failed to distinguish staggered corner unloading");
        const auto fractions = *distinct.witnessZeroFractions;
        const auto left = panelTime(times, distinct.panel, fractions[0]).lower;
        const auto right = panelTime(times, distinct.panel, fractions[1]).upper;
        require(left <= 1. / 192 && 1. / 192 <= right && right - left <= 1e-12,
                "Refined offset crossing missed its analytic root");
        require(distinct.refinedCornerRates.has_value(), "Missing rates in the staggered crossing bracket");
        const auto released = distinct.witnessRow;
        const auto held = 1 - released;
        const auto& rates = *distinct.refinedCornerRates;
        require(rates[released].lower <= -768 && rates[released].upper >= -768 &&
                    rates[held].lower <= -256 && rates[held].upper >= -256,
                "Staggered crossing rate bounds missed analytic rates");
        const auto response = boundReleaseRateResponse(offset, rates, held);
        const double h = offset.halfExtent;
        const double expectedJerk = 3 * h * h * offset.stiffness / (1 + h * h);
        const double expectedHeldRate = .5 * expectedJerk - offset.stiffness;
        require(response.cornerGapJerk[held].zero() && response.reactionRate[released].zero() &&
                    response.cornerGapJerk[released].lower > 0 &&
                    response.cornerGapJerk[released].lower <= expectedJerk &&
                    response.cornerGapJerk[released].upper >= expectedJerk &&
                    response.reactionRate[held].lower <= expectedHeldRate &&
                    response.reactionRate[held].upper >= expectedHeldRate &&
                    response.reactionRate[held].upper < 0,
                "Staggered release response failed its outward jerk or retained reaction check");
        std::printf("validated_staggered_release corner=%zu bracketSeconds=%.17g otherLowerN=%.17g "
                    "outwardJerkLowerMps3=%.17g\n", released, right - left, distinct.otherRowLower,
                    response.cornerGapJerk[released].lower);
    }

    // With the original force equations for this local control, the free
    // endpoint has q''=-8-1024*q and q(0)=0, q'(0)=1. The face would need
    // tension once 4*sin(32*t)+cos(32*t) crosses 2 on its rising branch.
    const ExponentialField field(chart, world, initial);
    const auto actual = certifyReaction(world, chart, field.frozenGenerator(), initial, times, zeroForcing);
    const double root = support_release_fixture::analyticReleaseTime();
    const double left = panelTime(times, actual.certifiedPanel, actual.certifiedUntil).lower;
    const double right = panelTime(times, actual.panel, actual.fraction).upper;
    const double exactRate = -512 * (std::cos(32 * root) - .25 * std::sin(32 * root));
    require(actual.status == Sign::Tensile && actual.witnessUpper < 0 &&
                left <= root && root <= right && right - left <= 1e-6 &&
                actual.witnessRateUpper >= exactRate && actual.witnessRateUpper < 0,
            "Validated reaction did not enclose the analytic capture release time");
    require(actual.witnessZeroFractions && actual.otherRowLower <= 0,
            "Symmetric crossing lost its refinement or invented positive residual support");
    const auto refined = *actual.witnessZeroFractions;
    const double refinedLeft = panelTime(times, actual.panel, refined[0]).lower;
    const double refinedRight = panelTime(times, actual.panel, refined[1]).upper;
    require(refinedLeft <= root && root <= refinedRight && refinedRight - refinedLeft <= 1e-12,
            "Refined symmetric crossing missed its analytic root");
    require(actual.refinedCornerRates.has_value(), "Missing rates in the symmetric crossing bracket");
    // Equal corner loads follow from the centred analytic control, not from
    // overlapping zero intervals. The response is conditional on both vanishing.
    const auto response = boundReleaseRateResponse(world, *actual.refinedCornerRates, std::nullopt);
    const double exactJerk = -2 * exactRate;
    for (const auto& jerk : response.cornerGapJerk) {
        require(jerk.lower > 0 && jerk.lower <= exactJerk && exactJerk <= jerk.upper,
                "Symmetric release jerk enclosure missed the analytic response");
    }
    std::printf("validated_release_bracket leftSeconds=%.17g rightSeconds=%.17g analyticSeconds=%.17g "
                "witnessRateUpperNps=%.17g\n", left, right, root, actual.witnessRateUpper);
}

void nonseparatingRateControl() {
    using validated_flow::Interval;
    auto world = support_release_fixture::definition();
    const double h = world.halfExtent;
    world.bodies[world.supportBody].inertia = h * h / 4;
    const std::array rates{Interval(-1.01, -.99), Interval(-3.01, -2.99)};
    const auto response = capture_separation::boundReleaseRateResponse(world, rates, std::nullopt);
    require(response.cornerGapJerk[0].lower <= -4 && response.cornerGapJerk[0].upper < 0 &&
                response.cornerGapJerk[1].lower > 0 && response.cornerGapJerk[1].upper >= 12,
            "Lowering both reactions did not expose the inward corner of the coupled face");
}

void checkIncomingReleaseState() {
    using namespace capture_separation;
    constexpr double dt = 1. / 60;
    std::optional<SingleCornerReleaseEvent> event;
    for (const int direction : {-1, 1, 0}) {
        auto world = support_release_fixture::definition();
        const double offset = direction * world.halfExtent / 2;
        world.captures.front().pa[1] = offset;
        world.bodies[1].q[1] = offset;
        const Chart face(world);
        const auto initial = face.coordinates(world.bodies);
        const ExponentialField field(face, world, initial);
        const auto& generator = field.frozenGenerator();
        const auto times = polynomial_exponential::forcingGrid(generator, initial.size(), dt);
        const polynomial_exponential::HermitePath path(generator, initial, times);
        const auto trial = path.solve(field, 19);
        require(trial.fixedPointDefect <= 1e-12 && trial.changes.back() <= 1e-12,
                "Incoming release path failed to converge");
        const auto audit = certifyReaction(world, face, generator, initial, times, trial.values.coefficients, &event);
        require(audit.status == validated_flow::Sign::Tensile, "Missing incoming loss of support");
        if (direction == 0) {
            require(!event, "Simultaneous loss of support retained a stale single-corner event");
            continue;
        }
        require(event && event->releasedCorner == std::size_t(direction > 0),
                "Incoming oscillator failed to identify the first departing corner");
        // Independent mass and moment balance gives q=1/192 m at
        // N=0. Conservation of oscillator energy gives v^2=8/9 m^2/s^2.
        const auto q = event->separations.at(0);
        const auto v = event->separationRates.at(0);
        const auto lengthRatio = q * 192;
        const auto speedSquared = v * v * 9;
        const double analyticTime = (std::asin((5. / 3) / std::sqrt(17.)) - std::atan(.25)) / 32;
        require(event->seconds.lower <= analyticTime && analyticTime <= event->seconds.upper &&
                    lengthRatio.lower <= 1 && lengthRatio.upper >= 1 && v.lower > 0 &&
                    speedSquared.lower <= 8 && speedSquared.upper >= 8 && audit.otherRowLower > 2.66,
                "Incoming event state disagrees with the offset oscillator");
        const Chart corner(world, 1 - event->releasedCorner);
        const auto used = static_cast<int>(trial.changes.size()) + 1;
        const auto result = trialFromSingleCornerRelease(world, *event, dt, used);
        require(result.impulseDefect.has_value(), "Missing continuous single-corner force audit");
        double worst = 0;
        for (const auto& bound : result.impulseDefect->absolute) {
            worst = std::max(worst, bound.upper);
        }
        std::printf("rooted_generalized_impulse released=%zu maximum=%.17g cells=%zu\n", event->releasedCorner,
                    worst, result.impulseDefect->cells);
        require(worst <= 1e-8, "Continuous single-corner generalized impulse defect exceeded the original gate");
        double linear = 0;
        double angular = 0;
        for (std::size_t body = 0; body < world.bodies.size(); ++body) {
            const auto& impulse = result.impulseDefect->bodyImpulses;
            const auto squared = square(impulse[3 * body]) + square(impulse[3 * body + 1]);
            linear = std::max(linear, std::nextafter(std::sqrt(squared.upper), validated_flow::Interval::infinity));
            angular = std::max(angular, impulse[3 * body + 2].upper);
        }
        std::printf("rooted_body_impulse released=%zu linearNormNs=%.17g angularNms=%.17g workJ=%.17g\n",
                    event->releasedCorner, linear, angular, result.impulseDefect->work.upper);
        require(linear <= 1e-8 && angular <= 1e-8 && result.impulseDefect->work.upper <= 1e-6,
                "Continuous per-body impulse or work audit failed on single-corner phase");
        const auto& bounded = result.certificate;
        auto perturbed = result.generator;
        const auto tilt = *corner.supportTiltIndex();
        auto& affine = perturbed[(corner.dimension() + tilt) * (event->cornerState.size() + 1) + (event->cornerState.size() + 1) - 1];
        affine = std::nextafter(affine, validated_flow::Interval::infinity);
        require(!zeroAngularAccelerationAtRelease(world, corner, *event, perturbed, result.firstPolynomial),
                "One-ulp change in the affine acceleration passed exact root compatibility");
        std::printf("rooted_single_corner released=%zu updates=%zu gapStatus=%d throughSeconds=%.17g "
                    "retainedThroughSeconds=%.17g\n", event->releasedCorner, result.updates,
                    static_cast<int>(bounded.departingGap.status), bounded.departingGap.certifiedThroughSeconds,
                    bounded.retainedReaction.certifiedThroughSeconds);
        require(bounded.departingGap.status == validated_flow::Sign::Nonnegative &&
                    bounded.reactionCrossing && bounded.reactionCrossing->reactionRate.upper < 0 &&
                    bounded.reactionCrossing->departingGap.lower > 0 &&
                    bounded.departingGap.certifiedThroughSeconds >= bounded.reactionCrossing->seconds.upper,
                "Stored outgoing path lost separation before the second unloading");
        std::printf("incoming_release corner=%zu updates=%zu timeSeconds=%.17g,%.17g qM=%.17g,%.17g "
                    "vMps=%.17g,%.17g\n", event->releasedCorner, trial.changes.size() + 1,
                    event->seconds.lower, event->seconds.upper, q.lower, q.upper, v.lower, v.upper);
    }
}

void singleCornerCertificateControls() {
    using namespace capture_separation;
    using validated_flow::Sign;
    const auto world = support_release_fixture::definition();
    constexpr double dt = 1. / 60;
    constexpr unsigned depth = 8;
    for (const std::size_t held : {0, 1}) {
        const Chart chart(world, held);
        const auto count = chart.dimension();
        const auto size = 2 * count + 1;
        const auto tilt = *chart.supportTiltIndex();
        const auto separation = chart.separationIndices().front();
        const double direction = held == 0 ? -1 : 1;
        Vector initial(size);
        initial.back() = 1;
        initial[tilt] = direction / 8;
        Vector generator(size * size);
        for (std::size_t i = 0; i < count; ++i) {
            generator[i * size + count + i] = 1;
        }
        const auto constant = certifySingleCorner(world, chart, generator, initial, {0, dt}, {Vector(count)}, depth);
        const double rz = world.halfExtent * (std::cos(1. / 8) - std::sin(1. / 8));
        const double exactReaction = 8 / (1 + rz * rz);
        const double exactGap = 2 * world.halfExtent * std::sin(1. / 8);
        require(constant.retainedReaction.status == Sign::Nonnegative &&
                    exactReaction - 1e-7 <= constant.retainedReaction.lower && constant.retainedReaction.lower <= exactReaction &&
                    constant.departingGap.status == Sign::Nonnegative &&
                    exactGap - 1e-7 <= constant.departingGap.lower && constant.departingGap.lower <= exactGap,
                "Single-corner certificate missed the constant Cartesian balance or gap");

        // q_y = (s-s^2)/16, s=t/dt. Both endpoints have their original
        // positive reaction. At the middle the upward pull is 16 N > 8 N.
        auto tensile = initial;
        tensile[count + separation] = 1 / (16 * dt);
        Vector force(count);
        force[separation] = -2 / (16 * dt * dt);
        const auto hiddenTension = certifySingleCorner(world, chart, generator, tensile, {0, dt}, {force}, depth);
        require(hiddenTension.retainedReaction.status == Sign::Tensile &&
                    hiddenTension.departingGap.status == Sign::Nonnegative,
                "Single-corner certificate missed the interior tensile load or rejected its independent gap");
        const double firstZero = dt * (1 - std::sqrt(.5)) / 2;
        const auto& tension = hiddenTension.retainedReaction;
        require(tension.witnessSeconds && tension.witnessUpper < 0 &&
                    tension.certifiedThroughSeconds > 0 && tension.certifiedThroughSeconds <= firstZero &&
                    firstZero < tension.witnessSeconds->first && hiddenTension.departingGap.certifiedThroughSeconds >=
                    std::nextafter(dt, 0.),
                "Single-corner audit conflated the certified force prefix with full gap coverage");
        const double exactCrossingRate = -64 * std::sqrt(.5) / (dt * (1 + rz * rz));
        // For this prescribed flow the held corner and torque arm stay
        // fixed. The free gap acceleration is (1024*q_y - 8) / m.
        const double exactFreeGapJerk = 64 * std::sqrt(.5) / dt;
        const auto& crossing = hiddenTension.reactionCrossing;
        require(crossing && crossing->seconds.lower <= firstZero && firstZero <= crossing->seconds.upper &&
                    crossing->reactionRate.lower <= exactCrossingRate && exactCrossingRate <= crossing->reactionRate.upper &&
                    crossing->reactionRate.upper < 0 && crossing->departingGap.lower > 0 &&
                    crossing->departingGap.lower <= exactGap && exactGap <= crossing->departingGap.upper &&
                    crossing->releaseGapJerk.lower > 0 && crossing->releaseGapJerk.lower <= exactFreeGapJerk &&
                    exactFreeGapJerk <= crossing->releaseGapJerk.upper && crossing->freeFieldGapJerk &&
                    crossing->freeFieldGapJerk->lower > 0 && crossing->freeFieldGapJerk->lower <= exactFreeGapJerk &&
                    exactFreeGapJerk <= crossing->freeFieldGapJerk->upper,
                "Single-corner crossing bounds missed the analytic force rate, gap, or local release response");

        // The endpoints have a positive gap, but the sign of the tilt
        // y=(1/64 - s/8 + s*s/8) flips in the interior.
        auto penetrating = initial;
        penetrating[tilt] = direction / 64;
        penetrating[count + tilt] = -direction / (8 * dt);
        force.assign(count, 0);
        force[tilt] = direction / (4 * dt * dt);
        const auto hiddenGap = certifySingleCorner(world, chart, generator, penetrating, {0, dt}, {force}, depth);
        require(hiddenGap.departingGap.status == Sign::Tensile,
                "Single-corner certificate missed the interior penetration");
        const auto coverage = certifySingleCorner(world, chart, generator, penetrating, {0, dt}, {force}, 0);
        require(coverage.departingGap.status == Sign::Unresolved && coverage.departingGap.certifiedThroughSeconds == 0,
                "Incomplete coverage became a continuous gap certificate");
        std::printf("validated_single_corner held=%zu reactionLowerN=%.17g gapLowerM=%.17g\n",
                    held, constant.retainedReaction.lower, constant.departingGap.lower);
    }
}

} // namespace

int main() {
    try {
        validated_flow::requireArithmetic();
        scalarControls();
        offsetCaptureControl();
        releaseBracketControls();
        checkIncomingReleaseState();
        nonseparatingRateControl();
        singleCornerCertificateControls();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
