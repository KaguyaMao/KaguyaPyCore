#include "free_recontact.h"
#include "normal_impact.h"

#include <cstdio>

namespace {
void require(bool value, const char* message) {
    if (!value) {
        throw std::runtime_error(message);
    }
}

void ballisticReturn() {
    using namespace capture_separation;
    constexpr double dt = 1. / 60;
    constexpr double launch = 1. / 16;
    constexpr double gravity = -10;
    constexpr double mass = 2;
    // Independently, q=t*(launch+g*t/2), hence t_return=-2*launch/g
    // and v_return=-launch. The initial zero opens and must be passed.
    const auto root = firstFreeRecontact({0, launch}, {gravity}, dt, 0);
    require(root.has_value(), "Missing first ballistic return");
    const auto seconds = root->fraction * dt;
    const auto time = validated_flow::Interval(2 * launch) / -gravity;
    const auto speed = root->state.at(1);
    require(seconds.lower <= time.lower && seconds.upper >= time.upper && seconds.upper - seconds.lower < 1e-12 &&
                speed.lower <= -launch && speed.upper >= -launch && speed.upper < 0,
            "Return event disagrees with analytic time or incoming velocity");
    const double incident = speed.lower + .5 * (speed.upper - speed.lower);
    for (const double restitution : {0., .5, 1.}) {
        const auto hit = normal_impact::solve({mass}, {incident}, {1}, restitution);
        const double impulse = mass * (1 + restitution) * launch;
        const double work = .5 * mass * (restitution * restitution - 1) * launch * launch;
        require(std::abs(hit.impulse.front() - impulse) <= 1e-12 && std::abs(hit.work - work) <= 1e-12 &&
                    std::abs(hit.velocity.front() - restitution * launch) <= 1e-12,
                "Return impact disagrees with momentum, work or restitution");
        std::printf("ballistic_return restitution=%.1f seconds=%.17g,%.17g impulseNs=%.17g workJ=%.17g\n",
                    restitution, seconds.lower, seconds.upper, hit.impulse.front(), hit.work);
    }
    require(!firstFreeRecontact({0, launch}, {gravity}, dt / 2, 0),
            "Flight ending before first return produced an impact");
}
// Ambiguous prefixes cannot certify absence of contact or authorize an impulse.
void checkPrefixCoverage() {
    using capture_separation::firstFreeRecontact;
    const auto unresolved = [](const validated_flow::Values& start, double acceleration) {
        try {
            firstFreeRecontact(start, {acceleration}, 1, 0);
        } catch (const std::runtime_error& error) {
            return std::string(error.what()) == "Unresolved free contact prefix";
        }
        return false;
    };
    require(unresolved({.25, -1}, 2), "Grazing minimum accepted as resolved");
    require(unresolved({1, -1}, 0), "Unbracketed panel-end zero accepted");
    require(unresolved({validated_flow::Interval(-.01, .01), 1}, 0), "Uncertain starting gap accepted");
    // q=(t-3/16)*(t-11/16) has both a descending and an ascending crossing.
    const auto first = firstFreeRecontact({33./256, -14./16}, {2}, 1, 0);
    require(first && first->fraction.lower <= 3./16 && first->fraction.upper >= 3./16 &&
                first->fraction.upper - first->fraction.lower < 1e-12 && first->state[1].upper < 0,
            "Failed to isolate first of two crossings");
}
} // namespace

int main() {
    try {
        validated_flow::requireArithmetic();
        ballisticReturn();
        checkPrefixCoverage();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
