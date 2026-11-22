#pragma once

#include "free_recontact.h"
#include "normal_impact.h"

namespace vertical_contact {

using validated_flow::Interval;

struct Impact {
    Interval seconds;
    Interval incident;
    normal_impact::Trial response;
};

struct Step {
    Interval gap;
    Interval speed;
    std::vector<Impact> impacts;
    double supportImpulse = 0;
    double normalImpulse = 0;
    double work = 0;
    int updates = 0;
};

inline double center(Interval x) {
    return x.lower + .5 * (x.upper - x.lower);
}

// Normal translation against a horizontal plane under constant downward gravity.
// Time enclosures (seconds) carry over from each return to the remaining flight.
inline Step solve(double gap, double velocity, double gravity, double mass, double restitution, double dt) {
    if (!(mass > 0 && gravity < 0 && gap >= 0 && restitution >= 0 && restitution <= 1 && dt > 0)) {
        throw std::invalid_argument("Unsupported vertical contact input");
    }
    Step step;
    validated_flow::Values start{gap, velocity};
    Interval elapsed;
    while (true) {
        const Interval remaining = Interval(dt) - elapsed;
        if (!(remaining.lower > 0) || ++step.updates > 20) {
            throw std::runtime_error("Unresolved vertical contact time or update budget");
        }
        if (start[0].zero() && start[1].zero()) {
            // The constant normal force exactly balances the weight at zero velocity.
            step.supportImpulse = center(remaining) * (-mass * gravity);
            step.normalImpulse += step.supportImpulse;
            break;
        }
        const double width = remaining.upper;
        auto root = capture_separation::firstFreeRecontact(start, {gravity}, width, 0);
        if (!root) {
            const auto end = capture_separation::freePanelState(start, {gravity}, width, remaining / width);
            step.gap = end[0];
            step.speed = end[1];
            if (step.gap.lower < 0) {
                throw std::runtime_error("Unresolved vertical endpoint clearance");
            }
            break;
        }
        const Interval local = root->fraction * width;
        if (!(local.lower > 0 && local.upper < remaining.lower && local.upper - local.lower < 1e-12)) {
            throw std::runtime_error("Ambiguous vertical impact time");
        }
        elapsed += local;
        const Interval incident = root->state[1];
        auto response = normal_impact::solve({mass}, {center(incident)}, {1}, restitution);
        step.updates += response.updates;
        const Interval outgoing = -incident * restitution;
        if (response.velocity[0] < outgoing.lower || response.velocity[0] > outgoing.upper) {
            throw std::runtime_error("Vertical impact violates certified restitution law");
        }
        step.normalImpulse += response.impulse[0];
        step.work += response.work;
        step.impacts.push_back({elapsed, incident, std::move(response)});
        // At the bracketed zero, the contact coordinate is zero by definition.
        start = {0, outgoing};
    }
    const double endVelocity = center(step.speed);
    const double momentum = mass * (endVelocity - velocity - gravity * dt);
    const double energy = mass * (.5 * (endVelocity - velocity) * (endVelocity + velocity) -
                                  gravity * (center(step.gap) - gap));
    if (!(std::abs(momentum - step.normalImpulse) <= 1e-12 && std::abs(energy - step.work) <= 1e-12)) {
        throw std::runtime_error("Vertical trial failed whole-step impulse or energy balance");
    }
    return step;
}

} // namespace vertical_contact
