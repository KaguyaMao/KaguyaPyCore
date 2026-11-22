#pragma once

#include "planar_release_step.h"

namespace capture_separation {

inline void auditFreeReturn(const implicit_planar::World& world, double dt, const PlanarFreeReturn& step) {
    using namespace validated_flow;
    const auto count = 3 * world.bodies.size();
    const auto balance = releaseEndpointBalance(world, dt, step.endpoint, step.impulses);
    for (std::size_t i = 0; i < count; i += 3) {
        const auto& defect = step.defect.impulses;
        if ((square(defect[i]) + square(defect[i + 1])).upper > 1e-16 || defect[i + 2].upper > 1e-8) {
            throw std::runtime_error("Airborne continuous body impulse defect exceeded");
        }
    }
    if (!(step.defect.work.upper <= 1e-6 && std::abs(balance.energy - step.impact.work) <= 1e-6 &&
          balance.bodyLinear <= 1e-8 && balance.bodyAngular <= 1e-8 && balance.totalLinear <= 1e-8 &&
          std::abs(balance.totalAngular) <= 1e-8 && step.updates <= 20)) {
        throw std::runtime_error("Airborne endpoint impulse or energy audit failed");
    }
}

inline PlanarFreeReturn continueRetainedCorner(const implicit_planar::World& world, double dt, int corner) {
    world.validate(dt);
    if (dt != 1. / 60 || !world.support || world.damping != 0) {
        throw std::invalid_argument("Unsupported retained corner world");
    }
    const Chart chart(world, corner);
    const auto initial = chart.coordinates(world.bodies);
    const validated_flow::Values anchor(initial.begin(), initial.end() - 1);
    const auto rows = 3 * world.bodies.size();
    PlanarFreeReturn step{{}, ReleaseStepBalance(world), {validated_flow::Values(rows), {}}, {}, {}, corner, 0};
    advanceRetainedCorner(world, chart, initial, anchor, dt, dt, step);
    auditFreeReturn(world, dt, step);
    return step;
}

inline PlanarFreeReturn solvePlanarFreeReturn(const implicit_planar::World& world, double dt) {
    using namespace validated_flow;
    world.validate(dt);
    if (dt != 1. / 60 || !world.support || world.damping != 0) {
        throw std::invalid_argument("Unsupported planar free-return world");
    }
    const auto& plate = world.bodies.at(world.supportBody);
    const int corner = std::sin(plate.q[2]) > 0 ? 1 : 0;
    const auto point = implicit_planar::point(plate, world.corner(corner));
    const std::size_t count = 3 * world.bodies.size();
    const std::size_t size = 2 * count + 1;
    const std::size_t pivot = 3 * world.supportBody;
    Vector initial(size, 1);
    Vector generator(size * size);
    for (std::size_t row = 0; row < count; ++row) {
        initial[row] = world.bodies[row / 3].q[row % 3];
        initial[count + row] = world.bodies[row / 3].v[row % 3];
        generator[row * size + count + row] = 1;
    }
    initial[pivot] = point.y - world.floor;
    initial[count + pivot] = implicit_planar::speed(plate, point)[0];
    Values state(initial.begin(), initial.end() - 1);
    PlanarFreeReturn step{{}, ReleaseStepBalance(world), {Values(count), {}}, {}, {}, corner, 1};
    const FreeReleaseField field(world, corner);
    const auto times = polynomial_exponential::forcingGrid(generator, size, dt);
    const polynomial_exponential::HermitePath path(generator, initial, times);
    const auto fit = path.solveAtNodes([&](std::size_t, const Vector& x) { return field.valueAndSlope(x, false); }, 19);
    step.updates += fit.changes.size();
    if (!(fit.changes.back() <= 1e-12 && fit.fixedPointDefect <= 1e-12)) {
        throw std::runtime_error("Airborne forcing failed to converge");
    }
    const auto bodiesAt = [&](double t) {
        return releaseBodies(world, releaseCartesianState(world, corner, path.sample(fit.values, t).state));
    };
    const auto accumulateFree = [&](double time, double weight) {
        step.impulses.accumulate(world, bodiesAt(time), {0, 0}, weight);
    };
    for (std::size_t i = 0; i + 1 < times.size(); ++i) {
        const auto& polynomial = fit.values.coefficients[i];
        const double width = times[i + 1] - times[i];
        const auto box = freePanelState(state, polynomial, width, {0, 1});
        const auto [s, c] = planarSinCos(box[pivot + 2]);
        if ((Interval(corner == 0 ? -1 : 1) * s).lower <= 0 || c.lower <= 0) {
            throw std::runtime_error("Airborne lowest corner changes within panel");
        }
        boundFreePanelDefect(world, field, corner, state, polynomial, width, step.defect);
        const auto hit = firstFreeRecontact(state, polynomial, width, pivot);
        if (hit) {
            step.hitTime = Interval(times[i]) + hit->fraction * width;
            if (!(step.hitTime->upper - step.hitTime->lower < 1e-12 && step.hitTime->upper < dt)) {
                throw std::runtime_error("Unresolved airborne impact time");
            }
            const double time = intervalCenter(*step.hitTime);
            step.impulses.integrate(times, time, accumulateFree);
            // Use one time on the fitted path for all bodies, keeping their
            // relative positions and velocities correlated at the handoff.
            const auto root = bodiesAt(time);
            const auto bounds = releaseCartesianState(world, corner, hit->state);
            for (std::size_t j = 0; j < count; ++j) {
                const double q = root[j / 3].q[j % 3];
                const double v = root[j / 3].v[j % 3];
                if (!(q >= bounds[j].lower && q <= bounds[j].upper &&
                      v >= bounds[count + j].lower && v <= bounds[count + j].upper)) {
                    throw std::runtime_error("Coupled impact sample outside the event enclosure");
                }
            }
            finishInelasticReturn(world, root, bounds, dt - time, Interval(dt) - *step.hitTime, step);
            break;
        }
        state = freePanelState(state, polynomial, width, 1);
    }
    if (!step.hitTime) {
        step.endpoint = bodiesAt(dt);
        step.impulses.integrate(times, dt, accumulateFree);
    }
    auditFreeReturn(world, dt, step);
    return step;
}

} // namespace capture_separation
