#pragma once

#include "free_panel_balance.h"
#include "single_corner_release_trial.h"
#include "normal_impact.h"
#include "return_enclosure.h"

namespace capture_separation {

// A complete airborne physical step of the two-body fixture. A single closing
// corner can transition to persistent inelastic support. All forces are read
// from the world. No state is written by this trial.
struct PlanarFreeReturn {
    std::vector<implicit_planar::Body> endpoint;
    ReleaseStepBalance impulses;
    FreeBodyDefect defect;
    std::optional<validated_flow::Interval> hitTime;
    normal_impact::Trial impact;
    int corner;
    int updates;
    validated_flow::Values endpointWindow;
    bool supported = false;
};

inline void advanceRetainedCorner(const implicit_planar::World& world, const Chart& chart,
                                  const Vector& initial, const validated_flow::Values& anchor, double remaining,
                                  validated_flow::Interval duration, PlanarFreeReturn& step) {
    const auto dofs = 3 * world.bodies.size();
    const ExponentialField field(chart, world, initial);
    const auto& generator = field.frozenGenerator();
    const auto times = polynomial_exponential::forcingGrid(generator, initial.size(), duration.upper);
    const polynomial_exponential::HermitePath path(generator, initial, times);
    if (++step.updates >= 20) {
        throw std::runtime_error("Insufficient updates for returning support");
    }
    const auto fit = path.solve(field, 20 - step.updates);
    step.updates += fit.changes.size();
    if (!(fit.changes.back() <= 1e-12 && fit.fixedPointDefect <= 1e-12)) {
        throw std::runtime_error("Returning corner forcing failed to converge");
    }
    const auto cert = certifySingleCorner(world, chart, generator, initial, times, fit.values.coefficients,
                                          20, nullptr, &anchor);
    if (cert.retainedReaction.status != validated_flow::Sign::Nonnegative ||
        cert.departingGap.status != validated_flow::Sign::Nonnegative || cert.departingGap.lower <= 0) {
        throw std::runtime_error("Returning support did not persist to step end");
    }
    const auto defect = boundCornerImpulseDefect(world, chart, generator, anchor,
                                                times, fit.values.coefficients, duration.upper, !step.hitTime);
    for (std::size_t i = 0; i < dofs; ++i) {
        step.defect.impulses[i] += defect.bodyImpulses[i];
    }
    step.defect.work += defect.work;
    step.impulses.supported(world, chart, path, fit.values, times, remaining);
    step.endpoint = physicalBodies(world, chart, path.sample(fit.values, remaining).state);
    step.endpointWindow = cornerEndpointWindow(chart, generator, anchor, times, fit.values.coefficients, duration);
    for (std::size_t i = 0; i < dofs; ++i) {
        const auto& body = step.endpoint[i / 3];
        const auto q = step.endpointWindow[i];
        const auto v = step.endpointWindow[dofs + i];
        if (!(q.lower <= body.q[i % 3] && body.q[i % 3] <= q.upper &&
              v.lower <= body.v[i % 3] && body.v[i % 3] <= v.upper)) {
            throw std::runtime_error("Coupled endpoint outside full event window");
        }
    }
    step.supported = true;
}

inline void finishInelasticReturn(const implicit_planar::World& world, std::vector<implicit_planar::Body> bodies,
                                  const validated_flow::Values& incomingBounds, double remaining,
                                  validated_flow::Interval duration, PlanarFreeReturn& step) {
    const std::size_t dofs = 3 * bodies.size();
    const auto owner = world.supportBody;
    const auto pivot = implicit_planar::point(bodies[owner], world.corner(step.corner));
    Vector mass(dofs * dofs);
    Vector before;
    for (const auto& body : bodies) {
        before.insert(before.end(), body.v.begin(), body.v.end());
    }
    for (std::size_t i = 0; i < dofs; ++i) {
        mass[i * dofs + i] = i % 3 == 2 ? bodies[i / 3].inertia : bodies[i / 3].mass;
    }
    Vector normal(dofs);
    normal[3 * owner] = 1;
    normal[3 * owner + 2] = -pivot.rz;
    step.impact = normal_impact::solve(mass, before, normal, 0);
    const double impulse = step.impact.impulse.at(0);
    if (!(impulse > 0 && std::abs(step.impact.normalAfter.at(0)) < 1e-10)) {
        throw std::runtime_error("Invalid inelastic returning corner");
    }
    implicit_planar::add(step.impulses.bodies, owner, pivot, impulse, 0);
    step.impulses.angular -= pivot.z * impulse;
    step.impulses.normal += impulse;
    step.updates += step.impact.updates;
    for (std::size_t i = 0; i < dofs; ++i) {
        bodies[i / 3].v[i % 3] = step.impact.velocity[i];
    }
    const Chart chart(world, step.corner);
    const auto initial = chart.coordinates(bodies);
    const auto anchor = inelasticCornerState(world, chart, incomingBounds, impulse);
    for (std::size_t i = 0; i < anchor.size(); ++i) {
        if (!(anchor[i].lower <= initial[i] && initial[i] <= anchor[i].upper)) {
            throw std::runtime_error("Corner handoff outside impulse enclosure");
        }
    }
    advanceRetainedCorner(world, chart, initial, anchor, remaining, duration, step);
}

} // namespace capture_separation
