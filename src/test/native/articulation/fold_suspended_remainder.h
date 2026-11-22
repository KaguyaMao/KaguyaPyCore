#pragma once

#include "fold_approach.h"

namespace material_surface {
struct SuspendedRemainder {
    FoldMotion state;
    double sampleCoordinate;
    double stopImpulse;
    ContactPhaseResult phase;
};

// Each candidate starts with the same post-impact suspension and material
// state. Its constant-acceleration midpoint determines the two hulls, their
// support areas, and the material velocity field used in sliding work.
template<class Sample>
SuspendedRemainder suspendedFoldRemainder(const FoldMotion& start, double lower, double upper,
                                          double mass, double endTime, int& budget, Sample sample) {
    const auto h = endTime - start.time;
    if (!(h > 0 && mass > 0 && lower < upper)) {
        throw std::domain_error("Invalid suspended remainder interval");
    }
    double rate = start.velocity;
    double lastRate = rate;
    double lastResidual = 0;
    bool first = true;
    while (budget >= 2) {
        const double middle = start.coordinate + h * (3 * start.velocity + rate) / 8;
        const double end = start.coordinate + h * (start.velocity + rate) / 2;
        if (middle < lower || middle > upper || end < lower || end > upper) {
            throw std::domain_error("Suspended remainder crosses a travel boundary");
        }
        auto phase = sample(start.time + h / 2, middle, start.velocity, h, budget - 1);
        budget -= phase.iterations + 1;
        if (budget < 0 || phase.lowerImpulse || phase.upperImpulse || phase.witnesses.empty()) {
            throw std::domain_error("Suspended remainder requires supported free normal motion");
        }
        double traction = 0;
        for (auto& w : phase.witnesses) {
            if (!w.axialPatch || btFabs(w.separation) > 1e-12 || btFabs(w.relativeBefore.dot(w.normal)) > 1e-10 ||
                btFabs(w.relativeAfter.dot(w.normal)) > 1e-10) {
                throw std::domain_error("Suspended remainder lost closed sliding contact");
            }
            // The normal-only phase supplies the actual witness and pressure.
            // At unforced rest no tangential reaction is needed. Leave that
            // witness intact rather than dividing an entire zero-slip area.
            const auto& vertices = w.axialPatch->polygon;
            if (start.velocity == 0 && rate == 0 && phase.jointVelocity == 0 &&
                std::all_of(vertices.begin(), vertices.end(), [](const SlipVertex& vertex) {
                    return vertex.bias == 0;
                })) {
                continue;
            }
            w.traction = w.axialPatch->integrate(start.velocity, rate);
            w.frictionImpulse = w.tangent * w.traction->impulse;
            w.relativeAfter += w.tangent * (w.centroidJacobian * (rate - phase.jointVelocity));
            traction += w.traction->jointImpulse;
        }
        const double residual = mass * (rate - phase.jointVelocity) - traction;
        const bool holds = start.velocity == 0 && rate == 0 &&
                ((start.coordinate == upper && residual <= 0) || (start.coordinate == lower && residual >= 0));
        if (holds || btFabs(residual) < 1e-12) {
            phase.jointVelocity = rate;
            return {{endTime, end, rate}, middle, holds ? residual : 0., std::move(phase)};
        }
        const double slope = first ? mass : (residual - lastResidual) / (rate - lastRate);
        if (!(slope > 0) || !std::isfinite(slope)) {
            throw std::domain_error("Suspended sliding remainder has no monotone response");
        }
        first = false;
        lastRate = rate;
        lastResidual = residual;
        rate -= residual / slope;
    }
    throw std::domain_error("Suspended sliding remainder exhausted its update budget");
}
} // namespace material_surface
