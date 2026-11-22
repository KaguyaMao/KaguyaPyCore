#pragma once

#include "fold_contact_phase.h"

namespace material_surface {
struct FoldMotion {
    double time;
    double coordinate;
    double velocity;
};

struct FoldArrival {
    FoldMotion state;
    ContactPhaseResult impulses;
    double sampleCoordinate;
    double sampleTime;
};

// Guided straight spans: normal displacement is decoupled from the axial
// coordinate. At fixed sample geometry the normal impulse scales with time.
// Tangential slip and its zero line must be evaluated at the new end rate.
template<class DurationRatio>
double integrateApproachTraction(ContactPhaseResult& phase, double mass, double initialVelocity,
                                 DurationRatio durationRatio, int budget) {
    std::vector<AxialSlipPatch> patches;
    if (phase.lowerImpulse || phase.upperImpulse || phase.witnesses.empty()) {
        throw std::domain_error("Approach requires supported travel before impact");
    }
    for (const auto& witness : phase.witnesses) {
        if (!witness.axialPatch || btFabs(witness.separation) > 1e-12 ||
            btFabs(witness.relativeBefore.dot(witness.normal)) > 1e-10 ||
            btFabs(witness.relativeAfter.dot(witness.normal)) > 1e-10) {
            if (std::getenv("FOLD_TRACE")) {
                std::fprintf(stderr, "approach witness carrier=%d patch=%d gap=%a speedBefore=%a speedAfter=%a "
                                     "normal=(%a,%a,%a) point=(%a,%a,%a) Jn=(%a,%a,%a)\n",
                             witness.carrier, bool(witness.axialPatch), witness.separation,
                             witness.relativeBefore.dot(witness.normal), witness.relativeAfter.dot(witness.normal),
                             witness.normal.x(), witness.normal.y(), witness.normal.z(),
                             witness.materialPoint.x(), witness.materialPoint.y(), witness.materialPoint.z(),
                             witness.normalImpulse.x(), witness.normalImpulse.y(), witness.normalImpulse.z());
            }
            throw std::domain_error("Approach requires closed planar contact");
        }
        patches.push_back(*witness.axialPatch);
    }
    const auto solution = solveAxialSliding(mass, initialVelocity, phase.jointVelocity, patches, budget, durationRatio);
    const double ratio = durationRatio(solution.velocity);
    for (size_t i = 0; i < phase.witnesses.size(); ++i) {
        auto& w = phase.witnesses[i];
        w.relativeAfter = w.relativeBefore + w.tangent * (w.centroidJacobian * (solution.velocity - initialVelocity));
        w.normalImpulse *= ratio;
        w.axialPatch->frictionLimit *= ratio;
        w.traction = solution.tractions[i];
        w.frictionImpulse = w.tangent * w.traction->impulse;
    }
    phase.jointVelocity = solution.velocity;
    phase.iterations += solution.evaluations;
    return ratio;
}

// Finite springs and captures depend on the duration through both the free
// momentum and their implicit compliance. Evaluate their actual impulses at
// the same candidate duration as the distributed sliding and event residual.
template<class Sample>
FoldArrival approachWithAttachments(const FoldMotion& start, double boundary, double boundaryVelocity,
                                    double endTime, double mass, int& budget, Sample sample) {
    double h = (boundary - start.coordinate) / (start.velocity - boundaryVelocity);
    if (!(h > 0 && start.time + h <= endTime) || budget < 2) {
        throw std::domain_error("No suspended approach inside the step");
    }
    --budget; // initial time prediction
    double rate = start.velocity;
    double priorRate = rate;
    double priorResidual = 0;
    bool first = true;
    while (true) {
        const double finish = boundary + h * boundaryVelocity;
        const double middle = (start.coordinate + finish) / 2;
        const double time = start.time + h / 2;
        auto phase = sample(time, middle, start.velocity, h, budget, rate);
        budget -= phase.iterations;
        if (budget < 0 || phase.lowerImpulse || phase.upperImpulse || phase.witnesses.empty()) {
            throw std::domain_error("Unsupported or over-budget suspended approach");
        }
        double axialImpulse = 0;
        for (const auto& w : phase.witnesses) {
            if (!w.traction || btFabs(w.separation) > 1e-12 ||
                btFabs(w.relativeBefore.dot(w.normal)) > 1e-10 || btFabs(w.relativeAfter.dot(w.normal)) > 1e-10) {
                throw std::domain_error("Suspended approach requires a closed sliding patch");
            }
            axialImpulse += w.traction->jointImpulse;
        }
        if (btFabs(mass * (phase.jointVelocity - start.velocity) - axialImpulse) > 1e-12) {
            throw std::domain_error("Installed sliding impulse failed axial momentum balance");
        }
        const double residual = mass * (rate - phase.jointVelocity);
        if (btFabs(residual) < 1e-12) {
            const double transported = start.coordinate + h * (start.velocity + phase.jointVelocity) / 2;
            if (btFabs(transported - finish) > 1e-12) {
                throw std::domain_error("Suspended event transport failed closure");
            }
            return {{start.time + h, transported, phase.jointVelocity}, std::move(phase), middle, time};
        }
        const double slope = first ? mass : (residual - priorResidual) / (rate - priorRate);
        if (!(slope > 0) || !std::isfinite(slope) || budget < 1) {
            throw std::domain_error("Suspended event exhausted its sliding response");
        }
        first = false;
        priorResidual = residual;
        priorRate = rate;
        rate -= residual / slope;
        h = (boundary - start.coordinate) / ((start.velocity + rate) / 2 - boundaryVelocity);
        if (!(h > 0 && start.time + h <= endTime)) {
            throw std::domain_error("Suspended event moved outside the interval");
        }
    }
}

template<class Sample>
FoldArrival approachBoundary(const FoldMotion& start, double boundaryAtStart, double boundaryVelocity,
                             double endTime, double axialMass, int& remainingUpdates, Sample sample) {
    const double distance = boundaryAtStart - start.coordinate;
    const double predicted = distance / (start.velocity - boundaryVelocity);
    if (!(predicted > 0 && start.time + predicted <= endTime) || remainingUpdates < 2) {
        throw std::domain_error("No in-step monotone approach prediction");
    }
    --remainingUpdates;
    const double midpointTime = start.time + predicted / 2;
    const double midpointCoordinate = start.coordinate + start.velocity * predicted / 2;
    auto phase = sample(midpointTime, midpointCoordinate, start.velocity, predicted, remainingUpdates);
    if (!phase.attachments.impulses.empty()) {
        throw std::domain_error("Guided approach requires duration-independent normal force");
    }
    const auto ratioAt = [&](double rate) {
        // Trapezoidal velocity integration in the boundary's moving frame.
        const auto relativeMean = (start.velocity + rate) / 2 - boundaryVelocity;
        return distance / (relativeMean * predicted);
    };
    const auto ratio = integrateApproachTraction(phase, axialMass, start.velocity, ratioAt,
                                                  remainingUpdates - phase.iterations);
    remainingUpdates -= phase.iterations;
    const double duration = ratio * predicted;
    const double x = start.coordinate + duration * (start.velocity + phase.jointVelocity) / 2;
    if (!(duration > 0 && start.time + duration <= endTime && remainingUpdates >= 0) ||
        btFabs(x - boundaryAtStart - duration * boundaryVelocity) > 1e-12) {
        throw std::domain_error("Distributed traction approach failed closure");
    }
    return {{start.time + duration, x, phase.jointVelocity}, std::move(phase), midpointCoordinate, midpointTime};
}
} // namespace material_surface
