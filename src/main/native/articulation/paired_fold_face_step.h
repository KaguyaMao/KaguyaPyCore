#pragma once

#include "paired_fold_face_geometry.h"

#include <variant>

namespace material_surface {

// Solve an isolated material face/edge contact and its possible release
// at a shared crease. Only a certified full step reaches the live world.
class PairedFoldFaceStep {
public:
    using Geometry = PairedFoldFaceGeometry;
    using State = Geometry::State;
    using Result = MovingFoldPairStep::Result;

    struct ContactPatch {
        size_t firstLoad;
        std::vector<Geometry::Witness> witnesses;
    };

    struct Trial {
        Result step;
        std::vector<ContactPatch> patches;
        std::vector<btVector3> normals;
        btScalar impactLoss = 0;
    };

    static std::optional<Trial> solve(std::array<PrismaticFoldMotion, 2>& motion, const State& initial,
            const Geometry::Bindings& carriers, const Geometry::Hulls& hulls, const btVector3& origin,
            const btVector3& lateral, btScalar seconds) {
        auto geometry = Geometry::create(motion, carriers, hulls, origin, lateral, initial, seconds);
        if (!geometry) {
            return std::nullopt;
        }
        PairedFoldFaceStep step(motion, initial, origin, std::move(*geometry));
        return step.advance(seconds);
    }

private:
    using Sample = Geometry::Sample;
    using Feature = Geometry::Feature;
    using FaceDomain = Geometry::FaceDomain;
    using FlightBoundary = Geometry::FlightBoundary;
    using Axial = std::array<btScalar, 2>;

    static constexpr btScalar speedRoundoff = 1e-11; // m/s
    static constexpr btScalar energyRoundoff = 1e-9; // J
    static constexpr int maxPanels = 256;

    struct Collision {
        State state;
        Sample contact;
        btScalar time;
    };

    struct Impact {
        Feature feature;
        Collision collision;
    };

    // A certified free flight either reaches the end of the step or hits
    // the next feature. Both results depend only on the release state.
    using Flight = std::variant<State, Impact>;

    enum class PressureEnd { SharedEnd, OppositeImpact };

    struct PressureEvent {
        Trial trial;
        btScalar time;
        std::optional<Impact> impact;
        std::optional<btScalar> largestDyadicPanel;

        bool reusableAt(btScalar maxStep) const {
            // In the same power-of-two grid, a smaller cap above all
            // accepted panels only removes attempts that already failed.
            return largestDyadicPanel && *largestDyadicPanel <= maxStep;
        }
    };

    struct LoadedState {
        State state;
        Sample contact;
        btScalar force;
        btScalar drive;
        Axial acceleration;
    };

    struct AxialState {
        Axial position;
        Axial velocity;
    };

    enum class PanelResult { Accepted, Uncertified, UnsupportedStage };

    std::array<PrismaticFoldMotion, 2>& motion;
    const State& initial;
    const btVector3 origin;
    Geometry geometry;
    const std::array<std::array<btScalar, 2>, 2> mobility;

    PairedFoldFaceStep(std::array<PrismaticFoldMotion, 2>& motion, const State& initial, const btVector3& origin,
            Geometry geometry)
        : motion(motion), initial(initial), origin(origin), geometry(std::move(geometry)),
          mobility(this->geometry.inverseMass()) {}

    State free(const State& start, btScalar seconds) const {
        return {motion[0].freePath(start[0], seconds), motion[1].freePath(start[1], seconds)};
    }

    template<class Coordinates>
    static btScalar project(const Sample& contact, const Coordinates& first, const Coordinates& second) {
        const std::array vectors{&first, &second};
        btScalar result = 0;
        for (size_t owner = 0; owner < vectors.size(); ++owner) {
            result += std::inner_product(contact.rows[owner].begin(), contact.rows[owner].end(),
                    vectors[owner]->begin(), btScalar(0));
        }
        return result;
    }

    static btScalar normalSpeed(const Sample& contact, const State& state) {
        return project(contact, state[0].velocity, state[1].velocity);
    }

    btScalar normalMobility(const Sample& contact) const {
        btScalar result = 0;
        for (size_t owner = 0; owner < mobility.size(); ++owner) {
            for (size_t coordinate = 0; coordinate < mobility[owner].size(); ++coordinate) {
                const auto row = contact.rows[owner][coordinate];
                result += row * row * mobility[owner][coordinate];
            }
        }
        return result;
    }

    std::optional<Collision> firstImpact(Feature feature, const State& start, const State& end, btScalar seconds,
            bool afterRelease) {
        const auto gap = geometry.guideConstraint(feature, start).gap;
        if (gap < -contactPlaneRoundoff) {
            return std::nullopt;
        }
        if (btFabs(gap) <= contactPlaneRoundoff) {
            geometry.pose(start);
            const auto contact = geometry.sample(feature);
            if (!afterRelease && contact && btFabs(normalSpeed(*contact, start)) <= speedRoundoff) {
                return Collision{start, *contact, 0};
            }
            if (!afterRelease || !geometry.opensAt(feature.face, feature.corner, start, speedRoundoff)) {
                return std::nullopt;
            }
        }
        if (geometry.guideConstraint(feature, end).gap > 0) {
            return std::nullopt;
        }

        btScalar low = 0;
        btScalar high = seconds;
        for (unsigned split = 0; split < std::numeric_limits<btScalar>::digits; ++split) {
            const auto middle = low + (high - low) / 2;
            // Bracketing needs the signed gap of these two features. The
            // full hull and relative speed are checked at the refined time.
            if (geometry.guideConstraint(feature, free(start, middle)).gap > 0) {
                low = middle;
            } else {
                high = middle;
            }
        }
        auto at = free(start, high);
        geometry.pose(at);
        auto sample = geometry.sample(feature);
        if (!sample || btFabs(sample->gap) > contactPlaneRoundoff || normalSpeed(*sample, at) >= 0) {
            return std::nullopt;
        }
        int budget = maxPanels;
        if (!provesSeparation(feature.face, start, 0, high, FlightBoundary::Impact, budget, afterRelease)) {
            return std::nullopt;
        }
        return Collision{std::move(at), std::move(*sample), high};
    }

    std::optional<LoadedState> supported(Feature feature, const State& impact,
            const Axial& position, const Axial& velocity, btScalar elapsed, FaceDomain domain) {
        auto state = free(impact, elapsed);
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            state[owner].position[1] = position[owner];
            state[owner].velocity[1] = velocity[owner];
        }
        const auto [guide, gap] = geometry.guideConstraint(feature, state);
        const auto guideResponse = guide[0] * guide[0] * mobility[0][0] + guide[1] * guide[1] * mobility[1][0];
        if (!(guideResponse > 0)) {
            return std::nullopt;
        }
        // The two guide translations enter the signed plane gap affinely.
        // Eliminate their relative translation and retain the free centre
        // of mass mode. The remaining two axial coordinates stay independent.
        Axial share;
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            share[owner] = guide[owner] * mobility[owner][0] / guideResponse;
            state[owner].position[0] -= share[owner] * gap;
        }
        geometry.pose(state);
        auto contact = geometry.sample(feature, domain);
        if (!contact || btFabs(contact->gap) > contactPlaneRoundoff) {
            return std::nullopt;
        }
        const auto relativeSpeed = normalSpeed(*contact, state);
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            state[owner].velocity[0] -= share[owner] * relativeSpeed;
        }
        // Correcting guide velocity leaves the pose and witness Jacobian
        // fixed. Evaluate the Hessian term at the corrected velocity.
        const auto& a = motion[0].gravityAndForceAcceleration();
        const auto& b = motion[1].gravityAndForceAcceleration();
        const auto drive = -(project(*contact, a, b) + geometry.gapCurvature(feature, state, *contact));
        const auto force = drive / normalMobility(*contact);
        if (!(force > 0) || !std::isfinite(force)) {
            return std::nullopt;
        }
        const Axial acceleration{a[1] + mobility[0][1] * contact->rows[0][1] * force,
                                 b[1] + mobility[1][1] * contact->rows[1][1] * force};
        return LoadedState{std::move(state), std::move(*contact), force, drive, acceleration};
    }

    void accumulate(Trial& trial, Feature feature, const State& state, const Sample& contact, btScalar impulse,
            btScalar closingSpeed) const {
        if (impulse == 0) {
            return;
        }
        for (size_t owner = 0; owner < mobility.size(); ++owner) {
            for (size_t coordinate = 0; coordinate < mobility[owner].size(); ++coordinate) {
                trial.step.impulse[owner][coordinate] += impulse * contact.rows[owner][coordinate];
            }
        }
        std::array<btVector3, 2> points;
        const auto faceOwner = feature.face.chart.owner;
        points[faceOwner] = origin + contact.facePoint;
        points[1 - faceOwner] = origin + contact.edgePoint;
        trial.step.loads.push_back({state, points, impulse, closingSpeed});
        trial.normals.push_back(faceOwner == 1 ? contact.normal : -contact.normal);
    }

    bool provesPressurePanel(Feature feature, const LoadedState& at, btScalar duration, FaceDomain domain,
            bool receivingFace) const {
        const auto certifies = [&](const std::optional<Geometry::PressureBounds>& limits) {
            return limits && at.drive > limits->driveRate * duration + contactPlaneRoundoff &&
                    geometry.provesSupportGeometry(feature, at.state, *limits, duration, domain);
        };
        if (certifies(geometry.pressureBounds(feature))) {
            return true;
        }
        // The remainder after an impact starts with a new velocity. Its
        // short panels can use a bound based on that panel's initial state.
        return receivingFace && certifies(geometry.pressureBounds(feature, at.state, duration));
    }

    PanelResult integratePanel(Trial& result, Feature feature, const State& impact, AxialState& axial,
            btScalar time, btScalar h, FaceDomain domain, const LoadedState& firstStage,
            bool receivingFace = false) {
        if (!provesPressurePanel(feature, firstStage, h, domain, receivingFace)) {
            return PanelResult::Uncertified;
        }
        constexpr std::array<btScalar, 4> abscissae{0, .5, .5, 1};
        constexpr std::array<btScalar, 4> weights{1. / 6, 1. / 3, 1. / 3, 1. / 6};
        auto stageAxial = axial;
        Axial travel{};
        Axial velocityChange{};
        std::array<std::optional<LoadedState>, weights.size() - 1> laterStages;
        for (size_t stage = 0; stage < weights.size(); ++stage) {
            const auto* at = &firstStage;
            if (stage != 0) {
                auto& sample = laterStages[stage - 1];
                sample = supported(feature, impact, stageAxial.position, stageAxial.velocity,
                        time + h * abscissae[stage], domain);
                if (!sample) {
                    return PanelResult::UnsupportedStage;
                }
                at = &*sample;
            }
            const auto slopeStep = stage + 1 < weights.size() ? h * abscissae[stage + 1] : 0;
            for (size_t owner = 0; owner < motion.size(); ++owner) {
                travel[owner] += h * weights[stage] * stageAxial.velocity[owner];
                velocityChange[owner] += h * weights[stage] * at->acceleration[owner];
                stageAxial.position[owner] = axial.position[owner] + slopeStep * stageAxial.velocity[owner];
                stageAxial.velocity[owner] = axial.velocity[owner] + slopeStep * at->acceleration[owner];
            }
        }
        for (size_t stage = 0; stage < weights.size(); ++stage) {
            const auto& at = stage == 0 ? firstStage : *laterStages[stage - 1];
            accumulate(result, feature, at.state, at.contact, h * weights[stage] * at.force, 0);
        }
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            axial.position[owner] += travel[owner];
            axial.velocity[owner] += velocityChange[owner];
        }
        return PanelResult::Accepted;
    }

    std::optional<Trial> integrate(const Trial& start, Feature feature, const State& impact, btScalar duration,
            int panels, FaceDomain domain = FaceDomain::Interior) {
        auto result = start;
        AxialState axial{{impact[0].position[1], impact[1].position[1]},
                         {impact[0].velocity[1], impact[1].velocity[1]}};
        const auto h = duration / panels;
        for (int panel = 0; panel < panels; ++panel) {
            const auto time = panel * h;
            const auto firstStage = supported(feature, impact, axial.position, axial.velocity, time, domain);
            if (!firstStage ||
                integratePanel(result, feature, impact, axial, time, h, domain, *firstStage,
                        domain == FaceDomain::Closed) != PanelResult::Accepted) {
                return std::nullopt;
            }
        }
        const auto end = supported(feature, impact, axial.position, axial.velocity, duration, domain);
        if (!end) {
            return std::nullopt;
        }
        result.step.end = end->state;
        return result;
    }

    bool auditSupportedEnd(const Trial& result, Feature feature) {
        geometry.pose(result.step.end);
        const auto contact = geometry.sample(feature);
        return contact && btFabs(contact->gap) <= contactPlaneRoundoff &&
                btFabs(normalSpeed(*contact, result.step.end)) <= speedRoundoff;
    }

    bool audit(const Trial& result, btScalar seconds) const {
        auto residual = result.impactLoss;
        const auto freeEnd = free(initial, seconds);
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            const auto& end = result.step.end[owner];
            for (size_t coordinate = 0; coordinate < mobility[owner].size(); ++coordinate) {
                if (btFabs(end.velocity[coordinate] - freeEnd[owner].velocity[coordinate] -
                        mobility[owner][coordinate] * result.step.impulse[owner][coordinate]) > speedRoundoff) {
                    return false;
                }
            }
            residual += motion[owner].kineticEnergy(end.velocity) -
                    motion[owner].kineticEnergy(initial[owner].velocity) -
                    motion[owner].externalWork(initial[owner], end);
        }
        return std::isfinite(residual) && btFabs(residual) <= energyRoundoff;
    }

    bool provesSeparation(Geometry::Face face, const State& origin, btScalar start, btScalar end,
            FlightBoundary boundary, int& budget, bool checkOpeningBoundary = false) {
        if (budget == 0) {
            return false;
        }
        --budget;
        const auto state = free(origin, boundary == FlightBoundary::Impact ? end : start);
        geometry.pose(state);
        const auto duration = end - start;
        if (geometry.provesOwnerHull(face, contactPlaneRoundoff, duration) &&
            geometry.clearsFlight(face, state, duration, boundary)) {
            return true;
        }
        if (checkOpeningBoundary) {
            const auto opening = free(origin, start);
            geometry.pose(opening);
            if (geometry.provesOwnerHull(face, contactPlaneRoundoff, duration) &&
                geometry.clearsFlight(face, opening, duration, FlightBoundary::Release)) {
                return true;
            }
        }
        const auto middle = start + duration / 2;
        return start < middle && middle < end &&
                provesSeparation(face, origin, start, middle, boundary, budget, checkOpeningBoundary) &&
                provesSeparation(face, origin, middle, end, boundary, budget, checkOpeningBoundary);
    }

    bool releases(Feature feature, const State& state, btScalar duration) {
        for (const auto& reciprocal : geometry.reciprocalFeatures(feature)) {
            geometry.pose(state);
            if (!geometry.opensAt(reciprocal.face, reciprocal.corner, state, speedRoundoff)) {
                continue;
            }
            int budget = maxPanels;
            if (provesSeparation(reciprocal.face, state, 0, duration, FlightBoundary::Release, budget)) {
                return true;
            }
        }
        return false;
    }

    std::optional<Impact> reciprocalImpact(Feature feature, const State& state, btScalar elapsed) {
        for (const auto& reciprocal : geometry.reciprocalFeatures(feature)) {
            if (btFabs(geometry.gap(reciprocal)) > contactPlaneRoundoff / 32) {
                continue;
            }
            auto sample = geometry.sample(reciprocal, FaceDomain::Closed);
            if (sample && normalSpeed(*sample, state) < -speedRoundoff) {
                return Impact{reciprocal, {state, std::move(*sample), elapsed}};
            }
        }
        return std::nullopt;
    }

    std::optional<PressureEvent> integrateToEvent(const Trial& start, Feature feature, const State& impact,
            btScalar duration, int panels, PressureEnd end) {
        auto result = start;
        AxialState axial{{impact[0].position[1], impact[1].position[1]},
                         {impact[0].velocity[1], impact[1].velocity[1]}};
        btScalar time = 0;
        const auto maxStep = duration / panels;
        auto step = maxStep;
        btScalar largestPanel = 0;
        bool dyadic = std::isnormal(maxStep);
        // Shorten blocked panels along the pressure trajectory. Resolve the
        // finite endpoint or the incoming face inside the plane roundoff
        // before integrating a new contact phase.
        std::optional<LoadedState> at;
        for (int panel = 0; panel < 4 * maxPanels && time < duration; ++panel) {
            if (!at) {
                at = supported(feature, impact, axial.position, axial.velocity, time, FaceDomain::Closed);
                if (!at) {
                    return std::nullopt;
                }
                if (end == PressureEnd::SharedEnd) {
                    if (btFabs(geometry.sharedEndMargin(feature)) <= contactPlaneRoundoff / 32) {
                        result.step.end = at->state;
                        return PressureEvent{std::move(result), time, std::nullopt,
                                dyadic ? std::optional{largestPanel} : std::nullopt};
                    }
                } else if (auto incoming = reciprocalImpact(feature, at->state, time)) {
                    return PressureEvent{std::move(result), time, std::move(incoming),
                            dyadic ? std::optional{largestPanel} : std::nullopt};
                }
            }
            // A step clipped to the remaining time can leave this grid.
            dyadic = dyadic && step <= duration - time && std::isnormal(step);
            step = btMin(step, duration - time);
            if (!(time + step > time)) {
                return std::nullopt;
            }
            // The bound on the first stage's geometric margins covers the
            // entire panel, including contact and pressure between stages.
            const auto outcome = integratePanel(result, feature, impact, axial, time, step, FaceDomain::Closed, *at);
            if (outcome == PanelResult::Accepted) {
                largestPanel = btMax(largestPanel, step);
                time += step;
                step = btMin(2 * step, maxStep);
                at.reset();
            } else {
                // A rejected later stage may leave the geometry at its
                // trial pose. Restore the cached start for the shorter panel.
                if (outcome == PanelResult::UnsupportedStage) {
                    geometry.pose(at->state);
                }
                step /= 2;
            }
        }
        return std::nullopt;
    }

    static bool converged(const State& earlier, const State& later) {
        for (size_t owner = 0; owner < earlier.size(); ++owner) {
            for (size_t coordinate = 0; coordinate < earlier[owner].position.size(); ++coordinate) {
                if (btFabs(earlier[owner].position[coordinate] - later[owner].position[coordinate]) >
                        contactPlaneRoundoff / 8 ||
                    btFabs(earlier[owner].velocity[coordinate] - later[owner].velocity[coordinate]) >
                        speedRoundoff / 8) {
                    return false;
                }
            }
        }
        return true;
    }

    void applyImpact(Trial& trial, Feature feature, Collision& collision) {
        auto& state = collision.state;
        const auto& contact = collision.contact;
        const auto closing = collision.time > 0 ? -normalSpeed(contact, state) : 0;
        const auto impulse = closing / normalMobility(contact);
        trial.patches.push_back({trial.step.loads.size(), geometry.witnesses(feature)});
        accumulate(trial, feature, state, contact, impulse, closing);
        for (size_t owner = 0; owner < mobility.size(); ++owner) {
            for (size_t coordinate = 0; coordinate < mobility[owner].size(); ++coordinate) {
                state[owner].velocity[coordinate] += mobility[owner][coordinate] * contact.rows[owner][coordinate] * impulse;
            }
        }
        trial.impactLoss += closing * impulse / 2;
    }

    std::optional<Flight> resolveFlight(Feature contact, const State& state, btScalar remaining) {
        if (releases(contact, state, remaining)) {
            return free(state, remaining);
        }
        auto impact = findImpact(state, remaining, true);
        if (!impact) {
            return std::nullopt;
        }
        return std::move(*impact);
    }

    std::optional<Trial> completeFlight(const Flight& flight, Trial trial, btScalar remaining, int panels,
            std::optional<PressureEvent>& handoff) {
        if (const auto* end = std::get_if<State>(&flight)) {
            trial.step.end = *end;
            return trial;
        }
        auto impact = std::get<Impact>(flight);
        applyImpact(trial, impact.feature, impact.collision);
        const auto tail = remaining - impact.collision.time;
        auto supportedTail = integrate(trial, impact.feature, impact.collision.state, tail, panels);
        if (supportedTail && auditSupportedEnd(*supportedTail, impact.feature)) {
            return supportedTail;
        }
        if (!handoff || !handoff->reusableAt(tail / panels)) {
            handoff = integrateToEvent(trial, impact.feature, impact.collision.state, tail, panels,
                    PressureEnd::OppositeImpact);
        }
        if (!handoff || !handoff->impact) {
            return std::nullopt;
        }
        auto incoming = *handoff->impact;
        auto receivingTrial = handoff->trial;
        applyImpact(receivingTrial, incoming.feature, incoming.collision);
        geometry.pose(incoming.collision.state);
        if (!geometry.opensAt(impact.feature.face, impact.feature.corner, incoming.collision.state, speedRoundoff)) {
            return std::nullopt;
        }
        auto continued = integrate(receivingTrial, incoming.feature, incoming.collision.state, tail - handoff->time,
                panels, FaceDomain::Closed);
        if (continued && auditSupportedEnd(*continued, incoming.feature)) {
            return continued;
        }
        return std::nullopt;
    }

    std::optional<Trial> finish(Feature feature, Collision collision, btScalar seconds) {
        Trial start{};
        applyImpact(start, feature, collision);
        auto& state = collision.state;
        const auto remaining = seconds - collision.time;
        if (remaining == 0) {
            start.step.end = std::move(state);
            if (auditSupportedEnd(start, feature) && audit(start, seconds)) {
                return start;
            }
            return std::nullopt;
        }
        std::optional<Trial> coarse;
        for (int panels = 1; panels <= maxPanels; panels *= 2) {
            auto fine = integrate(start, feature, state, remaining, panels);
            if (coarse && fine && converged(coarse->step.end, fine->step.end) &&
                auditSupportedEnd(*fine, feature) && audit(*fine, seconds)) {
                return fine;
            }
            coarse = std::move(fine);
        }
        if (!geometry.atSharedCrease(feature.corner)) {
            return std::nullopt;
        }
        coarse.reset();
        std::optional<PressureEvent> departure;
        std::optional<Flight> flight;
        std::optional<PressureEvent> handoff;
        for (int panels = 1; panels <= maxPanels; panels *= 2) {
            if (!departure || !departure->reusableAt(remaining / panels)) {
                departure = integrateToEvent(start, feature, state, remaining, panels, PressureEnd::SharedEnd);
                flight = departure ? resolveFlight(feature, departure->trial.step.end, remaining - departure->time)
                                   : std::nullopt;
                handoff.reset();
            }
            auto fine = flight ? completeFlight(*flight, departure->trial, remaining - departure->time, panels, handoff)
                               : std::nullopt;
            if (coarse && fine && converged(coarse->step.end, fine->step.end) && audit(*fine, seconds)) {
                return fine;
            }
            coarse = std::move(fine);
        }
        return std::nullopt;
    }

    std::optional<Impact> findImpact(const State& start, btScalar seconds, bool afterRelease) {
        const auto end = free(start, seconds);
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            for (size_t span = 0; span < 2; ++span) {
                for (int side : {-1, 1}) {
                    const Geometry::Face face{{owner, span}, side};
                    for (const auto& corner : Geometry::corners(1 - owner)) {
                        const Feature candidate{face, corner};
                        auto impact = firstImpact(candidate, start, end, seconds, afterRelease);
                        if (impact) {
                            return Impact{candidate, std::move(*impact)};
                        }
                    }
                }
            }
        }
        return std::nullopt;
    }

    std::optional<Trial> advance(btScalar seconds) {
        auto impact = findImpact(initial, seconds, false);
        if (!impact) {
            return std::nullopt;
        }
        return finish(impact->feature, std::move(impact->collision), seconds);
    }
};

} // namespace material_surface
