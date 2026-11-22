#pragma once

#include "deforming_ridge_contact.h"
#include "material_impulse_history.h"
#include "prismatic_fold_system.h"
#include "prismatic_plane_clearance.h"

namespace material_surface {

// The detached solve integrates planar prismatic material motion and the
// pressure of terrain ridges on its two plates.
class DeformingRidgeStep {
    using JointVector = PrismaticFoldMotion::JointVector;
    using State = PrismaticFoldSystem::State;

public:
    struct Result {
        JointVector travel;
        JointVector impulse;
        std::vector<MaterialImpulse> witnesses;
        std::vector<const btCollisionObject*> supports;
        std::vector<PrismaticFoldSystem::Owner> owners;
        std::vector<std::vector<btScalar>> constraintImpulses;
        std::optional<PrismaticFoldSystem::FloatingTravel> floating;
        std::vector<PrismaticFoldSystem::RigidTravel> rigid;
    };

    static std::optional<Result> prepare(
            btMultiBodyDynamicsWorld& world, const FoldPhaseParticipants& participants, const btMultiBody& source,
            const std::vector<btMultiBodyLinkCollider*>& carriers, const std::vector<SpanHull*>& hulls,
            const std::vector<const btCollisionObject*>& terrain, btScalar seconds) {
        if (carriers.size() != 2 || !PrismaticFoldSystem::supports(participants, source)) {
            return std::nullopt;
        }
        if (world.getPairCache()->needsBroadphaseCollision(carriers[0]->getBroadphaseHandle(),
                                                           carriers[1]->getBroadphaseHandle()) &&
            carriers[0]->checkCollideWith(carriers[1]) && carriers[1]->checkCollideWith(carriers[0])) {
            return std::nullopt;
        }
        DeformingRidgeStep step(world, participants, source, carriers, hulls);
        return step.solve(terrain, seconds);
    }

private:
    struct Range {
        const btMultiBodyLinkCollider& plate;
        const btCollisionObject& ground;
        DeformingRidgeContact contact;
        btScalar friction;
    };

    struct Ground {
        const btCollisionObject& object;
        btDbvtAabbMm bounds;
        std::optional<ExtrudedSection> section;
        std::array<bool, 2> responds;
    };

    struct Ridge {
        size_t carrier;
        size_t ground;
        DeformingRidgeSample sample;
    };

    struct Derivative {
        JointVector acceleration;
        JointVector attachmentEfforts;
        btScalar workRate;
        std::optional<FloatingPrismaticState> floatingRate;
    };

    struct Load : Derivative {
        DeformingRidgeSample geometry;
        JointVector force;
        btScalar magnitude;
    };

    using SupportPair = std::array<Range, 2>;

    struct RidgeReaction {
        DeformingRidgeSample geometry;
        JointVector direction; // unit normal reaction with the sliding contribution
        JointVector response;
        btScalar slip;
        btScalar pressure;
    };

    struct PairedLoad : Derivative {
        std::array<RidgeReaction, 2> reactions;
    };

    PrismaticFoldSystem system;
    PrismaticFoldMotion& motion;
    JointVector externalAcceleration;
    JointVector attachmentEfforts;
    const std::vector<btMultiBodyLinkCollider*>& plates;
    const std::vector<SpanHull*>& hulls;
    std::vector<Ground> grounds;
    btMultiBodyDynamicsWorld& world;
    int budget;
    Result result;
    btScalar work = 0; // integrated contact work, J

    static constexpr btScalar velocityRoundoff = 1e-10; // m/s
    static constexpr btScalar installationRoundoff = 1e-8; // metres
    static constexpr btScalar workRoundoff = 1e-6; // joules

    DeformingRidgeStep(btMultiBodyDynamicsWorld& world, const FoldPhaseParticipants& participants,
                       const btMultiBody& source,
                       const std::vector<btMultiBodyLinkCollider*>& carriers, const std::vector<SpanHull*>& hulls)
        : system(world.getGravity(), participants, source), motion(system.primary()),
          externalAcceleration(system.externalAcceleration()),
          attachmentEfforts(system.numAttachmentRows()), plates(carriers), hulls(hulls), world(world),
          budget(world.getSolverInfo().m_numIterations),
          result{JointVector(system.numDofs()), JointVector(system.numDofs()), {}, {}, system.owners(), {}} {}

    void collectGrounds(const std::vector<const btCollisionObject*>& terrain, const btVector3& lateral) {
        grounds.reserve(terrain.size());
        const btVector3 zero(0, 0, 0);
        const btVector3 padding(gContactBreakingThreshold, gContactBreakingThreshold, gContactBreakingThreshold);
        for (const auto* ground : terrain) {
            std::array<bool, 2> responds{};
            for (size_t i = 0; i < plates.size(); ++i) {
                const auto* plate = plates[i];
                responds[i] = plate->checkCollideWith(ground) && ground->checkCollideWith(plate) &&
                        world.getPairCache()->needsBroadphaseCollision(
                                plates[i]->getBroadphaseHandle(),
                                const_cast<btBroadphaseProxy*>(ground->getBroadphaseHandle())) &&
                        world.getDispatcher()->needsResponse(plate, ground);
            }
            if (!responds[0] && !responds[1]) {
                continue;
            }
            btVector3 low, high;
            ground->getCollisionShape()->getAabb(ground->getWorldTransform(), low, high);
            auto bounds = btDbvtAabbMm::FromMM(low - padding, high + padding);
            grounds.push_back({*ground, bounds, ExtrudedSection::box(*ground, lateral, zero), responds});
        }
    }

    std::optional<Range> range(size_t plateIndex, size_t groundIndex) {
        const auto& plate = *plates[plateIndex];
        const auto& ground = grounds[groundIndex];
        const auto& object = ground.object;
        if (!ground.responds[plateIndex] || !ground.section || plate.hasAnisotropicFriction() ||
            object.hasAnisotropicFriction() || plate.getRestitution() * object.getRestitution() != 0) {
            return std::nullopt;
        }
        return Range{plate, object, DeformingRidgeContact(plate, *hulls[plateIndex], object, motion.posedTree()),
                     btClamped(plate.getFriction() * object.getFriction(), btScalar(0), btScalar(10))};
    }

    static btScalar product(const JointVector& a, const JointVector& b) {
        return std::inner_product(a.begin(), a.end(), b.begin(), btScalar(0));
    }

    static void accumulateVector(JointVector& into, const JointVector& source, btScalar weight) {
        for (size_t i = 0; i < into.size(); ++i) {
            into[i] += source[i] * weight;
        }
    }

    std::optional<DeformingRidgeSample> contact(const Range& patch, const State& state) {
        auto geometry = patch.contact.sample(motion, state.velocity);
        if (geometry) {
            geometry->normalRow.resize(system.numDofs());
            geometry->tangentRow.resize(system.numDofs());
        }
        return geometry;
    }

    std::optional<DeformingRidgeSample> sample(const Range& patch, const State& state) {
        if (budget <= 0) {
            return std::nullopt;
        }
        --budget;
        motion.pose(state);
        return contact(patch, state);
    }

    std::optional<Load> pressure(const Range& patch, const State& state, DeformingRidgeSample geometry,
                                 bool evaluateExtension = false) {
        if (!evaluateExtension && (geometry.coordinate.fraction < 0 || geometry.coordinate.fraction > 1)) {
            return std::nullopt;
        }
        const auto slip = product(geometry.tangentRow, state.velocity);
        if (btFabs(slip) <= velocityRoundoff) {
            return std::nullopt;
        }
        const auto friction = std::copysign(patch.friction, slip);
        auto force = geometry.normalRow;
        for (size_t i = 0; i < force.size(); ++i) {
            force[i] -= friction * geometry.tangentRow[i];
        }
        auto acceleration = system.acceleration(force);
        auto attached = system.forces(state);
        auto freeAcceleration = system.acceleration(attached.load);
        accumulateVector(freeAcceleration, externalAcceleration, 1);
        const auto inverseMass = product(geometry.normalRow, acceleration);
        if (!(inverseMass > 0)) {
            return std::nullopt;
        }
        const auto reaction = -(geometry.curvature + product(geometry.normalRow, freeAcceleration)) / inverseMass;
        if (!(reaction > 0) || !std::isfinite(reaction)) {
            return std::nullopt;
        }
        for (size_t i = 0; i < force.size(); ++i) {
            force[i] *= reaction;
            acceleration[i] = freeAcceleration[i] + acceleration[i] * reaction;
        }
        return Load{{std::move(acceleration), std::move(attached.efforts),
                     attached.power - friction * slip * reaction, std::move(attached.floatingRate)},
                    std::move(geometry), std::move(force), reaction};
    }

    std::optional<Load> pressure(const Range& patch, const State& state, bool evaluateExtension = false) {
        auto geometry = sample(patch, state);
        return geometry ? pressure(patch, state, std::move(*geometry), evaluateExtension) : std::nullopt;
    }

    std::optional<PairedLoad> pairedPressure(const SupportPair& supports, const State& state,
                                            std::array<DeformingRidgeSample, 2> geometry) {
        std::array<RidgeReaction, 2> reactions;
        auto derivative = freeDerivative(state);
        std::array<btScalar, 2> target;
        for (size_t i = 0; i < supports.size(); ++i) {
            auto& contact = geometry[i];
            if (!(contact.coordinate.fraction > 0 && contact.coordinate.fraction < 1)) {
                return std::nullopt;
            }
            const auto slip = product(contact.tangentRow, state.velocity);
            if (btFabs(slip) <= velocityRoundoff) {
                return std::nullopt;
            }
            const auto friction = std::copysign(supports[i].friction, slip);
            auto direction = contact.normalRow;
            accumulateVector(direction, contact.tangentRow, -friction);
            auto response = system.acceleration(direction);
            target[i] = -contact.curvature - product(contact.normalRow, derivative.acceleration);
            reactions[i] = {std::move(contact), std::move(direction), std::move(response), slip, 0};
        }
        const auto& firstNormal = reactions[0].geometry.normalRow;
        const auto& secondNormal = reactions[1].geometry.normalRow;
        const auto firstDiagonal = product(firstNormal, reactions[0].response);
        const auto secondDiagonal = product(secondNormal, reactions[1].response);
        const auto firstCross = product(firstNormal, reactions[1].response);
        const auto secondCross = product(secondNormal, reactions[0].response);
        const auto determinant = firstDiagonal * secondDiagonal - firstCross * secondCross;
        const auto roundoff = 64 * std::numeric_limits<btScalar>::epsilon();
        // The shared normal acceleration vanishes at both ridges. The
        // sliding response along each column includes its Coulomb friction.
        if (!(firstDiagonal > 0 && secondDiagonal > 0 &&
              determinant > roundoff * firstDiagonal * secondDiagonal)) {
            return std::nullopt;
        }
        reactions[0].pressure = (secondDiagonal * target[0] - firstCross * target[1]) / determinant;
        reactions[1].pressure = (firstDiagonal * target[1] - secondCross * target[0]) / determinant;
        for (size_t i = 0; i < supports.size(); ++i) {
            const auto pressure = reactions[i].pressure;
            if (!std::isfinite(pressure)) {
                return std::nullopt;
            }
            accumulateVector(derivative.acceleration, reactions[i].response, pressure);
            derivative.workRate -= supports[i].friction * btFabs(reactions[i].slip) * pressure;
        }
        return PairedLoad{std::move(derivative), std::move(reactions)};
    }

    std::optional<PairedLoad> pairedPressure(const SupportPair& supports, const State& state) {
        if (budget <= 0) {
            return std::nullopt;
        }
        --budget;
        motion.pose(state);
        auto first = contact(supports[0], state);
        auto second = contact(supports[1], state);
        return first && second ? pairedPressure(supports, state, {std::move(*first), std::move(*second)}) :
                                std::nullopt;
    }

    static State advance(const State& from, const State& sample, const Derivative& rate, btScalar time) {
        auto state = from;
        for (size_t i = 0; i < state.position.size(); ++i) {
            state.position[i] += time * sample.velocity[i];
            state.velocity[i] += time * rate.acceleration[i];
        }
        if (state.floating) {
            state.floating->addScaled(*rate.floatingRate, time);
        }
        return state;
    }

    static State constantAcceleration(const State& state, const Derivative& rate, btScalar seconds) {
        auto end = advance(state, state, rate, seconds);
        for (size_t i = 0; i < end.position.size(); ++i) {
            end.position[i] += seconds * seconds * rate.acceleration[i] / 2;
        }
        return end;
    }

    template<class Rate>
    struct Stage {
        State state;
        Rate load;
        btScalar weight;
    };

    template<class Rate>
    struct Interval {
        State end;
        std::vector<Stage<Rate>> stages;
        btScalar duration;
    };

    template<size_t Count>
    using RungeKuttaTable = std::array<std::array<double, Count>, Count + 1>;

    // The third-order Bogacki–Shampine formula samples strictly before
    // departure. Its unused embedded endpoint evaluation is omitted.
    static constexpr RungeKuttaTable<3> beforeDeparture{{
        {},
        {1. / 2},
        {0, 3. / 4},
        {2. / 9, 1. / 3, 4. / 9}
    }};

    static constexpr RungeKuttaTable<4> classicRungeKutta{{
        {},
        {1. / 2},
        {0, 1. / 2},
        {0, 0, 1},
        {1. / 6, 1. / 3, 1. / 3, 1. / 6}
    }};

    // Fifth-order Cash–Karp. Nonnegative quadrature weights also keep
    // each recorded pressure sample a nonnegative physical impulse.
    static constexpr RungeKuttaTable<6> cashKarp{{
        {},
        {1. / 5},
        {3. / 40, 9. / 40},
        {3. / 10, -9. / 10, 6. / 5},
        {-11. / 54, 5. / 2, -70. / 27, 35. / 27},
        {1631. / 55296, 175. / 512, 575. / 13824, 44275. / 110592, 253. / 4096},
        {37. / 378, 0, 250. / 621, 125. / 594, 0, 512. / 1771}
    }};

    // Abscissae of the Cash–Karp stages with nonzero output weights.
    static constexpr std::array<size_t, 4> cashKarpQuadrature{0, 2, 3, 5};
    static constexpr std::array<btScalar, 4> cashKarpNodes{0, 3. / 10, 3. / 5, 7. / 8};

    struct PressureRoot {
        btScalar fraction;
        btScalar slope; // newtons per second at the interpolated root
    };

    static std::optional<PressureRoot> locatePressureLoss(const Interval<PairedLoad>& interval,
                                                           const PairedLoad& end, size_t departing) {
        const auto at = [&](size_t stage) { return interval.stages[stage].load.reactions[departing].pressure; };
        const auto early = at(cashKarpQuadrature[2]);
        const auto before = at(cashKarpQuadrature[3]);
        const auto after = end.reactions[departing].pressure;
        // Fit the last three force samples. Restrict the zero to the
        // bracket after the last stage that can contribute an impulse.
        if (!(early > before && before > 0 && after <= 0)) {
            return std::nullopt;
        }
        const auto start = cashKarpNodes[3];
        const auto width = 1 - start;
        const auto earlier = (cashKarpNodes[2] - start) / width;
        const auto leftSlope = (early - before) / earlier;
        const auto rightSlope = after - before;
        const auto quadratic = (rightSlope - leftSlope) / (1 - earlier);
        const auto linear = rightSlope - quadratic;
        if (!(linear < 0 && linear + 2 * quadratic < 0)) {
            return std::nullopt;
        }
        const auto discriminant = linear * linear - 4 * quadratic * before;
        const auto root = 2 * before / (btSqrt(discriminant) - linear);
        if (!(root > 0 && root <= 1)) {
            return std::nullopt;
        }
        return PressureRoot{start + width * root, (linear + 2 * quadratic * root) / (width * interval.duration)};
    }

    static bool shortenPairedInterval(Interval<PairedLoad>& interval, const State& start, btScalar fraction) {
        // Subtract the integral over [fraction, 1] of the cubic through
        // the four weighted stage rates. Two Gauss points integrate it
        // exactly. The adjusted weights must still yield positive impulses.
        const auto removed = (1 - fraction) / 2;
        const auto center = 1 - removed;
        const auto spacing = removed / btSqrt(btScalar(3));
        const auto basis = [](size_t index, btScalar at) {
            btScalar value = 1;
            for (size_t j = 0; j < cashKarpNodes.size(); ++j) {
                if (j != index) {
                    value *= (at - cashKarpNodes[j]) / (cashKarpNodes[index] - cashKarpNodes[j]);
                }
            }
            return value;
        };
        interval.end = start;
        interval.duration *= fraction;
        for (size_t i = 0; i < cashKarpQuadrature.size(); ++i) {
            auto& stage = interval.stages[cashKarpQuadrature[i]];
            stage.weight -= removed * (basis(i, center - spacing) + basis(i, center + spacing));
            stage.weight /= fraction;
            if (!(stage.weight > 0)) {
                return false;
            }
            interval.end = advance(interval.end, stage.state, stage.load, interval.duration * stage.weight);
        }
        return true;
    }

    // Eighth-order solution of Fehlberg's RK7(8) pair (NASA TR R-287).
    // All output weights are nonnegative for the integrated contact impulses.
    static constexpr RungeKuttaTable<13> fehlberg{{
        {},
        {2. / 27},
        {1. / 36, 1. / 12},
        {1. / 24, 0, 1. / 8},
        {5. / 12, 0, -25. / 16, 25. / 16},
        {1. / 20, 0, 0, 1. / 4, 1. / 5},
        {-25. / 108, 0, 0, 125. / 108, -65. / 27, 125. / 54},
        {31. / 300, 0, 0, 0, 61. / 225, -2. / 9, 13. / 900},
        {2, 0, 0, -53. / 6, 704. / 45, -107. / 9, 67. / 90, 3},
        {-91. / 108, 0, 0, 23. / 108, -976. / 135, 311. / 54, -19. / 60, 17. / 6, -1. / 12},
        {2383. / 4100, 0, 0, -341. / 164, 4496. / 1025, -301. / 82,
         2133. / 4100, 45. / 82, 45. / 164, 18. / 41},
        {3. / 205, 0, 0, 0, 0, -6. / 41, -3. / 205, -3. / 41, 3. / 41, 6. / 41},
        {-1777. / 4100, 0, 0, -341. / 164, 4496. / 1025, -289. / 82,
         2193. / 4100, 51. / 82, 33. / 164, 12. / 41, 0, 1},
        {0, 0, 0, 0, 0, 34. / 105, 9. / 35, 9. / 35, 9. / 280, 9. / 280, 0, 41. / 840, 41. / 840}
    }};

    template<class Rate, size_t Count, class Evaluate>
    static std::optional<Interval<Rate>> integrate(const State& start, const Rate& first, btScalar seconds,
                                                    const RungeKuttaTable<Count>& table, Evaluate evaluate) {
        Interval<Rate> interval{start, {}, seconds};
        interval.stages.reserve(Count);
        interval.stages.push_back({start, first, table.back()[0]});
        for (size_t stage = 1; stage < Count; ++stage) {
            auto posture = start;
            for (size_t previous = 0; previous < stage; ++previous) {
                const auto coefficient = table[stage][previous];
                if (coefficient != 0) {
                    const auto& prior = interval.stages[previous];
                    posture = advance(posture, prior.state, prior.load, coefficient * seconds);
                }
            }
            auto load = evaluate(posture, table.back()[stage]);
            if (!load) {
                return std::nullopt;
            }
            interval.stages.push_back({std::move(posture), std::move(*load), table.back()[stage]});
        }
        for (const auto& stage : interval.stages) {
            if (stage.weight != 0) {
                interval.end = advance(interval.end, stage.state, stage.load, stage.weight * seconds);
            }
        }
        return interval;
    }

    template<size_t Count>
    std::optional<Interval<Load>> supported(const Range& patch, const State& start, const Load& first, btScalar seconds,
                                            const RungeKuttaTable<Count>& table, bool predictDeparture = false) {
        // A zero-weight stage can evaluate the extension of the plane to
        // predict departure. It contributes no installed impulse.
        return integrate(start, first, seconds, table, [&](const State& posture, double weight) {
            return pressure(patch, posture, predictDeparture && weight == 0);
        });
    }

    Derivative freeDerivative(const State& state) {
        auto attached = system.forces(state);
        auto acceleration = system.acceleration(attached.load);
        accumulateVector(acceleration, externalAcceleration, 1);
        return {std::move(acceleration), std::move(attached.efforts), attached.power, std::move(attached.floatingRate)};
    }

    bool record(const Range& patch, const DeformingRidgeSample& geometry, const JointVector& impulse,
                btScalar normalImpulse, btScalar slip, btScalar contactWork, btScalar closingSpeed = 0) {
        if (geometry.coordinate.fraction < -contactPlaneRoundoff ||
            geometry.coordinate.fraction > 1 + contactPlaneRoundoff) {
            return false;
        }
        for (size_t i = 0; i < impulse.size(); ++i) {
            result.impulse[i] += impulse[i];
        }
        auto coordinate = geometry.coordinate;
        coordinate.fraction = btClamped(coordinate.fraction, btScalar(0), btScalar(1));
        const auto friction = -std::copysign(patch.friction, slip) * normalImpulse;
        result.witnesses.push_back({patch.plate.m_link, coordinate, geometry.platePoint, geometry.ridgePoint,
                                    geometry.normal, normalImpulse * geometry.normal, friction * geometry.tangent,
                                    geometry.gap, patch.friction, &patch.ground, closingSpeed});
        work += contactWork;
        return true;
    }

    bool accumulate(const Range& patch, const Interval<Load>& interval) {
        const auto& first = interval.stages.front();
        const auto firstSlip = product(first.load.geometry.tangentRow, first.state.velocity);
        for (const auto& stage : interval.stages) {
            const auto& load = stage.load;
            const auto slip = product(load.geometry.tangentRow, stage.state.velocity);
            if (load.geometry.ridgePoint != first.load.geometry.ridgePoint || !(slip * firstSlip > 0)) {
                return false;
            }
            if (stage.weight == 0) {
                continue;
            }
            const auto weight = interval.duration * stage.weight;
            auto impulse = load.force;
            for (auto& term : impulse) {
                term *= weight;
            }
            accumulateVector(attachmentEfforts, load.attachmentEfforts, weight);
            if (!record(patch, load.geometry, impulse, weight * load.magnitude, slip, weight * load.workRate)) {
                return false;
            }
        }
        return true;
    }

    bool accumulate(const SupportPair& supports, const Interval<PairedLoad>& interval) {
        const auto& first = interval.stages.front().load;
        for (const auto& stage : interval.stages) {
            const auto weight = interval.duration * stage.weight;
            for (size_t i = 0; i < supports.size(); ++i) {
                const auto& current = stage.load.reactions[i];
                const auto& initial = first.reactions[i];
                if (current.geometry.ridgePoint != initial.geometry.ridgePoint || current.slip * initial.slip <= 0) {
                    return false;
                }
                if (weight != 0) {
                    if (!(current.pressure > 0)) {
                        return false;
                    }
                    const auto normalImpulse = weight * current.pressure;
                    JointVector impulse(current.direction.size());
                    accumulateVector(impulse, current.direction, normalImpulse);
                    if (!record(supports[i], current.geometry, impulse, normalImpulse, current.slip, 0)) {
                        return false;
                    }
                }
            }
            accumulateVector(attachmentEfforts, stage.load.attachmentEfforts, weight);
            work += weight * stage.load.workRate;
        }
        return true;
    }

    struct Departure {
        State end;
        btScalar duration;
    };

    std::optional<Departure> toOuterEdge(const Range& patch, const State& start, const Load& first, btScalar seconds) {
        const auto& geometry = first.geometry;
        if (!(geometry.outerDistance > 0 && geometry.outerRate < -velocityRoundoff)) {
            return std::nullopt;
        }
        motion.pose(start);
        const auto acceleration = -patch.contact.translatingOuterDerivative(motion, first.acceleration);
        const auto speed = -geometry.outerRate;
        const auto radicand = speed * speed + 2 * acceleration * geometry.outerDistance;
        if (!(radicand > 0)) {
            return std::nullopt;
        }
        // Predict the root with the initial acceleration, then close it
        // against the integrated motion at the actual moving end.
        auto duration = 2 * geometry.outerDistance / (speed + std::sqrt(radicand));
        if (system.hasFloatingOwner()) {
            return floatingDeparture(patch, start, first, duration, seconds);
        }
        if (system.hasAttachments()) {
            return attachedDeparture(patch, start, first, duration, seconds);
        }
        while (duration > 0 && duration < seconds) {
            auto interval = supported(patch, start, first, duration, beforeDeparture);
            if (!interval) {
                return std::nullopt;
            }
            const auto end = sample(patch, interval->end);
            if (!end || end->outerRate >= -velocityRoundoff || end->ridgePoint != geometry.ridgePoint) {
                return std::nullopt;
            }
            if (btFabs(end->outerDistance) <= contactPlaneRoundoff) {
                if (!accumulate(patch, *interval)) {
                    return std::nullopt;
                }
                return Departure{std::move(interval->end), duration};
            }
            duration -= end->outerDistance / end->outerRate;
        }
        return std::nullopt;
    }

    std::optional<Departure> floatingDeparture(const Range& patch, const State& start, const Load& first,
                                                btScalar predictedDuration, btScalar seconds) {
        if (!(predictedDuration > 0 && predictedDuration < seconds)) {
            return std::nullopt;
        }
        auto firstMidpoint = advance(start, start, first, predictedDuration / 2);
        auto second = pressure(patch, firstMidpoint);
        if (!second) {
            return std::nullopt;
        }
        auto secondMidpoint = advance(start, firstMidpoint, *second, predictedDuration / 2);
        auto third = pressure(patch, secondMidpoint);
        if (!third) {
            return std::nullopt;
        }

        // The outgoing span translates, so its actual edge margin is
        // affine along the last RK predictor. Bound that predictor by the
        // physical outer edge before evaluating a weighted contact load.
        const auto margin = first.geometry.outerDistance;
        const auto finalStageSpeed = -patch.contact.translatingOuterDerivative(motion, secondMidpoint.velocity);
        if (!(finalStageSpeed > velocityRoundoff)) {
            return std::nullopt;
        }
        const auto sampleTime = btMin(predictedDuration, std::nextafter(margin / finalStageSpeed, btScalar(0)));
        auto finalSample = advance(start, secondMidpoint, *third, sampleTime);
        auto fourth = pressure(patch, finalSample, true);
        if (!fourth) {
            return std::nullopt;
        }

        const auto& weights = classicRungeKutta.back();
        Interval<Load> interval{start, {{start, first, weights[0]},
                                       {std::move(firstMidpoint), std::move(*second), weights[1]},
                                       {std::move(secondMidpoint), std::move(*third), weights[2]},
                                       {std::move(finalSample), std::move(*fourth), weights[3]}}, 0};
        btScalar averageSpeed = 0;
        for (const auto& stage : interval.stages) {
            averageSpeed -= stage.weight * patch.contact.translatingOuterDerivative(motion, stage.state.velocity);
        }
        if (!(averageSpeed > velocityRoundoff)) {
            return std::nullopt;
        }
        interval.duration = margin / averageSpeed;
        if (!(interval.duration >= btMax(sampleTime, predictedDuration / 2) && interval.duration < seconds)) {
            return std::nullopt;
        }
        for (const auto& stage : interval.stages) {
            interval.end = advance(interval.end, stage.state, stage.load, interval.duration * stage.weight);
        }
        const auto closed = sample(patch, interval.end);
        if (!closed || btFabs(closed->outerDistance) > contactPlaneRoundoff ||
            closed->ridgePoint != first.geometry.ridgePoint || !accumulate(patch, interval)) {
            return std::nullopt;
        }
        return Departure{std::move(interval.end), interval.duration};
    }

    std::optional<Departure> attachedDeparture(const Range& patch, const State& start, const Load& first,
                                                btScalar duration, btScalar seconds) {
        if (!(duration > 0 && duration < seconds)) {
            return std::nullopt;
        }
        auto interval = supported(patch, start, first, duration, cashKarp, true);
        if (!interval) {
            return std::nullopt;
        }
        auto end = sample(patch, interval->end);
        if (!end || end->ridgePoint != first.geometry.ridgePoint || !(end->outerRate < -velocityRoundoff)) {
            return std::nullopt;
        }
        if (btFabs(end->outerDistance) <= contactPlaneRoundoff) {
            return accumulate(patch, *interval) ? std::optional<Departure>(Departure{std::move(interval->end), duration})
                                                 : std::nullopt;
        }
        if (!(end->outerDistance > 0)) {
            return std::nullopt;
        }
        const auto load = pressure(patch, interval->end, *end);
        if (!load) {
            return std::nullopt;
        }
        const auto speed = -end->outerRate;
        const auto acceleration = -patch.contact.translatingOuterDerivative(motion, load->acceleration);
        const auto radicand = speed * speed + 2 * acceleration * end->outerDistance;
        if (!(radicand > 0)) {
            return std::nullopt;
        }
        const auto correction = 2 * end->outerDistance / (speed + std::sqrt(radicand));
        if (!(correction > 0 && duration + correction < seconds)) {
            return std::nullopt;
        }
        // Integrate the remaining approach with the force at the end of the
        // prediction. Its result still has to close and pass the work audit.
        auto final = constantAcceleration(interval->end, *load, correction);
        const auto closed = sample(patch, final);
        if (!closed || btFabs(closed->outerDistance) > contactPlaneRoundoff ||
            closed->ridgePoint != first.geometry.ridgePoint || !accumulate(patch, *interval) ||
            !accumulate(patch, Interval<Load>{final, {{interval->end, *load, 1}}, correction})) {
            return std::nullopt;
        }
        return Departure{std::move(final), duration + correction};
    }

    struct Arrival {
        State state;
        DeformingRidgeSample geometry;
        btScalar duration;
        JointVector flightEfforts;
        btScalar flightWork;
    };

    std::optional<Arrival> floatingImpact(const Range& patch, const State& start, btScalar seconds,
                                          const DeformingRidgeSample& initialGeometry, int supportEvaluations) {
        const auto first = freeDerivative(start);
        const auto normalRate = product(initialGeometry.normalRow, start.velocity);
        const auto normalAcceleration = initialGeometry.curvature +
                                        product(initialGeometry.normalRow, first.acceleration);
        const auto discriminant = normalRate * normalRate - 2 * normalAcceleration * initialGeometry.gap;
        if (!(discriminant >= 0)) {
            return std::nullopt;
        }
        const auto duration = 2 * initialGeometry.gap / (btSqrt(discriminant) - normalRate);
        if (!(duration > 0 && duration < seconds)) {
            return std::nullopt;
        }
        const auto evaluateFlight = [&](const State& state, double) {
            if (budget <= 0) {
                return std::optional<Derivative>{};
            }
            --budget;
            return std::optional<Derivative>{freeDerivative(state)};
        };
        // A flight also needs two endpoint geometry evaluations and the
        // impact. Reserve the remaining support interval before selecting
        // the highest-order flight formula that fits the shared budget.
        const auto available = budget - supportEvaluations - 3;
        constexpr int cashExtra = int(cashKarp.size()) - 2;
        constexpr int classicExtra = int(classicRungeKutta.size()) - 2;
        if (available < classicExtra) {
            return std::nullopt;
        }
        auto interval = available >= cashExtra ? integrate(start, first, duration, cashKarp, evaluateFlight)
                                               : integrate(start, first, duration, classicRungeKutta, evaluateFlight);
        if (!interval) {
            return std::nullopt;
        }
        auto predicted = sample(patch, interval->end);
        if (!predicted || predicted->ridgePoint != initialGeometry.ridgePoint) {
            if (std::getenv("FOLD_TRACE")) {
                std::fprintf(stderr, "floating ridge flight changed witness at %.12g s\n", duration);
            }
            return std::nullopt;
        }
        const auto last = freeDerivative(interval->end);
        const auto lastRate = product(predicted->normalRow, interval->end.velocity);
        const auto lastAcceleration = predicted->curvature + product(predicted->normalRow, last.acceleration);
        const auto remainingDiscriminant = lastRate * lastRate - 2 * lastAcceleration * predicted->gap;
        if (!(lastRate < -velocityRoundoff && remainingDiscriminant >= 0)) {
            return std::nullopt;
        }
        const auto correction = 2 * predicted->gap / (btSqrt(remainingDiscriminant) - lastRate);
        if (!(duration + correction > 0 && duration + correction < seconds)) {
            return std::nullopt;
        }
        auto crossing = constantAcceleration(interval->end, last, correction);
        auto geometry = sample(patch, crossing);
        if (std::getenv("FOLD_TRACE")) {
            std::fprintf(stderr, "floating ridge flight predicted=%.12g correction=%.12g gap=%.12g budget=%d\n",
                         duration, correction, geometry ? geometry->gap : BT_LARGE_FLOAT, budget);
        }
        if (!geometry || geometry->ridgePoint != initialGeometry.ridgePoint ||
            !(btFabs(geometry->gap) <= contactPlaneRoundoff) ||
            !(product(geometry->normalRow, crossing.velocity) < -velocityRoundoff)) {
            return std::nullopt;
        }
        JointVector efforts(attachmentEfforts.size());
        btScalar flightWork = 0;
        for (const auto& stage : interval->stages) {
            const auto weight = duration * stage.weight;
            accumulateVector(efforts, stage.load.attachmentEfforts, weight);
            flightWork += weight * stage.load.workRate;
        }
        accumulateVector(efforts, last.attachmentEfforts, correction);
        flightWork += correction * last.workRate;
        return Arrival{std::move(crossing), std::move(*geometry), duration + correction, std::move(efforts), flightWork};
    }

    std::optional<Arrival> toImpact(const Range& patch, const State& start, btScalar seconds,
                                    std::optional<DeformingRidgeSample> candidate, int supportEvaluations = 0) {
        if (!candidate || !(candidate->gap > 0)) {
            return std::nullopt;
        }
        if (system.hasFloatingOwner()) {
            return floatingImpact(patch, start, seconds, *candidate, supportEvaluations);
        }
        const auto ridge = candidate->ridgePoint;
        auto duration = btScalar(0);
        PrismaticFoldSystem::FreeInterval flight{start, JointVector(attachmentEfforts.size()), 0};
        const auto moveTo = [&](btScalar time) {
            auto free = system.freePath(start, time);
            if (!free) {
                return false;
            }
            flight = std::move(*free);
            candidate = sample(patch, flight.end);
            return candidate.has_value();
        };
        const auto initialRate = product(candidate->normalRow, start.velocity);
        if (initialRate >= -velocityRoundoff) {
            // A separated surface can approach under free acceleration,
            // including when its normal velocity initially points away.
            auto freeAcceleration = system.acceleration(system.forces(start).load);
            accumulateVector(freeAcceleration, externalAcceleration, 1);
            const auto acceleration = candidate->curvature + product(candidate->normalRow, freeAcceleration);
            if (!(acceleration < 0)) {
                return std::nullopt;
            }
            const auto root = std::sqrt(initialRate * initialRate - 2 * acceleration * candidate->gap);
            duration = (initialRate + root) / -acceleration;
            if (!(duration > 0 && duration < seconds)) {
                return std::nullopt;
            }
            if (!moveTo(duration)) {
                return std::nullopt;
            }
        }
        while (candidate && candidate->ridgePoint == ridge) {
            const auto rate = product(candidate->normalRow, flight.end.velocity);
            if (!(rate < -velocityRoundoff)) {
                return std::nullopt;
            }
            if (btFabs(candidate->gap) <= contactPlaneRoundoff && duration > 0) {
                return Arrival{std::move(flight.end), std::move(*candidate), duration,
                               std::move(flight.efforts), flight.work};
            }
            duration -= candidate->gap / rate;
            if (!(duration > 0 && duration < seconds)) {
                return std::nullopt;
            }
            if (!moveTo(duration)) {
                return std::nullopt;
            }
        }
        return std::nullopt;
    }

    bool impact(const Range& patch, Arrival& arrival) {
        if (budget <= 0) {
            return false;
        }
        --budget;
        auto& state = arrival.state;
        const auto& geometry = arrival.geometry;
        const auto slip = product(geometry.tangentRow, state.velocity);
        if (btFabs(slip) <= velocityRoundoff) {
            return false;
        }
        const auto fraction = std::copysign(patch.friction, slip);
        auto direction = geometry.normalRow;
        for (size_t i = 0; i < direction.size(); ++i) {
            direction[i] -= fraction * geometry.tangentRow[i];
        }
        const auto delta = system.acceleration(direction);
        const auto inverseMass = product(geometry.normalRow, delta);
        if (!(inverseMass > 0)) {
            return false;
        }
        const auto closingSpeed = -product(geometry.normalRow, state.velocity);
        const auto reaction = closingSpeed / inverseMass;
        auto midpoint = state.velocity;
        for (size_t i = 0; i < direction.size(); ++i) {
            direction[i] *= reaction;
            midpoint[i] += delta[i] * reaction / 2;
            state.velocity[i] += delta[i] * reaction;
        }
        accumulateVector(attachmentEfforts, arrival.flightEfforts, 1);
        work += arrival.flightWork;
        return reaction > 0 && product(geometry.tangentRow, state.velocity) * slip > 0 &&
               btFabs(product(geometry.normalRow, state.velocity)) <= velocityRoundoff &&
               record(patch, geometry, direction, reaction, slip, product(direction, midpoint), closingSpeed);
    }

    static bool matchesSupport(const Range* support, const btMultiBodyLinkCollider* plate,
                               const btCollisionObject& ground) {
        return support && &support->plate == plate && &support->ground == &ground;
    }

    bool validateGeometry(const State& state, const btVector3& lateral, const Range* active = nullptr,
                          const Range* otherActive = nullptr) {
        motion.pose(state);
        const btVector3 zero(0, 0, 0);
        for (size_t i = 0; i < plates.size(); ++i) {
            const auto& map = ContactCollider::installedMap(*plates[i]);
            if (map.collapsed(motion.posedTree())) {
                return false;
            }
            const auto frame = map.frame(motion.posedTree(), btTransform::getIdentity());
            const auto section = DeformingRidgeContact::section(
                    frame, hulls[i]->sectionHalfHeight(), hulls[i]->sectionHalfWidth());
            if (!section || frame.axis.distance(lateral) > contactAxisRoundoff) {
                return false;
            }
            auto bounds = btDbvtAabbMm::FromPoints(section->corners.data(), int(section->corners.size()));
            bounds.Expand(hulls[i]->sectionHalfWidth() * frame.axis.absolute());
            for (const auto& ground : grounds) {
                if (!ground.responds[i] || !Intersect(bounds, ground.bounds)) {
                    continue;
                }
                if (!ground.section) {
                    return false;
                }
                if (!section->sharesWidth(*ground.section)) {
                    continue;
                }
                const auto gap = TranslationContact(*section, *ground.section, lateral).gap(zero);
                const bool loadPair = matchesSupport(active, plates[i], ground.object) ||
                                      matchesSupport(otherActive, plates[i], ground.object);
                if (gap < -installationRoundoff) {
                    return false;
                }
                if (active && !loadPair && gap <= contactPlaneRoundoff) {
                    return false;
                }
            }
        }
        return true;
    }

    bool otherPairsRemainClear(const Range& active, const State& start, const State& end, btScalar seconds,
                               const Range* otherActive = nullptr) {
        motion.pose(start);
        const size_t count = start.position.size();
        std::array<JointVector, 3> controls{JointVector(count), JointVector(count), JointVector(count)};
        for (size_t i = 0; i < count; ++i) {
            const auto travel = end.position[i] - start.position[i];
            controls[0][i] = seconds * start.velocity[i] / 3;
            controls[1][i] = travel - seconds * end.velocity[i] / 3;
            controls[2][i] = travel;
        }
        for (size_t i = 0; i < plates.size(); ++i) {
            const auto& map = ContactCollider::installedMap(*plates[i]);
            if (map.collapsed(motion.posedTree())) {
                return false;
            }
            const auto frame = map.frame(motion.posedTree(), btTransform::getIdentity());
            const auto swept = DeformingRidgeContact::sweptBounds(map, frame, motion, controls,
                    hulls[i]->sectionHalfHeight(), hulls[i]->sectionHalfWidth());
            if (!swept) {
                return false;
            }
            for (const auto& ground : grounds) {
                if (!ground.responds[i] || matchesSupport(&active, plates[i], ground.object) ||
                    matchesSupport(otherActive, plates[i], ground.object)) {
                    continue;
                }
                if (Intersect(*swept, ground.bounds)) {
                    return false;
                }
            }
        }
        return true;
    }

    std::optional<Result> continueRidge(const Range& support, const State& initial, DeformingRidgeSample geometry,
                                        const btVector3& lateral, btScalar seconds) {
        auto current = initial;
        auto remaining = seconds;
        if (geometry.gap > contactPlaneRoundoff) {
            constexpr int supportEvaluations = int(fehlberg.size()) - 1;
            auto collision = toImpact(support, initial, seconds, std::move(geometry), supportEvaluations);
            if (!collision || !validateGeometry(collision->state, lateral, &support) ||
                !otherPairsRemainClear(support, initial, collision->state, collision->duration) ||
                !impact(support, *collision)) {
                return std::nullopt;
            }
            remaining -= collision->duration;
            current = std::move(collision->state);
        }

        // The coupled capture and spring forces need higher-order quadrature
        // for a full support interval. RK7(8) uses 13 force evaluations.
        const bool coupled = system.hasAttachments();
        const int intervals = coupled ? 1 : 2;
        const auto duration = remaining / intervals;
        for (int i = 0; i < intervals; ++i) {
            const auto first = pressure(support, current);
            if (!first) {
                return std::nullopt;
            }
            const auto interval = coupled ? supported(support, current, *first, duration, fehlberg)
                                          : supported(support, current, *first, duration, cashKarp);
            if (!interval || !validateGeometry(interval->end, lateral, &support) ||
                !otherPairsRemainClear(support, current, interval->end, duration) || !accumulate(support, *interval)) {
                return std::nullopt;
            }
            current = interval->end;
        }
        result.supports = {&support.ground};
        return finish(initial, current, seconds);
    }

    std::optional<Result> continuePairedRidges(const SupportPair& supports, const State& initial,
                                               const PairedLoad& first, const btVector3& lateral, btScalar seconds) {
        const auto interval = integrate(initial, first, seconds, fehlberg, [&](const State& state, btScalar) {
            return pairedPressure(supports, state);
        });
        if (!interval || !validateGeometry(interval->end, lateral, &supports[0], &supports[1]) ||
            !otherPairsRemainClear(supports[0], initial, interval->end, seconds, &supports[1])) {
            return std::nullopt;
        }
        const auto end = pairedPressure(supports, interval->end);
        if (!end) {
            return std::nullopt;
        }
        for (const auto& reaction : end->reactions) {
            if (!(reaction.pressure > 0) || btFabs(reaction.geometry.gap) > contactPlaneRoundoff ||
                btFabs(product(reaction.geometry.normalRow, interval->end.velocity)) > velocityRoundoff) {
                return std::nullopt;
            }
        }
        if (!accumulate(supports, *interval)) {
            return std::nullopt;
        }
        result.supports = {&supports[0].ground, &supports[1].ground};
        return finish(initial, interval->end, seconds);
    }

    std::optional<Load> openOneRidge(const SupportPair& supports, const PairedLoad& paired, size_t departing,
                                     const PressureRoot& root) {
        const auto surviving = 1 - departing;
        const auto& open = paired.reactions[departing];
        const auto& closed = paired.reactions[surviving];
        if (!(open.pressure <= 0 && root.slope < 0)) {
            return std::nullopt;
        }
        const auto diagonal = product(closed.geometry.normalRow, closed.response);
        const auto ratio = product(closed.geometry.normalRow, open.response) / diagonal;
        const auto redistributed = open.pressure * ratio;
        const auto pressure = closed.pressure + redistributed;
        if (!(pressure > 0)) {
            return std::nullopt;
        }
        // Use the local force slope to estimate the impulse between the
        // interpolated and re-evaluated pressure zeros. Audit its effect
        // on both contact responses before releasing the constraint.
        const auto timeError = open.pressure / root.slope;
        const auto impulseError = -open.pressure * timeError / 2;
        const auto slipWork = supports[departing].friction * btFabs(open.slip) +
                              btFabs(ratio) * supports[surviving].friction * btFabs(closed.slip);
        if (!(impulseError * slipWork <= workRoundoff)) {
            return std::nullopt;
        }
        for (size_t i = 0; i < open.response.size(); ++i) {
            const auto velocityError = impulseError * (open.response[i] - ratio * closed.response[i]);
            if (!(btFabs(velocityError) <= velocityRoundoff)) {
                return std::nullopt;
            }
        }
        Derivative derivative = paired;
        accumulateVector(derivative.acceleration, open.response, -open.pressure);
        accumulateVector(derivative.acceleration, closed.response, redistributed);
        derivative.workRate += supports[departing].friction * btFabs(open.slip) * open.pressure;
        derivative.workRate -= supports[surviving].friction * btFabs(closed.slip) * redistributed;
        JointVector force(closed.direction.size());
        accumulateVector(force, closed.direction, pressure);
        return Load{std::move(derivative), closed.geometry, std::move(force), pressure};
    }

    bool releasedRidgeSeparates(const Interval<Load>& first, const Interval<Load>& second,
                                const DeformingRidgeSample& departing) {
        // A translating span keeps its lower plane and the terrain's
        // supporting ridge direction fixed. Its entire hull clears the
        // terrain when this affine signed gap grows from the release pose.
        const auto& start = first.stages.front().state;
        const auto& row = departing.normalRow;
        const auto gapAt = [&](const State& state) {
            auto gap = departing.gap;
            for (size_t i = 0; i < row.size(); ++i) {
                gap += row[i] * (state.position[i] - start.position[i]);
            }
            return gap;
        };
        const auto initialGap = departing.gap;
        const auto initialSpeed = product(row, start.velocity);
        const auto initialAcceleration = product(row, first.stages.front().load.acceleration);
        const auto middleGap = gapAt(first.end);
        const auto middleSpeed = product(row, first.end.velocity);
        const auto middleAcceleration = product(row, second.stages.front().load.acceleration);
        const auto endGap = gapAt(second.end);
        const auto endSpeed = product(row, second.end.velocity);
        if (!(btFabs(initialGap) <= contactPlaneRoundoff && btFabs(initialSpeed) <= velocityRoundoff &&
              initialAcceleration >= 0 && middleGap > 0 && endGap > 0)) {
            return false;
        }
        // Bernstein coefficients of the quintic Hermite clearance near
        // lift-off, where the gap and normal speed both start at zero.
        const auto dt = first.duration;
        const std::array<btScalar, 4> firstControls{
            initialGap + dt * initialSpeed / 5,
            initialGap + 2 * dt * initialSpeed / 5 + dt * dt * initialAcceleration / 20,
            middleGap - 2 * dt * middleSpeed / 5 + dt * dt * middleAcceleration / 20,
            middleGap - dt * middleSpeed / 5
        };
        const auto clear = std::all_of(firstControls.begin(), firstControls.end(),
            [](btScalar gap) { return gap >= -contactPlaneRoundoff; });
        if (!clear || middleGap + second.duration * middleSpeed / 3 < 0 || endGap - second.duration * endSpeed / 3 < 0) {
            return false;
        }
        for (const auto* interval : {&first, &second}) {
            for (const auto& stage : interval->stages) {
                if (stage.weight > 0 && product(row, stage.load.acceleration) < 0) {
                    return false;
                }
            }
        }
        return true;
    }

    std::optional<Result> releasePairedRidge(const SupportPair& supports, const State& initial, const PairedLoad& first,
                                            size_t departing, btScalar predictedTime, const btVector3& lateral,
                                            btScalar seconds) {
        auto closed = integrate(initial, first, predictedTime, cashKarp, [&](const State& state, btScalar) {
            return pairedPressure(supports, state);
        });
        if (!closed) {
            return std::nullopt;
        }
        const auto predicted = pairedPressure(supports, closed->end);
        const auto root = predicted ? locatePressureLoss(*closed, *predicted, departing) : std::nullopt;
        if (!root || !shortenPairedInterval(*closed, initial, root->fraction) ||
            !validateGeometry(closed->end, lateral, &supports[0], &supports[1]) ||
            !otherPairsRemainClear(supports[0], initial, closed->end, closed->duration, &supports[1])) {
            return std::nullopt;
        }
        const auto released = pairedPressure(supports, closed->end);
        const auto remaining = released ? openOneRidge(supports, *released, departing, *root) : std::nullopt;
        if (!remaining) {
            return std::nullopt;
        }
        const auto& support = supports[1 - departing];
        const auto& open = supports[departing];
        const auto halfDuration = (seconds - closed->duration) / 2;
        const auto firstTail = supported(support, closed->end, *remaining, halfDuration, cashKarp);
        const auto middle = firstTail ? pressure(support, firstTail->end) : std::nullopt;
        const auto secondTail = middle ? supported(support, firstTail->end, *middle, halfDuration, cashKarp) : std::nullopt;
        if (!secondTail || !releasedRidgeSeparates(*firstTail, *secondTail, released->reactions[departing].geometry) ||
            !validateGeometry(firstTail->end, lateral, &support) ||
            !validateGeometry(secondTail->end, lateral, &support) ||
            !otherPairsRemainClear(support, closed->end, firstTail->end, halfDuration, &open) ||
            !otherPairsRemainClear(support, firstTail->end, secondTail->end, halfDuration, &open)) {
            return std::nullopt;
        }
        motion.pose(secondTail->end);
        const auto end = contact(support, secondTail->end);
        if (!end || end->ridgePoint != remaining->geometry.ridgePoint ||
            btFabs(end->gap) > installationRoundoff ||
            seconds * btFabs(product(end->normalRow, secondTail->end.velocity)) > installationRoundoff ||
            !accumulate(supports, *closed) || !accumulate(support, *firstTail) || !accumulate(support, *secondTail)) {
            return std::nullopt;
        }
        if (std::getenv("FOLD_TRACE")) {
            std::fprintf(stderr, "deforming ridge pressure loss=%.12g s residual=%.12g N\n",
                         closed->duration, released->reactions[departing].pressure);
        }
        result.supports = {&supports[0].ground, &supports[1].ground};
        return finish(initial, secondTail->end, seconds);
    }

    std::optional<Result> advancePairedRidges(const SupportPair& supports, const State& initial,
                                              std::array<DeformingRidgeSample, 2> contacts,
                                              const btVector3& lateral, btScalar seconds) {
        const auto first = pairedPressure(supports, initial, std::move(contacts));
        if (!first || !(first->reactions[0].pressure > 0 && first->reactions[1].pressure > 0)) {
            return std::nullopt;
        }
        const auto translating = std::find_if(supports.begin(), supports.end(), [](const Range& support) {
            return support.contact.movesAsOneSpan();
        });
        if (translating != supports.end()) {
            // Estimate the pressure slope on a short forward trajectory.
            // The integrated stages must independently bracket its zero.
            const auto probeTime = seconds / 4;
            const auto preview = pairedPressure(supports, constantAcceleration(initial, *first, probeTime));
            if (preview) {
                const auto departing = size_t(translating - supports.begin());
                const auto pressure = first->reactions[departing].pressure;
                const auto decrease = pressure - preview->reactions[departing].pressure;
                if (decrease > 0) {
                    const auto predictedTime = probeTime * pressure / decrease;
                    if (predictedTime < seconds) {
                        return releasePairedRidge(supports, initial, *first, departing, predictedTime, lateral, seconds);
                    }
                }
            }
        }
        return continuePairedRidges(supports, initial, *first, lateral, seconds);
    }

    // Rank multiple possible approaches with the local quadratic gap model.
    // Only the chosen event is integrated. The sweep must clear every other
    // responsive terrain pair before the trial can install.
    std::optional<Ridge> selectApproach(std::vector<Ridge>& approaches, const State& state, btScalar seconds) {
        if (approaches.empty()) {
            return std::nullopt;
        }
        if (approaches.size() == 1) {
            return std::move(approaches.front());
        }
        const auto free = freeDerivative(state);
        btScalar earliest = seconds;
        Ridge* next = nullptr;
        for (auto& approach : approaches) {
            const auto& geometry = approach.sample;
            const auto rate = product(geometry.normalRow, state.velocity);
            const auto acceleration = geometry.curvature + product(geometry.normalRow, free.acceleration);
            const auto discriminant = rate * rate - 2 * acceleration * geometry.gap;
            if (!(discriminant > 0)) {
                continue;
            }
            const auto denominator = btSqrt(discriminant) - rate;
            if (!(denominator > 0)) {
                continue;
            }
            const auto time = 2 * geometry.gap / denominator;
            if (time < earliest) {
                earliest = time;
                next = &approach;
            } else if (time == earliest) {
                next = nullptr;
            }
        }
        if (next) {
            return std::move(*next);
        }
        return std::nullopt;
    }

    bool lowerFacesClear(const Ridge& departing, const Ridge& arriving, const State& start, btScalar seconds) {
        motion.pose(start);
        for (const auto* ridge : {&departing, &arriving}) {
            const auto& map = ContactCollider::installedMap(*plates[ridge->carrier]);
            const auto frame = map.frame(motion.posedTree(), btTransform::getIdentity());
            if (!PrismaticPlaneClearance::clears(map, frame, *grounds[ridge->ground].section,
                    motion, start, externalAcceleration, seconds, hulls[ridge->carrier]->sectionHalfHeight())) {
                return false;
            }
        }
        return true;
    }

    std::optional<Result> liftOffAndImpact(const Ridge& departing, const Range& released,
                                            std::vector<Ridge>& approaches, const State& initial,
                                            const btVector3& lateral, btScalar seconds) {
        auto arriving = selectApproach(approaches, initial, seconds);
        if (!arriving || arriving->carrier == departing.carrier || arriving->ground == departing.ground) {
            return std::nullopt;
        }
        const auto incoming = range(arriving->carrier, arriving->ground);
        if (!incoming) {
            return std::nullopt;
        }
        auto collision = toImpact(*incoming, initial, seconds, arriving->sample);
        if (!collision || !validateGeometry(collision->state, lateral) ||
            !otherPairsRemainClear(released, initial, collision->state, collision->duration, &*incoming) ||
            !lowerFacesClear(departing, *arriving, initial, collision->duration) || !impact(*incoming, *collision)) {
            return std::nullopt;
        }
        // Re-evaluate the rotating plane at the post-impact velocity. A
        // nonnegative free clearance throughout the remainder permits zero
        // pressure even when the impact solved a zero normal speed.
        const auto remaining = seconds - collision->duration;
        const auto tail = system.freePath(collision->state, remaining);
        if (!tail || !validateGeometry(tail->end, lateral) ||
            !otherPairsRemainClear(released, collision->state, tail->end, remaining, &*incoming) ||
            !lowerFacesClear(departing, *arriving, collision->state, remaining)) {
            return std::nullopt;
        }
        result.supports = {&released.ground, &incoming->ground};
        if (std::getenv("FOLD_TRACE")) {
            std::fprintf(stderr, "deforming ridge lift-off and free return arrival=%.12g s\n", collision->duration);
        }
        return finish(initial, tail->end, seconds);
    }

    std::optional<Result> solve(const std::vector<const btCollisionObject*>& terrain, btScalar seconds) {
        const auto initial = system.initial();
        const auto& firstMap = ContactCollider::installedMap(*plates.front());
        if (firstMap.collapsed(motion.posedTree())) {
            return std::nullopt;
        }
        const auto frame = firstMap.frame(motion.posedTree(), btTransform::getIdentity());
        const auto lateral = frame.axis;
        for (const auto& axis : motion.axes()) {
            if (btFabs(lateral.dot(axis)) > contactAxisRoundoff) {
                return std::nullopt;
            }
        }
        collectGrounds(terrain, lateral);
        if (!validateGeometry(initial, lateral)) {
            return std::nullopt;
        }
        if (budget <= 0) {
            return std::nullopt;
        }
        --budget;

        // The initial geometry and contact identity come from the real
        // convex hulls. Terrain insertion order has no effect on selection.
        std::vector<Ridge> initialContacts;
        initialContacts.reserve(2);
        std::vector<Ridge> approaches;
        for (size_t p = 0; p < plates.size(); ++p) {
            for (size_t b = 0; b < grounds.size(); ++b) {
                const auto pair = range(p, b);
                auto sample = pair ? contact(*pair, initial) : std::nullopt;
                if (!sample || !(sample->coordinate.fraction > 0 && sample->coordinate.fraction < 1)) {
                    continue;
                }
                if (sample->gap > contactPlaneRoundoff && !pair->contact.movesAsOneSpan()) {
                    approaches.push_back({p, b, std::move(*sample)});
                    continue;
                }
                if (btFabs(sample->gap) > contactPlaneRoundoff) {
                    continue;
                }
                if (initialContacts.size() == 2 ||
                    btFabs(product(sample->normalRow, initial.velocity)) > velocityRoundoff) {
                    return std::nullopt;
                }
                initialContacts.push_back({p, b, std::move(*sample)});
            }
        }
        if (initialContacts.empty()) {
            if (auto freeApproach = selectApproach(approaches, initial, seconds)) {
                const auto support = range(freeApproach->carrier, freeApproach->ground);
                return support ? continueRidge(*support, initial, std::move(freeApproach->sample), lateral, seconds)
                               : std::nullopt;
            }
            return std::nullopt;
        }
        if (initialContacts.size() == 2) {
            auto& a = initialContacts[0];
            auto& b = initialContacts[1];
            if (a.carrier == b.carrier || a.ground == b.ground) {
                return std::nullopt;
            }
            auto first = range(a.carrier, a.ground);
            auto second = range(b.carrier, b.ground);
            return first && second ? advancePairedRidges({std::move(*first), std::move(*second)}, initial,
                                      {std::move(a.sample), std::move(b.sample)}, lateral, seconds) : std::nullopt;
        }
        const auto& initialContact = initialContacts.front();
        const auto carrier = initialContact.carrier;
        const auto ground = initialContact.ground;
        const auto outgoing = range(carrier, ground);
        if (!outgoing) {
            return std::nullopt;
        }
        if (!outgoing->contact.movesAsOneSpan()) {
            // The free path of one unconstrained prismatic tree has constant
            // acceleration. A positive normal acceleration opens this contact.
            const auto& geometry = initialContact.sample;
            if (!system.hasAttachments() &&
                geometry.curvature + product(geometry.normalRow, externalAcceleration) > 0) {
                return liftOffAndImpact(initialContact, *outgoing, approaches, initial, lateral, seconds);
            }
            return continueRidge(*outgoing, initial, std::move(initialContact.sample), lateral, seconds);
        }
        const auto first = pressure(*outgoing, initial, std::move(initialContact.sample));
        if (!first) {
            return std::nullopt;
        }
        const auto departure = toOuterEdge(*outgoing, initial, *first, seconds);
        if (system.hasFloatingOwner() && std::getenv("FOLD_TRACE")) {
            std::fprintf(stderr, "floating ridge departure=%.12g budget=%d\n",
                         departure ? departure->duration : -1., budget);
        }
        if (!departure || !validateGeometry(departure->end, lateral)) {
            return std::nullopt;
        }
        // The closed departure already posed the material at the start of
        // flight. Evaluate all prospective ridges at that shared pose.
        if (!system.hasFloatingOwner()) {
            if (budget <= 0) {
                return std::nullopt;
            }
            --budget;
        }
        approaches.clear();
        const auto otherCarrier = 1 - carrier;
        const auto flightSeconds = seconds - departure->duration;
        for (size_t b = 0; b < grounds.size(); ++b) {
            if (b == ground) {
                continue;
            }
            const auto pair = range(otherCarrier, b);
            if (!pair || pair->contact.movesAsOneSpan()) {
                continue;
            }
            if (auto entry = contact(*pair, departure->end); entry && entry->gap > 0) {
                approaches.push_back({otherCarrier, b, std::move(*entry)});
            }
        }
        auto approach = selectApproach(approaches, departure->end, flightSeconds);
        if (!approach) {
            return std::nullopt;
        }
        const auto incoming = range(approach->carrier, approach->ground);
        if (!incoming || !otherPairsRemainClear(*outgoing, initial, departure->end, departure->duration, &*incoming)) {
            return std::nullopt;
        }
        constexpr int tailEvaluations = int(cashKarp.size()) - 1;
        auto collision = toImpact(*incoming, departure->end, flightSeconds, std::move(approach->sample),
                                  tailEvaluations);
        if (system.hasFloatingOwner() && std::getenv("FOLD_TRACE")) {
            std::fprintf(stderr, "floating ridge collision=%.12g budget=%d\n",
                         collision ? collision->duration : -1., budget);
        }
        if (!collision || !validateGeometry(collision->state, lateral) ||
            !otherPairsRemainClear(*outgoing, departure->end, collision->state, collision->duration, &*incoming) ||
            !impact(*incoming, *collision)) {
            return std::nullopt;
        }
        // The impact changes the endpoint rates and the curvature of the
        // signed gap at the same pose. Evaluate pressure at the new state.
        const auto second = pressure(*incoming, collision->state);
        if (!second) {
            return std::nullopt;
        }
        const auto tailSeconds = seconds - departure->duration - collision->duration;
        const auto tail = system.hasAttachments() ? supported(*incoming, collision->state, *second, tailSeconds, cashKarp)
                                                  : supported(*incoming, collision->state, *second, tailSeconds, classicRungeKutta);
        if (system.hasFloatingOwner() && std::getenv("FOLD_TRACE")) {
            std::fprintf(stderr, "floating ridge tail=%d budget=%d\n", bool(tail), budget);
        }
        if (!tail || !validateGeometry(tail->end, lateral) ||
            !otherPairsRemainClear(*outgoing, collision->state, tail->end, tailSeconds, &*incoming) ||
            !accumulate(*incoming, *tail)) {
            return std::nullopt;
        }

        result.supports = {&outgoing->ground, &incoming->ground};
        if (std::getenv("FOLD_TRACE")) {
            std::fprintf(stderr, "deforming ridge departure=%.12g arrival=%.12g\n",
                         departure->duration, departure->duration + collision->duration);
        }
        return finish(initial, tail->end, seconds);
    }

    std::optional<Result> finish(const State& initial, const State& end, btScalar seconds) {
        const auto kinetic = system.mechanicalEnergy(end) - system.mechanicalEnergy(initial) -
                             system.externalWork(initial, end);
        const auto elastic = system.elasticEnergy(end) - system.elasticEnergy(initial);
        if (system.hasFloatingOwner() && std::getenv("FOLD_TRACE")) {
            std::fprintf(stderr, "floating ridge work residual=%.12g energy=%.12g\n", kinetic - work,
                         kinetic + elastic);
        }
        if (!std::isfinite(kinetic) || !std::isfinite(elastic) ||
            btFabs(kinetic - work) > workRoundoff || work + elastic > 0) {
            return std::nullopt;
        }
        accumulateVector(result.impulse, system.attachmentImpulse(attachmentEfforts), 1);
        const auto velocityChange = system.acceleration(result.impulse);
        for (size_t i = 0; i < result.travel.size(); ++i) {
            if (btFabs(end.velocity[i] - initial.velocity[i] -
                       seconds * externalAcceleration[i] - velocityChange[i]) > velocityRoundoff) {
                return std::nullopt;
            }
            result.travel[i] = end.position[i] - initial.position[i];
        }
        result.constraintImpulses = system.feedback(attachmentEfforts);
        result.floating = system.floatingTravel(initial, end);
        result.rigid = system.rigidTravel(initial, end, result.impulse);
        if (std::getenv("FOLD_TRACE")) {
            std::fprintf(stderr, "deforming ridge updates=%d work=%.12g energy=%.12g\n",
                         world.getSolverInfo().m_numIterations - budget, work + elastic, kinetic + elastic);
        }
        return std::move(result);
    }
};

} // namespace material_surface
