#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraintSolver.h"
#include "../../../main/native/articulation/swept_prismatic_limit.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "material_span_hull.h"
#include "fold_contact_phase.h"
#include "fold_approach.h"
#include "guided_fold_step.h"
#include "guided_fold_world.h"
#include "fold_surface_state.h"
#include "fold_island_pressure.h"
#include "../../../main/native/articulation/material_span_shape.h"
#include <cstdio>
#include <cstring>

namespace {
using namespace material_surface;
constexpr double dt = 1.0 / 60;
constexpr double speed = 3.75; // 1/16 m per integrated step
const btVector3 up(0, 1, 0);
const btVector3 along(1, 0, 0);
const btVector3 zero(0, 0, 0);

enum class Scenario {
    ExactArrival, OuterImpact, MidstepArrival, LoadedArrival, EndpointControl, TrialPhases, Events,
    Order, PatchSlip, Distributed, Installed, WrappedFaces, IslandPressure, InstalledSuspension
};

bool auditDistributed(const ContactPhaseResult& phase, double freeRate, double coordinate,
                      int sign, int receiver, double supportSpeed, double begin, double end, double duration) {
    std::vector<AxialSlipPatch> patches;
    for (const auto& w : phase.witnesses) {
        if (!w.axialPatch) {
            return false;
        }
        patches.push_back(*w.axialPatch);
    }
    // Both spans share the same 2 kg axial slider. The 4 kg guide moves
    // vertically and the two axes have zero cross response in this fixture.
    const auto solved = solveAxialSliding(2, freeRate, patches, 20);
    double totalGeneralized = 0;
    double totalWork = 0;
    bool passed = true;
    for (size_t i = 0; i < patches.size(); ++i) {
        const auto& w = phase.witnesses[i];
        const double outer = w.carrier == receiver ? -sign : sign;
        const double a = std::max(begin, std::min(outer, coordinate));
        const double b = std::min(end, std::max(outer, coordinate));
        // Independent 1D pressure integral for a rectangular footprint.
        const double zeroX = outer + supportSpeed * (coordinate - outer) / solved.velocity;
        const double cut = std::clamp(zeroX, a, b);
        const auto oracle = rectangularSlidingTraction(begin, end, outer, coordinate, supportSpeed,
                                                       freeRate, solved.velocity, .2 * 60 * duration / (end - begin));
        const double impulse = oracle.impulse;
        const double joint = oracle.jointImpulse;
        const auto& traction = solved.tractions[i];
        const double work = oracle.relativeWork;
        passed &= btFabs(traction.impulse - impulse) < 1e-9;
        passed &= btFabs(traction.jointImpulse - joint) < 1e-9;
        passed &= btFabs(traction.relativeWork - work) < 1e-9 && work <= 0;
        totalGeneralized += joint;
        totalWork += work + supportSpeed * impulse;
        std::printf("distributed sign=%d support=%.3g receiver=%d reversal=%d J=%.12g Q=%.12g "
                    "relativeWork=%.12g v=%.12g evaluations=%d\n", sign, supportSpeed, w.carrier == receiver,
                    a < cut && cut < b, traction.impulse, joint, work, solved.velocity, solved.evaluations);
    }
    return passed && btFabs(2 * (solved.velocity - freeRate) - totalGeneralized) < 1e-9 &&
           btFabs(solved.velocity * solved.velocity - freeRate * freeRate - totalWork) < 1e-9;
}

bool auditApproach(int sign, double supportSpeed, btMultiBodyDynamicsWorld& world,
                   btMultiBody& tree, const btRigidBody& support, const ContactCollider& left,
                   const ContactCollider& right, const SpanHull& first, const SpanHull& second, Scenario scenario) {
    const FoldMotion initial{0, tree.getJointPos(1), tree.getJointVel(1)};
    btVector3 low, high;
    support.getAabb(low, high);
    const double edge = sign > 0 ? low.x() : high.x();
    const int receiver = sign > 0 ? left.m_link : right.m_link;
    const btVector3 gravity = world.getGravity();
    auto sample = [&](double time, double x, double v, double seconds, int budget,
                      const btVector3& field, bool reverse = false, bool normalOnly = false) {
        auto pose = support.getWorldTransform();
        pose.getOrigin() += supportSpeed * time * along;
        auto settings = world.getSolverInfo();
        settings.m_numIterations = budget;
        auto phase = evaluateFoldPhase(&world, tree, left, right, first, second, support, pose, supportSpeed * along,
                                       field, settings, 1, -1, 1, x, v, seconds, reverse, normalOnly);
        if (std::getenv("FOLD_TRACE")) {
            std::printf("event_trace sign=%d support=%.3g t=%.12g q=%.12g h=%.12g v=%.12g endV=%.12g "
                        "witnesses=%zu used=%d offered=%d\n", sign, supportSpeed, time, x, seconds, v,
                        phase.jointVelocity, phase.witnesses.size(), phase.iterations, budget);
        }
        return phase;
    };
    auto supported = [&](double time, double x, double v, double seconds, int budget) {
        return sample(time, x, v, seconds, budget, gravity, false, true);
    };
    int remaining = 20;
    try {
        const double axialMass = tree.getLinkMass(1);
        const auto phaseSample = [&](double time, double x, double v, double duration, int budget, bool approach) {
            return sample(time, x, v, duration, budget, approach ? gravity : zero, false, approach);
        };
        const auto step = solveGuidedFold(initial, -1, 1, low.x(), high.x(), supportSpeed, axialMass,
                -(tree.getLinkMass(0) + axialMass) * gravity.y(), support.getFriction() * left.getFriction(),
                dt, remaining, phaseSample);
        if (!step.entrance || !step.stop || !step.impact) {
            return false;
        }
        remaining -= step.updates;
        const auto& entrance = *step.entrance;
        const auto& stop = *step.stop;
        const auto& impact = *step.impact;
        const auto& tail = step.remainder;
        const auto rest = dt - stop.state.time;
        double impulse = 0;
        double work = 0;
        double receiverLoad = 0;
        double totalLoad = 0;
        bool passed = true;
        auto audit = [&](const ContactPhaseResult& phase, double x, double v, double expectedLoad) {
            const auto limit = phase.lowerImpulse - phase.upperImpulse;
            double generalized = limit;
            double load = 0;
            for (const auto& witness : phase.witnesses) {
                const bool receiving = witness.carrier == receiver;
                const double outer = receiving ? -sign : sign;
                if (outer == x) {
                    passed = false;
                    continue;
                }
                const auto weight = (witness.materialPoint.x() - outer) / (x - outer);
                passed &= weight >= -1e-10 && weight <= 1 + 1e-10;
                passed &= witness.materialPoint.distance(witness.supportPoint) < 1e-8;
                const auto reaction = witness.normalImpulse + witness.frictionImpulse;
                if (witness.traction) {
                    generalized += weight * witness.normalImpulse.x() + witness.traction->jointImpulse;
                    const double patchWork = witness.traction->relativeWork + supportSpeed * witness.traction->impulse;
                    passed &= btFabs(patchWork - witness.traction->jointImpulse * (phase.jointVelocity + v) / 2) < 1e-9;
                } else {
                    generalized += weight * reaction.x();
                }
                load += reaction.y();
                if (receiving) {
                    receiverLoad += reaction.y();
                }
            }
            impulse += generalized;
            totalLoad += load;
            work += generalized * (phase.jointVelocity + v) / 2;
            passed &= btFabs(load - expectedLoad) < 1e-7;
            passed &= btFabs(2 * (phase.jointVelocity - v) - generalized) < 1e-8;
        };
        audit(entrance.impulses, entrance.sampleCoordinate, initial.velocity, 60 * entrance.state.time);
        passed &= receiverLoad == 0;
        audit(stop.impulses, stop.sampleCoordinate, entrance.state.velocity, 60 * (stop.state.time - entrance.state.time));
        audit(impact, sign, stop.state.velocity, 0);
        const auto beforeTail = receiverLoad;
        double tailImpulse = tail.stopImpulse;
        for (const auto& load : tail.loads) {
            totalLoad += load.normal;
            tailImpulse += load.axialImpulse;
        }
        impulse += tailImpulse;
        work += tailImpulse * (tail.rate + impact.jointVelocity) / 2;
        const auto& reopened = tail.loads[sign > 0 ? 1 : 0];
        receiverLoad += tail.loads[sign > 0 ? 0 : 1].normal;
        passed &= btFabs(receiverLoad - beforeTail + reopened.normal - 60 * rest) < 1e-7;
        if (sign * supportSpeed < 0) {
            passed &= reopened.normal > 0 && sign * tail.coordinate < 1 && tail.stopImpulse == 0;
        } else {
            passed &= reopened.normal == 0 && tail.coordinate == sign && sign * tail.stopImpulse < 0;
        }
        passed &= btFabs(totalLoad - 1) < 1e-7 && btFabs(impact.jointVelocity) < 1e-9;
        passed &= btFabs(2 * (tail.rate - initial.velocity) - impulse) < 1e-8;
        passed &= btFabs(tail.rate * tail.rate - initial.velocity * initial.velocity - work) < 1e-8;
        // Independently bound each first crossing with |a| <= mu*N/m
        // and integrate the relative displacement from the initial state.
        auto encloses = [&](double time, double target, double targetSpeed) {
            const double free = initial.coordinate + (initial.velocity - targetSpeed) * time;
            return btFabs(free - target) <= 3 * time * time + 1e-12;
        };
        passed &= encloses(entrance.state.time, edge, supportSpeed) && encloses(stop.state.time, sign, 0);
        passed &= sign * supportSpeed > 0 ? btFabs(tail.rate) < 1e-9 : sign * tail.rate < 0;
        // Independent audit after the candidate has finished: replay each
        // accepted duration at the identical quadrature point with Bullet.
        auto matchesReplay = [&](const FoldMotion& start, const FoldArrival& arrival) {
            auto reference = supported(arrival.sampleTime, arrival.sampleCoordinate, start.velocity,
                                             arrival.state.time - start.time, 20);
            integrateApproachTraction(reference, axialMass, start.velocity, [](double) { return 1.; }, 20);
            if (reference.witnesses.size() != arrival.impulses.witnesses.size() ||
                btFabs(reference.jointVelocity - arrival.state.velocity) > 1e-9) {
                return false;
            }
            for (size_t i = 0; i < reference.witnesses.size(); ++i) {
                const auto& actual = arrival.impulses.witnesses[i];
                const auto& check = reference.witnesses[i];
                if (actual.carrier != check.carrier || actual.materialPoint.distance(check.materialPoint) > 1e-10 ||
                    actual.supportPoint.distance(check.supportPoint) > 1e-10 ||
                    actual.normalImpulse.distance(check.normalImpulse) > 1e-9 ||
                    actual.frictionImpulse.distance(check.frictionImpulse) > 1e-9) {
                    return false;
                }
                if (std::getenv("FOLD_TRACE")) {
                    std::printf("replay t=%.12g receiver=%d x=%.12g z=%.12g n=%.12g tX=%.12g\n",
                                arrival.sampleTime, actual.carrier == receiver, actual.materialPoint.x(),
                                actual.materialPoint.z(), actual.normalImpulse.y(), actual.frictionImpulse.x());
                }
            }
            return true;
        };
        passed &= matchesReplay(initial, entrance);
        passed &= matchesReplay(entrance.state, stop);
        if (scenario == Scenario::Order || scenario == Scenario::PatchSlip || scenario == Scenario::Distributed) {
            const auto duration = stop.state.time - entrance.state.time;
            auto reversed = sample(stop.sampleTime, stop.sampleCoordinate, entrance.state.velocity,
                                         duration, 20, gravity, true, true);
            integrateApproachTraction(reversed, axialMass, entrance.state.velocity, [](double) { return 1.; }, 20);
            const auto a = std::max(-1., low.x() + supportSpeed * stop.sampleTime);
            const auto b = std::min(1., high.x() + supportSpeed * stop.sampleTime);
            if (scenario == Scenario::Distributed) {
                passed &= auditDistributed(stop.impulses, entrance.state.velocity, stop.sampleCoordinate,
                                           sign, receiver, supportSpeed, a, b, duration);
            }
            auto totalLoadDifference = 0.;
            auto axialDifference = 0.;
            auto receiverDifference = 0.;
            passed &= reversed.witnesses.size() == stop.impulses.witnesses.size();
            for (const auto& w : stop.impulses.witnesses) {
                const auto match = std::find_if(reversed.witnesses.begin(), reversed.witnesses.end(),
                        [&](const PhaseWitness& r) {
                            return w.carrier == r.carrier && w.materialPoint.distance(r.materialPoint) < 1e-10 &&
                                   w.supportPoint.distance(r.supportPoint) < 1e-10;
                        });
                if (match == reversed.witnesses.end()) {
                    return false;
                }
                const auto deltaNormal = match->normalImpulse.y() - w.normalImpulse.y();
                const double outer = w.carrier == receiver ? -sign : sign;
                const auto begin = std::max(a, std::min(outer, stop.sampleCoordinate));
                const auto end = std::min(b, std::max(outer, stop.sampleCoordinate));
                const auto expectedNormal = 60 * duration * (end - begin) / (b - a);
                passed &= end > begin;
                passed &= btFabs(w.materialPoint.x() - (begin + end) / 2) < 1e-10;
                passed &= btFabs(w.normalImpulse.y() - expectedNormal) < 1e-9;
                passed &= btFabs(match->normalImpulse.y() - expectedNormal) < 1e-9;
                // Discrete sliding law at the accepted end velocity. For
                // uniform pressure, integrate the sign exactly on both
                // sides of an interior zero of material-relative slip.
                const auto restPoint = outer + supportSpeed * (stop.sampleCoordinate - outer) / stop.state.velocity;
                if (restPoint > begin && restPoint < end) {
                    const auto slope = stop.state.velocity / (stop.sampleCoordinate - outer);
                    const auto distributed = -.2 * expectedNormal * std::copysign(1., slope)
                                           * ((end - restPoint) - (restPoint - begin)) / (end - begin);
                    std::printf("patch_slip sign=%d support=%.3g interval=[%.12g,%.12g] zero=%.12g "
                                "measured=%.12g integrated=%.12g\n", sign, supportSpeed, begin, end,
                                restPoint, w.frictionImpulse.x(), distributed);
                    if (scenario == Scenario::PatchSlip) {
                        passed &= btFabs(w.frictionImpulse.x() - distributed) < 1e-9;
                    }
                }
                const double weight = (w.materialPoint.x() - outer) / (stop.sampleCoordinate - outer);
                const auto deltaForce = match->normalImpulse + match->frictionImpulse -
                                        w.normalImpulse - w.frictionImpulse;
                axialDifference += weight * deltaForce.x();
                totalLoadDifference += deltaNormal;
                if (w.carrier == receiver) {
                    receiverDifference += deltaNormal;
                }
            }
            const auto deltaVelocity = reversed.jointVelocity - stop.state.velocity;
            std::printf("row_order sign=%d support=%.3g contacts=%zu totalDelta=%.12g receiverDelta=%.12g "
                        "axialDelta=%.12g velocityDelta=%.12g\n", sign, supportSpeed, reversed.witnesses.size(),
                        totalLoadDifference, receiverDifference, axialDifference, deltaVelocity);
            passed &= btFabs(totalLoadDifference) < 1e-8;
            passed &= btFabs(2 * deltaVelocity - axialDifference) < 1e-8;
            passed &= btFabs(deltaVelocity) < 1e-9;
        }
        std::printf("fold_events sign=%d support=%.3g entrance=%.12g stop=%.12g approachV=%.12g "
                    "impact=%.12g tailV=%.12g receiver=%.12g totalLoad=%.12g work=%.12g updates=%d\n",
                    sign, supportSpeed, entrance.state.time, stop.state.time, stop.state.velocity,
                    impact.upperImpulse - impact.lowerImpulse, tail.rate, receiverLoad, totalLoad,
                    work, 20 - remaining);
        return passed && remaining >= 0;
    } catch (const std::domain_error& error) {
        std::printf("fold approach rejected after %d updates: %s\n", 20 - remaining, error.what());
        return false;
    }
}

bool auditPhaseWitnesses(int sign, int tractionDirection, btMultiBodyDynamicsWorld& world,
                         btMultiBody& tree, const btRigidBody& support, const ContactCollider& left,
                         const ContactCollider& right, const SpanHull& first, const SpanHull& second) {
    const auto initial = tree.getJointPos(1);
    const auto initialRate = tree.getJointVel(1);
    const auto manifolds = world.getDispatcher()->getNumManifolds();
    const auto* leftShape = left.getCollisionShape();
    const auto* rightShape = right.getCollisionShape();
    const auto supportSpeed = sign * tractionDirection * .25;
    bool passed = true;
    for (bool atStop : {false, true}) {
        const double h = dt / 2;
        const double x = atStop ? sign : initial;
        const double v = atStop ? 0 : initialRate;
        auto pose = support.getWorldTransform();
        if (atStop) {
            pose.getOrigin() += h * supportSpeed * along;
        }
        const auto phase = evaluateFoldPhase(&world, tree, left, right, first, second, support, pose,
                supportSpeed * along, world.getGravity(), world.getSolverInfo(), 1, -1, 1, x, v, h);
        const int donor = sign > 0 ? right.m_link : left.m_link;
        double normal = 0;
        double friction = 0;
        double sliderImpulse = 0;
        double frictionWork = 0;
        for (const auto& w : phase.witnesses) {
            const bool shrinking = w.carrier == donor;
            const double outer = shrinking ? sign : -sign;
            passed &= shrinking != atStop;
            if (x == outer) {
                return false;
            }
            const double weight = (w.materialPoint.x() - outer) / (x - outer);
            passed &= weight >= -1e-10 && weight <= 1 + 1e-10;
            passed &= w.materialPoint.distance(w.supportPoint) < 1e-8;
            passed &= btFabs(w.materialPoint.y()) < 1e-8;
            normal += w.normalImpulse.y();
            friction += w.frictionImpulse.x();
            sliderImpulse += weight * w.frictionImpulse.x();
            frictionWork += w.frictionImpulse.x() * (weight * (phase.jointVelocity + v) / 2 - supportSpeed);
        }
        const double stop = phase.lowerImpulse - phase.upperImpulse;
        const double deltaK = phase.jointVelocity * phase.jointVelocity - v * v;
        const double work = frictionWork + friction * supportSpeed + stop * (phase.jointVelocity + v) / 2;
        std::printf("contact_phase sign=%d supportV=%.3g endpoint=%d rows=%zu normal=%.12g friction=%.12g "
                    "limit=%.12g v=%.12g iterations=%d workError=%.12g\n", sign, supportSpeed, atStop,
                    phase.witnesses.size(), normal, friction, stop, phase.jointVelocity, phase.iterations, work - deltaK);
        passed &= phase.iterations > 0 && phase.iterations <= 20;
        passed &= btFabs(normal - 60 * h) < 1e-8 && btFabs(friction) > 1e-8;
        passed &= btFabs(2 * (phase.jointVelocity - v) - sliderImpulse - stop) < 1e-8;
        passed &= btFabs(deltaK - work) < 1e-8 && frictionWork < 0;
        if (atStop && tractionDirection > 0) {
            passed &= btFabs(phase.jointVelocity) < 1e-9 && sign * stop < 0;
        } else if (atStop) {
            passed &= sign * phase.jointVelocity < 0 && btFabs(stop) < 1e-9;
        }
    }
    return passed && tree.getJointPos(1) == initial && tree.getJointVel(1) == initialRate
        && world.getDispatcher()->getNumManifolds() == manifolds
        && left.getCollisionShape() == leftShape && right.getCollisionShape() == rightShape;
}

// The support slides against the strip. Its inner edge initially overlaps
// the final 1/64 m, entirely inside the shrinking 1/32 m span.
bool loadedArrival(int sign, GuidedFoldWorld& world, btMultiBody& tree,
                   btRigidBody& support, btMotionState& motion, SweptPrismaticLimit& limit,
                   SpanHull& leftHull, SpanHull& rightHull, const ContactCollider& donor,
                   const ContactCollider& receiver, bool atEndpoint, int tractionDirection) {
    bool passed = true;
    const int steps = atEndpoint ? 1 : 2;
    const double supportSpeed = sign * tractionDirection * .25;
    for (int step = 1; step <= steps; ++step) {
        const auto before = tree.getJointPos(1);
        const auto oldVx = tree.getJointVel(1);
        btVector3 supportLow, supportHigh;
        support.getAabb(supportLow, supportHigh);
        if (atEndpoint) {
            // At zero length the donor contributes no point to a frozen-pose
            // solve. Preserve the original control separately from transport.
            const auto fixed = evaluateFoldPhase(&world, tree, sign > 0 ? receiver : donor,
                    sign > 0 ? donor : receiver, leftHull, rightHull, support, support.getWorldTransform(),
                    along * supportSpeed, world.getGravity(), world.getSolverInfo(), 1, -1, 1, before, oldVx, dt);
            double donorNormal = 0;
            double receiverNormal = 0;
            for (const auto& point : fixed.witnesses) {
                if (point.carrier == donor.m_link) {
                    donorNormal += point.normalImpulse.y();
                } else {
                    receiverNormal += point.normalImpulse.y();
                }
            }
            passed &= donorNormal == 0 && btFabs(receiverNormal - 1) < 1e-10;
        }
        auto pose = support.getWorldTransform();
        pose.getOrigin() += along * (supportSpeed * dt);
        motion.setWorldTransform(pose);
        std::vector<MaterialImpulse> history;
        MaterialImpulseHistory observation(tree, history);
        if (world.binding && step == 1) {
            world.performDiscreteCollisionDetection();
            const auto surface = foldSurfaceState(*world.getDispatcher(), donor, receiver);
            const auto originalLimit = limit.getMaxAppliedImpulse();
            const auto originalPose = support.getWorldTransform();
            const auto originalShape = donor.getCollisionShape();
            const auto originalManifolds = world.getDispatcher()->getNumManifolds();
            limit.setMaxAppliedImpulse(1);
            bool rejected = false;
            try {
                world.stepSimulation(dt, 0, dt);
            } catch (const std::domain_error& error) {
                rejected = std::string(error.what()) == "Guided fold exceeds stop impulse bound";
            }
            passed &= history.empty();
            passed &= rejected && tree.getJointPos(1) == before && tree.getJointVel(1) == oldVx;
            passed &= support.getWorldTransform() == originalPose && donor.getCollisionShape() == originalShape;
            passed &= world.getDispatcher()->getNumManifolds() == originalManifolds && world.installations == 0;
            passed &= foldSurfaceState(*world.getDispatcher(), donor, receiver) == surface;
            std::printf("installed reject=%d surfaceFields=%zu\n", rejected, surface.size());
            limit.setMaxAppliedImpulse(originalLimit);
        }
        world.stepSimulation(dt, 0, dt);
        double donorNormal = 0;
        double receiverNormal = 0;
        double donorFriction = 0;
        double receiverFriction = 0;
        double foldImpulse = 0;
        double arrivalTime = limit.arrivalTime();
        int receiverContacts = 0;
        int donorContacts = 0;
        auto& dispatcher = *world.getDispatcher();
        for (int i = 0; i < dispatcher.getNumManifolds(); ++i) {
            const auto& manifold = *dispatcher.getManifoldByIndexInternal(i);
            const bool supportFirst = manifold.getBody0() == &support;
            const auto* plate = supportFirst ? manifold.getBody1() : manifold.getBody0();
            if (plate != &donor && plate != &receiver) {
                return false;
            }
            for (int j = 0; j < manifold.getNumContacts(); ++j) {
                const auto& point = manifold.getContactPoint(j);
                const auto witness = supportFirst ? point.getPositionWorldOnB() : point.getPositionWorldOnA();
                if (world.accepted && btFabs(witness.y()) < 1e-8 && btFabs(point.getDistance()) < 1e-8) {
                    if (plate == &donor) {
                        ++donorContacts;
                    } else {
                        ++receiverContacts;
                    }
                }
                const auto side = supportFirst ? -1 : 1;
                const auto normal = side * point.m_appliedImpulse * point.m_normalWorldOnB;
                const auto friction = side * (point.m_appliedImpulseLateral1 * point.m_lateralFrictionDir1
                                             + point.m_appliedImpulseLateral2 * point.m_lateralFrictionDir2);
                // Independent linear interpolation from the fixed outer end
                // to the moving fold, evaluated on the step-start hull.
                const auto outer = plate == &donor ? sign : -sign;
                if (before != outer) {
                    foldImpulse += (witness.x() - outer) / (before - outer) * (normal.x() + friction.x());
                }
                if (plate == &donor) {
                    donorNormal += normal.y();
                    donorFriction += friction.x();
                } else {
                    receiverNormal += normal.y();
                    receiverFriction += friction.x();
                }
            }
        }
        if (world.accepted) {
            const auto& installed = *world.accepted;
            arrivalTime = installed.stop ? installed.stop->state.time : 0;
            passed &= world.installations == size_t(step) && installed.updates <= 20;
            passed &= tree.getJointPos(1) == installed.remainder.coordinate;
            if (std::getenv("FOLD_TRACE")) {
                std::printf("installed residual dq=%a dv=%a q=%a actual=%a expected=%a priorPass=%d\n",
                            tree.getJointPos(1) - installed.remainder.coordinate,
                            tree.getJointVel(1) - installed.remainder.rate, tree.getJointPos(1),
                            tree.getJointVel(1), installed.remainder.rate, passed);
            }
            passed &= tree.getJointVel(1) == installed.remainder.rate;
            const auto& hull = *static_cast<const btConvexHullShape*>(receiver.getCollisionShape());
            double minX = SIMD_INFINITY;
            double maxX = -SIMD_INFINITY;
            for (int i = 0; i < hull.getNumPoints(); ++i) {
                const auto corner = receiver.getWorldTransform() * hull.getUnscaledPoints()[i];
                minX = std::min(minX, corner.x());
                maxX = std::max(maxX, corner.x());
            }
            passed &= btFabs(minX - std::min(-double(sign), tree.getJointPos(1))) < 1e-10;
            passed &= btFabs(maxX - std::max(-double(sign), tree.getJointPos(1))) < 1e-10;
            passed &= receiverContacts > 0;
            auto* donorHull = dynamic_cast<const btConvexHullShape*>(donor.getCollisionShape());
            if (donorHull) {
                double near = SIMD_INFINITY;
                double far = -SIMD_INFINITY;
                for (int i = 0; i < donorHull->getNumPoints(); ++i) {
                    const auto p = donor.getWorldTransform() * donorHull->getUnscaledPoints()[i];
                    near = std::min(near, sign * p.x());
                    far = std::max(far, sign * p.x());
                }
                passed &= btFabs(near - sign * tree.getJointPos(1)) < 1e-10 && btFabs(far - 1) < 1e-10;
                passed &= donorContacts > 0;
            } else {
                passed &= donorContacts == 0 && donor.getCollisionShape()->getShapeType() == EMPTY_SHAPE_PROXYTYPE;
            }
            std::printf("installed contacts donor=%d receiver=%d updates=%d\n",
                        donorContacts, receiverContacts, installed.updates);
        }
        // Material coordinates and impulses survive proxy replacement. Check
        // the observation that the normal JNI step serializes, including any
        // clipped regions with opposite slip signs on the same carrier.
        double observedAxial = 0;
        std::array<double, 2> observedNormal{};
        std::array<double, 2> observedFriction{};
        for (const auto& point : history) {
            const bool first = point.carrier == 0;
            const double weight = first ? point.coordinate.fraction : 1 - point.coordinate.fraction;
            observedAxial += weight * (point.normalImpulse.x() + point.frictionImpulse.x());
            observedNormal.at(point.carrier) += point.normalImpulse.y();
            observedFriction.at(point.carrier) += point.frictionImpulse.x();
        }
        if (!limit.hasRegionHistory()) {
            passed &= btFabs(donorNormal - observedNormal[donor.m_link]) < 1e-10;
            passed &= btFabs(receiverNormal - observedNormal[receiver.m_link]) < 1e-10;
            passed &= btFabs(foldImpulse - observedAxial) < 1e-10;
        }
        donorNormal = observedNormal[donor.m_link];
        receiverNormal = observedNormal[receiver.m_link];
        donorFriction = observedFriction[donor.m_link];
        receiverFriction = observedFriction[receiver.m_link];
        foldImpulse = observedAxial;
        const auto vx = tree.getJointVel(1);
        const auto x = tree.getJointPos(1);
        const auto reaction = limit.getAppliedImpulse(sign > 0 ? 1 : 0);
        std::printf("loaded sign=%d step=%d q=%.15g vx=%.12g supportVx=%.12g donorN=%.12g donorT=%.12g "
                    "receiverN=%.12g receiverT=%.12g foldImpulse=%.12g limit=%.12g time=%.12g\n",
                    sign, step, x, vx, support.getLinearVelocity().x(), donorNormal, donorFriction,
                    receiverNormal, receiverFriction, foldImpulse, reaction, arrivalTime);
        passed &= btFabs(support.getLinearVelocity().x() - supportSpeed) < 1e-10;
        passed &= btFabs(donorNormal + receiverNormal - 1) < 1e-6;
        passed &= btFabs(2 * (vx - oldVx) - foldImpulse + sign * reaction) < 1e-7;
        const bool holds = tractionDirection > 0;
        if (holds) {
            passed &= btFabs(x - sign) < 1e-10 && btFabs(vx) < 1e-9;
        } else {
            // With inward sliding friction the unilateral stop cannot pull
            // the joint back. A released slider has inward momentum.
            passed &= sign * x < 1 && sign * vx < 0;
        }
        if (atEndpoint) {
            // During release the donor length is |v_end| t²/(2 dt), while
            // the total supported length grows from L to L + |u| t. The
            // antiderivative gives the actual time integral of area pressure.
            const long double length = std::min(1., supportHigh.x()) - std::max(-1., supportLow.x());
            const long double travel = std::abs(supportSpeed) * dt;
            const long double ratio = travel / length;
            const long double integral = (ratio * ratio / 2 - ratio + std::log1p(ratio)) / (ratio * ratio * ratio);
            const long double expectedDonor = holds ? 0 : 60 * std::abs(vx) * dt * dt / (2 * length) * integral;
            passed &= holds ? donorNormal == 0 : donorNormal > 0;
            passed &= btFabs(donorNormal - expectedDonor) < 1e-10;
            passed &= btFabs(receiverNormal - (1 - expectedDonor)) < 1e-10;
            passed &= receiverFriction * supportSpeed > 0;
            passed &= holds ? reaction > 0 : btFabs(reaction) < 1e-9;
        } else if (step == 1) {
            passed &= donorNormal > 0 && btFabs(donorFriction) > 0 && reaction > 0;
            // All contact is on a horizontal top; 6 kg at g=10 gives
            // 60 N support. The 2 kg slider sees at most mu*N because
            // its material-point weight is between zero and one.
            constexpr double supportForce = 60;
            constexpr double accelerationBound = .2 * supportForce / 2;
            const double gap = 1 - sign * before;
            const double speedIn = sign * oldVx;
            const double earliest = 2 * gap / (speedIn + std::sqrt(speedIn * speedIn + 2 * accelerationBound * gap));
            const double latest = 2 * gap / (speedIn + std::sqrt(speedIn * speedIn - 2 * accelerationBound * gap));
            const double earliestReceiverLoad = supportForce * (dt - latest);
            std::printf("arrival_window_s=[%.12g,%.12g] remaining_support_min_Ns=%.12g "
                        "position_error_m=%.12g full_step_friction_shift_m=%.12g\n",
                        earliest, latest, earliestReceiverLoad, x - sign,
                        limit.arrivalTime() * foldImpulse / 2);
            passed &= earliest <= arrivalTime && arrivalTime <= latest;
            passed &= receiverNormal > 0;
            if (holds) {
                passed &= receiverNormal >= earliestReceiverLoad - 1e-6;
            }
        }
        try {
            leftHull.refreshPair(world, rightHull);
        } catch (const std::domain_error& error) {
            std::printf("loaded refresh rejected: %s\n", error.what());
            return false;
        }
        const int expectedShape = holds ? EMPTY_SHAPE_PROXYTYPE : CONVEX_HULL_SHAPE_PROXYTYPE;
        passed &= donor.getCollisionShape()->getShapeType() == expectedShape;
        if (!passed) {
            return false;
        }
    }
    return passed;
}

// Independent overlap of each installed span and the translating box top.
// Check the world manifold normal and the clipped hull, including the empty
// child list at exact collapse. All coordinates here are fixture metres.
bool auditInstalledFaces(btMultiBodyDynamicsWorld& world, const btRigidBody& support,
                        const ContactCollider& left, const ContactCollider& right, double fold) {
    world.performDiscreteCollisionDetection();
    auto& dispatcher = *world.getDispatcher();
    const auto center = support.getWorldTransform().getOrigin().x();
    bool passed = true;
    for (const auto* plate : {&left, &right}) {
        const double low = std::max(center - .125, plate == &left ? -1 : fold);
        const double high = std::min(center + .125, plate == &left ? fold : 1);
        const double area = .5 * std::max(0., high - low);
        bool found = false;
        for (int i = 0; i < dispatcher.getNumManifolds(); ++i) {
            const auto& m = *dispatcher.getManifoldByIndexInternal(i);
            const bool first = m.getBody0() == plate && m.getBody1() == &support;
            const bool second = m.getBody1() == plate && m.getBody0() == &support;
            if (!first && !second) {
                continue;
            }
            for (int j = 0; j < m.getNumContacts(); ++j) {
                const auto normal = m.getContactPoint(j).m_normalWorldOnB * (first ? 1 : -1);
                auto patch = materialFacePatch(*plate, support, normal);
                if (patch) {
                    found = true;
                    passed &= area > 0 && btFabs(patch->area - area) < 1e-12;
                    passed &= patch->center.distance(btVector3((low + high) / 2, 0, 0)) < 1e-12;
                }
            }
        }
        std::printf("wrapped_face link=%d expected_m2=%.12g found=%d\n", plate->m_link, area, found);
        passed &= found == (area > 0);
    }
    return passed;
}

bool transfer(int sign, Scenario scenario, double arrivalFraction = 1, int tractionDirection = -1) {
    const bool checkOuterEnd = scenario == Scenario::OuterImpact;
    const bool midstep = scenario == Scenario::MidstepArrival;
    const bool installSuspension = scenario == Scenario::InstalledSuspension;
    const bool island = scenario == Scenario::IslandPressure || installSuspension;
    const bool wrapped = island || scenario == Scenario::WrappedFaces;
    const bool atEndpoint = scenario == Scenario::EndpointControl || (wrapped && arrivalFraction == 0);
    const bool events = scenario == Scenario::Events || scenario == Scenario::Order ||
                        scenario == Scenario::PatchSlip || scenario == Scenario::Distributed;
    const bool trials = scenario == Scenario::TrialPhases || events;
    const bool installed = scenario == Scenario::Installed;
    const bool loaded = wrapped || atEndpoint || scenario == Scenario::LoadedArrival || trials || installed;
    double initialX = sign * speed * dt * (1 - arrivalFraction);
    if (loaded) {
        initialX = atEndpoint ? sign : sign * (1 - speed * dt / 2);
        if (wrapped) {
            initialX = sign * (1 - speed * dt * arrivalFraction);
        }
    }
    btDefaultCollisionConfiguration configuration;
    btCollisionDispatcher dispatcher(&configuration);
    btDbvtBroadphase broadphase;
    btMultiBodyConstraintSolver solver;
    GuidedFoldWorld world(&dispatcher, &broadphase, &solver, &configuration);
    btBoxShape box(btVector3(.125, .125, .5));
    const double supportCenter = loaded ? 1 + .125 - 1. / 64 : .5;
    const btTransform supportPose(btQuaternion::getIdentity(), btVector3(sign * supportCenter, -.125, 0));
    btDefaultMotionState supportMotion(supportPose);
    btRigidBody support(0, loaded ? &supportMotion : nullptr, &box);
    box.setMargin(0);
    support.setWorldTransform(supportPose);
    support.setFriction(loaded ? .4 : 0);
    if (loaded) {
        support.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
        support.setActivationState(DISABLE_DEACTIVATION);
    }
    const btVector3 inertia(1, 1, 1);
    btMultiBody tree(2, 1, inertia, true, false);
    tree.setupPrismatic(0, 4, inertia, -1, btQuaternion::getIdentity(), up, zero, zero, true);
    tree.setupPrismatic(1, 2, inertia, 0, btQuaternion::getIdentity(), along, zero, zero, true);
    tree.finalizeMultiDof();
    tree.setBasePos(.125 * up);
    tree.setLinearDamping(0);
    tree.setAngularDamping(0);
    tree.setJointPos(1, initialX);
    tree.setJointVel(1, atEndpoint ? 0 : sign * speed);
    const OwnerPoint a{0, -along};
    const OwnerPoint fold{1, zero};
    const OwnerPoint b{0, along};
    const btVector3 axis(0, 0, 1);
    ContactCollider left(&tree, 0);
    ContactCollider right(&tree, 1);
    tree.getLink(0).m_collider = &left;
    tree.getLink(1).m_collider = &right;
    std::optional<MaterialShape> leftContainer;
    std::optional<MaterialShape> rightContainer;
    std::optional<SpanHull> leftBareHull;
    std::optional<SpanHull> rightBareHull;
    if (wrapped) {
        leftContainer.emplace(left, a, fold, -1, axis, .125, .25, AdjacentSpan{b, false, 1});
        rightContainer.emplace(right, fold, b, -1, axis, .125, .25, AdjacentSpan{a, true, 0});
        left.setCollisionShape(&*leftContainer);
        right.setCollisionShape(&*rightContainer);
    } else {
        left.bind(a, fold, -1, axis, AdjacentSpan{b, false, 1});
        right.bind(fold, b, -1, axis, AdjacentSpan{a, true, 0});
        leftBareHull.emplace(left, .125, .25);
        rightBareHull.emplace(right, .125, .25);
    }
    auto& first = wrapped ? leftContainer->spanHull() : *leftBareHull;
    auto& second = wrapped ? rightContainer->spanHull() : *rightBareHull;
    world.addMultiBody(&tree);
    world.forwardKinematics();
    left.setWorldTransform(spanCarrierPose(tree, 0));
    right.setWorldTransform(spanCarrierPose(tree, 1));
    first.refreshPair(world, second);
    world.addRigidBody(&support);
    const int externalMask = btBroadphaseProxy::StaticFilter | btBroadphaseProxy::DefaultFilter;
    world.addCollisionObject(&left, btBroadphaseProxy::CharacterFilter, externalMask);
    world.addCollisionObject(&right, btBroadphaseProxy::CharacterFilter, externalMask);
    SweptPrismaticLimit travelLimit(&tree, 1, -1, 1);
    travelLimit.finalizeMultiDof();
    world.addMultiBodyConstraint(&travelLimit);
    world.setGravity(-10 * up);
    world.getSolverInfo().m_numIterations = 20;
    // A separate flag enables a real contact at the exposed outer end. It
    // has the same axial normal as the rejected artificial internal contact.
    btSphereShape sphere(.125);
    btVector3 ballInertia;
    sphere.calculateLocalInertia(1, ballInertia);
    btRigidBody ball(1, nullptr, &sphere, ballInertia);
    if (checkOuterEnd) {
        ball.setWorldTransform(btTransform(btQuaternion::getIdentity(), btVector3(sign * 1.125, .125, 0)));
        ball.setLinearVelocity(-2 * sign * along);
        ball.setFriction(0);
        world.addRigidBody(&ball);
    }
    bool passed = true;
    const auto* donor = sign > 0 ? &right : &left;
    const auto* receiver = sign > 0 ? &left : &right;
    if (loaded) {
        world.getSolverInfo().m_solverMode |= SOLVER_USE_2_FRICTION_DIRECTIONS;
        if (installed) {
            world.binding.emplace(GuidedFoldWorld::Binding{tree, left, right, first, second, support, travelLimit});
        }
        if (island) {
            passed = auditIslandPressure(world, tree, support, left, right, first, second,
                                         sign * tractionDirection * .25, dt,
                                         installSuspension ? &travelLimit : nullptr);
        } else if (wrapped) {
            passed = auditInstalledFaces(world, support, left, right, initialX);
        } else if (events) {
            passed = auditApproach(sign, sign * tractionDirection * .25, world, tree, support, left, right,
                                   first, second, scenario);
        } else if (trials) {
            passed = auditPhaseWitnesses(sign, tractionDirection, world, tree, support, left, right, first, second);
        } else {
            passed = loadedArrival(sign, world, tree, support, supportMotion, travelLimit,
                                   first, second, *donor, *receiver, atEndpoint, tractionDirection);
        }
    }
    const int steps = loaded ? 0 : (checkOuterEnd ? 1 : 19);
    for (int step = 1; step <= steps; ++step) {
        const auto previousHeightRate = tree.getJointVel(0);
        const double priorX = tree.getJointPos(1);
        const double priorVx = tree.getJointVel(1);
        const auto sectionHeight = tree.localPosToWorld(0, zero).y();
        // One newton-second applied inward reopens the empty 2 kg segment.
        if (step == 19) tree.addJointTorque(1, -60 * sign);
        std::vector<MaterialImpulse> solved;
        {
            MaterialImpulseHistory history(tree, solved);
            world.stepSimulation(dt, 0, dt);
        }
        double donorLoad = 0;
        double receiverLoad = 0;
        double ballLoad = 0;
        for (int i = 0; i < dispatcher.getNumManifolds(); ++i) {
            const auto* manifold = dispatcher.getManifoldByIndexInternal(i);
            for (int j = 0; j < manifold->getNumContacts(); ++j) {
                const auto& point = manifold->getContactPoint(j);
                if (manifold->getBody0() == &ball || manifold->getBody1() == &ball) {
                    const bool ballFirst = manifold->getBody0() == &ball;
                    const auto* plate = ballFirst ? manifold->getBody1() : manifold->getBody0();
                    if (plate != donor) passed = false;
                    ballLoad += (ballFirst ? 1 : -1) * point.m_normalWorldOnB.x() * point.m_appliedImpulse;
                    continue;
                }
                const bool supportFirst = manifold->getBody0() == &support;
                const auto* plate = supportFirst ? manifold->getBody1() : manifold->getBody0();
                if (std::getenv("FOLD_TRACE") && (step == 6 || step == 7)) {
                    const auto pos = supportFirst ? point.getPositionWorldOnB() : point.getPositionWorldOnA();
                    const auto n = (supportFirst ? -1 : 1) * point.m_normalWorldOnB;
                    std::printf("trace step=%d donor=%d pos=%.12g,%.12g,%.12g n=%.12g,%.12g,%.12g load=%.12g gap=%.12g\n",
                                step, plate == donor, pos.x(), pos.y(), pos.z(), n.x(), n.y(), n.z(),
                                point.m_appliedImpulse, point.getDistance());
                }
                const auto load = (supportFirst ? -1 : 1) * point.m_normalWorldOnB.y() * point.m_appliedImpulse;
                if (plate == donor) donorLoad += load;
                else if (plate == receiver) receiverLoad += load;
                else passed = false;
            }
        }
        const double vy = tree.getJointVel(0);
        const double vx = tree.getJointVel(1);
        const double x = tree.getJointPos(1);
        const double verticalImpulse = donorLoad + receiverLoad;
        std::printf("support_transfer sign=%d step=%d x=%.12g donor=%.12g receiver=%.12g vy=%.12g vx=%.12g\n",
                    sign, step, x, donorLoad, receiverLoad, vy, vx);
        passed &= btFabs(verticalImpulse - 6 * (vy - previousHeightRate + 10 * dt)) < 1e-7;
        passed &= btFabs(verticalImpulse - 1) < 1e-6 && btFabs(vy) < 1e-7;
        if (midstep && step == 16) {
            // The axial slider is frictionless and has 2 kg of moving mass.
            // It travels freely until the inelastic stop, then stays at rest.
            const double flightTime = (sign - priorX) / priorVx;
            const double impulse = travelLimit.getAppliedImpulse(sign > 0 ? 1 : 0);
            const double energyChange = vx * vx - priorVx * priorVx;
            std::printf("midstep sign=%d priorX=%.12g flight_s=%.12g remaining_s=%.12g "
                        "x=%.12g vx=%.12g impulse=%.12g energyChange_J=%.12g\n",
                        sign, priorX, flightTime, dt - flightTime, x, vx, impulse, energyChange);
            passed &= btFabs(flightTime - dt * arrivalFraction) < 1e-12;
            passed &= btFabs(travelLimit.arrivalTime() - flightTime) < 1e-12;
            passed &= btFabs(x - sign) < 1e-10 && btFabs(vx) < 1e-9;
            passed &= btFabs(impulse - 2 * speed) < 1e-8;
            passed &= btFabs(energyChange + speed * speed) < 1e-8;
            if (sign * x > 1 + 1e-10) {
                // The physical assertion above has failed. Preserve the
                // first invalid state before attempting to install a hull.
                break;
            }
        } else if (step <= 16) {
            passed &= btFabs(x - initialX - sign * step / 16.) < 1e-10 && btFabs(vx - sign * speed) < 1e-9;
        } else if (step <= 18) {
            passed &= btFabs(x - sign) < 1e-10 && btFabs(vx) < 1e-9;
            const double limitImpulse = travelLimit.getAppliedImpulse(sign > 0 ? 1 : 0);
            if (step == 17) {
                const double expectedImpulse = midstep ? 0 : 2 * speed;
                passed &= btFabs(limitImpulse - expectedImpulse) < 1e-8;
            }
        } else {
            passed &= btFabs(vx + sign * .5) < 1e-9 && btFabs(x - priorX - dt * vx) < 1e-10;
        }
        first.refreshPair(world, second);
        // Audit after refreshing both shapes, including when the old short
        // hull has been retired. Reconstruct the witness independently from
        // the step-start slider and the straight plate's section axes.
        btVector3 historyLoad(0, 0, 0);
        for (const auto& sample : solved) {
            const auto leftEnd = sample.carrier == left.m_link ? -1 : priorX;
            const auto rightEnd = sample.carrier == left.m_link ? priorX : 1;
            const auto& c = sample.coordinate;
            const btVector3 point(leftEnd + c.fraction * (rightEnd - leftEnd),
                                  sectionHeight + c.height, c.width);
            passed &= point.distance(sample.materialPoint) < 1e-10;
            historyLoad += sample.normalImpulse + sample.frictionImpulse;
        }
        passed &= btFabs(historyLoad.y() - verticalImpulse) < 1e-8;
        passed &= btFabs(historyLoad.x() + ballLoad) < 1e-8;
        const int expectedShape = step >= 16 && step <= 18 ? EMPTY_SHAPE_PROXYTYPE : CONVEX_HULL_SHAPE_PROXYTYPE;
        passed &= donor->getCollisionShape()->getShapeType() == expectedShape;
        if (step == 1) passed &= donorLoad > .999999 && receiverLoad == 0;
        if (step >= 16) passed &= receiverLoad > .999999 && donorLoad == 0;
        if (checkOuterEnd) {
            std::printf("outer_end sign=%d impulseX=%.12g vx=%.12g\n", sign, ballLoad, ball.getLinearVelocity().x());
            passed &= btFabs(ballLoad - 2 * sign) < 1e-7 && btFabs(ball.getLinearVelocity().x()) < 1e-7;
        }
    }
    if (checkOuterEnd) world.removeRigidBody(&ball);
    if (wrapped) {
        passed &= static_cast<const btCompoundShape*>(receiver->getCollisionShape())->getNumChildShapes() == 1;
    } else {
        passed &= receiver->getCollisionShape()->getShapeType() == CONVEX_HULL_SHAPE_PROXYTYPE;
    }
    passed &= tree.getLinkMass(1) == 2 && tree.getLinkInertia(1) == inertia;
    world.removeMultiBodyConstraint(&travelLimit);
    world.removeCollisionObject(&right);
    world.removeCollisionObject(&left);
    world.removeRigidBody(&support);
    world.removeMultiBody(&tree);
    return passed;
}
}

int main(int argc, char** argv) {
    const bool installSuspension = argc == 2 && std::strcmp(argv[1], "--island-install") == 0;
    const bool beforeEdge = installSuspension || (argc == 2 && std::strcmp(argv[1], "--island-transfer") == 0);
    const bool island = beforeEdge || (argc == 2 && std::strcmp(argv[1], "--island-pressure") == 0);
    const bool wrapped = argc == 2 && std::strcmp(argv[1], "--faces") == 0;
    const bool midstep = argc == 2 && std::strcmp(argv[1], "--midstep") == 0;
    const bool installed = argc == 2 && std::strcmp(argv[1], "--installed") == 0;
    const bool loaded = installed || (argc == 2 && std::strcmp(argv[1], "--loaded") == 0);
    const bool atEndpoint = argc == 2 && std::strcmp(argv[1], "--loaded-endpoint") == 0;
    const bool trials = argc == 2 && std::strcmp(argv[1], "--phases") == 0;
    const bool order = argc == 2 && std::strcmp(argv[1], "--order") == 0;
    const bool slip = argc == 2 && std::strcmp(argv[1], "--patch-slip") == 0;
    const bool distributed = argc == 2 && std::strcmp(argv[1], "--distributed") == 0;
    const bool events = order || slip || distributed || (argc == 2 && std::strcmp(argv[1], "--events") == 0);
    if (argc > 1 && !island && !wrapped && !midstep && !loaded && !atEndpoint && !trials && !events) {
        return 2;
    }
    bool passed = true;
    for (int sign : {-1, 1}) {
        if (island) {
            for (int direction : {-1, 1}) {
                const auto scenario = installSuspension ? Scenario::InstalledSuspension : Scenario::IslandPressure;
                passed &= transfer(sign, scenario, beforeEdge ? .5 : .125, direction);
            }
        } else if (wrapped) {
            for (double fraction : {.5, .125, 0.}) {
                passed &= transfer(sign, Scenario::WrappedFaces, fraction);
            }
        } else if (loaded || atEndpoint || trials || events) {
            auto scenario = atEndpoint ? Scenario::EndpointControl : Scenario::LoadedArrival;
            if (installed) {
                scenario = Scenario::Installed;
            }
            if (events) {
                scenario = order ? Scenario::Order : Scenario::Events;
                if (slip) {
                    scenario = Scenario::PatchSlip;
                }
                if (distributed) {
                    scenario = Scenario::Distributed;
                }
            } else if (trials) {
                scenario = Scenario::TrialPhases;
            }
            for (int direction : {-1, 1}) {
                passed &= transfer(sign, scenario, .5, direction);
            }
        } else if (midstep) {
            for (double fraction : {.5, .125, .875}) {
                passed &= transfer(sign, Scenario::MidstepArrival, fraction);
            }
        } else {
            passed &= transfer(sign, Scenario::ExactArrival);
            passed &= transfer(sign, Scenario::OuterImpact);
        }
    }
    return passed ? 0 : 1;
}
