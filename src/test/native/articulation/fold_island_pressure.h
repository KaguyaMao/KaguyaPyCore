#pragma once

#include "finite_capture.h"
#include "implicit_spring.h"
#include "material_span_hull.h"
#include "fold_suspended_step.h"
#include "fold_installed_suspension_audit.h"
#include "rectangular_sliding_audit.h"
#include "../../../main/native/articulation/material_impulse_history.h"
#include <array>
#include <memory>

namespace material_surface {
// With the guide held vertically, the wheel sees gravity, two springs
// (capture and suspension), and their dampers. Backward Euler's exact
// energy identity includes its two nonnegative discretization losses.
inline double wheelEnergyDefect(double mass, double rest, double h, double q0, double v0, double q1, double v1) {
    const auto energy = [&](double q, double v) {
        return .5 * mass * v * v + 10 * mass * q + .5 * 600 * q * q + .5 * 300 * (q - rest) * (q - rest);
    };
    const double dq = q1 - q0;
    const double dv = v1 - v0;
    return energy(q1, v1) - energy(q0, v0) + h * (30 + 2) * v1 * v1
         + .5 * mass * dv * dv + .5 * (600 + 300) * dq * dq;
}

// At the sampled pose both spans have the same vertical displacement. Each
// wheel has its own slider, spring and finite attachment to the material
// guide. The independent vertical equations below eliminate the wheel rates.
inline bool auditIslandPressure(btMultiBodyDynamicsWorld& world, btMultiBody& material,
                                btRigidBody& support, const ContactCollider& left, const ContactCollider& right,
                                const SpanHull& first, const SpanHull& second, double supportSpeed, double dt,
                                SweptPrismaticLimit* installedLimit = nullptr) {
    const btVector3 zero(0, 0, 0);
    const btVector3 up(0, 1, 0);
    const btVector3 inertia(1, 1, 1);
    const auto initialFold = material.getJointPos(1);
    const auto identity = btQuaternion::getIdentity();
    const std::array<double, 2> mass{2, 3};
    const std::array<double, 2> rest{-.03125, -.0625};
    btMultiBody wheels(2, 1, inertia, true, false);
    btEmptyShape empty;
    for (int i = 0; i < 2; ++i) {
        const btVector3 offset(i == 0 ? -1 : 1, 0, 0);
        wheels.setupPrismatic(i, mass[i], inertia, -1, identity, up, offset, zero, true);
    }
    wheels.finalizeMultiDof();
    wheels.setBaseWorldTransform(material.getBaseWorldTransform());
    wheels.setLinearDamping(0);
    wheels.setAngularDamping(0);
    world.addMultiBody(&wheels);
    world.forwardKinematics();
    std::array<std::unique_ptr<btMultiBodyLinkCollider>, 2> colliders;
    std::array<std::unique_ptr<FiniteCapture>, 2> captures;
    std::array<std::unique_ptr<ImplicitSpring>, 2> springs;
    for (int i = 0; i < 2; ++i) {
        auto& collider = colliders[i];
        collider = std::make_unique<btMultiBodyLinkCollider>(&wheels, i);
        collider->setCollisionShape(&empty);
        collider->setWorldTransform(spanCarrierPose(wheels, i));
        wheels.getLink(i).m_collider = collider.get();
        world.addCollisionObject(collider.get(), btBroadphaseProxy::CharacterFilter, 0);
        const btVector3 offset(i == 0 ? -1 : 1, 0, 0);
        auto& capture = captures[i];
        capture = std::make_unique<FiniteCapture>(&material, 0, &wheels, i, offset, zero);
        capture->stiffness = 600;
        capture->damping = 30;
        capture->setMaxAppliedImpulse(5);
        world.addMultiBodyConstraint(capture.get());
        auto& spring = springs[i];
        spring = std::make_unique<ImplicitSpring>(&wheels, i);
        spring->stiffness = 300;
        spring->damping = 2;
        spring->restPosition = rest[i];
        spring->maxForce = 50;
        spring->finalizeMultiDof();
        world.addMultiBodyConstraint(spring.get());
    }
    auto pose = support.getWorldTransform();
    pose.getOrigin().setX(pose.getOrigin().x() + supportSpeed * dt);
    bool passed = true;
    // Each duration is an impulse-only candidate in the same 60 Hz input
    // interval. Neither the source clock nor its suspension state advances.
    for (const auto h : {dt / 2, dt}) {
        const auto phase = evaluateFoldPhase(&world, material, left, right, first, second, support, pose,
                btVector3(supportSpeed, 0, 0), world.getGravity(), world.getSolverInfo(), 1, -1, 1,
                initialFold, material.getJointVel(1), h);
        double predicted = 6 * 10 * h;
        const auto& attached = phase.attachments;
        passed &= attached.trees.size() == 1 && attached.impulses.size() == 4;
        for (int i = 0; i < 2; ++i) {
            const auto coupling = h * (30 + h * 600);
            const auto damping = h * (2 + h * 300);
            const auto rate = h * (-10 * mass[i] + 300 * rest[i]) / (mass[i] + coupling + damping);
            const auto reaction = -coupling * rate;
            predicted += reaction;
            passed &= btFabs(attached.trees.at(0).velocities.at(6 + i) - rate) < 2e-7;
            passed &= btFabs(attached.impulses.at(2 * i).values.at(1) - reaction) < 2e-7;
            passed &= btFabs(attached.impulses.at(2 * i + 1).values.at(0) - (h * 300 * rest[i] - damping * rate)) < 2e-7;
            passed &= wheels.getJointVel(i) == 0 && wheels.getJointPos(i) == 0;
        }
        double normal = 0;
        for (const auto& w : phase.witnesses) {
            normal += w.normalImpulse.y();
        }
        passed &= btFabs(normal - predicted) < 2e-7;
        passed &= material.getJointPos(1) == initialFold && !(support.getWorldTransform() == pose);
        std::printf("attached_phase h=%.12g actual=%.12g oracle=%.12g updates=%d pass=%d\n",
                    h, normal, predicted, phase.iterations, passed);
    }
    const double boundary = std::copysign(1., material.getJointVel(1));
    auto sample = [&](double time, double x, double rate, double duration, int updates,
                      const AttachmentResult* initial, bool impact, std::optional<double> slidingRate) {
        auto at = support.getWorldTransform();
        at.getOrigin().setX(at.getOrigin().x() + time * supportSpeed);
        auto settings = world.getSolverInfo();
        settings.m_numIterations = updates;
        return evaluateFoldPhase(&world, material, left, right, first, second, support, at,
                btVector3(supportSpeed, 0, 0), world.getGravity(), settings, 1, -1, 1, x, rate, duration, false, !impact, initial, impact, slidingRate);
    };
    std::optional<SuspendedFoldStep> accepted;
    try {
        const FoldMotion start{0, initialFold, material.getJointVel(1)};
        btVector3 low, high;
        support.getAabb(low, high);
        const double edge = start.velocity > 0 ? low.x() : high.x();
        auto result = suspendedFoldToStop(start, -1, 1, edge, supportSpeed, 2, dt, 20, sample);
        const auto& arrival = result.stop;
        double h = arrival.state.time;
        double normal = 0;
        double expected = 0;
        std::array<double, 2> displacements{};
        std::array<double, 2> rates{};
        auto phaseStart = start;
        auto auditArrival = [&](const FoldArrival& event, double target) {
            const double duration = event.state.time - phaseStart.time;
            expected = 60 * duration;
            for (int i = 0; i < 2; ++i) {
                const double before = displacements[i];
                const double coupling = duration * (30 + duration * 600);
                const double damping = duration * (2 + duration * 300);
                const double force = -10 * mass[i] - 600 * before + 300 * (rest[i] - before);
                const double rate = (mass[i] * rates[i] + duration * force) / (mass[i] + coupling + damping);
                expected -= duration * 600 * before + coupling * rate;
                displacements[i] += duration * rate;
                passed &= btFabs(wheelEnergyDefect(mass[i], rest[i], duration, before, rates[i], displacements[i], rate)) < 1e-12;
                rates[i] = rate;
                const auto& tree = event.impulses.attachments.trees.at(0);
                passed &= btFabs(tree.velocities.at(6 + i) - rate) < 1e-10;
                passed &= btFabs(tree.positions.at(i) - displacements[i]) < 1e-12;
            }
            normal = 0;
            double impulse = 0;
            const double begin = std::max(-1., low.x() + event.sampleTime * supportSpeed);
            const double end = std::min(1., high.x() + event.sampleTime * supportSpeed);
            for (const auto& w : event.impulses.witnesses) {
                normal += w.normalImpulse.y();
                const double outer = w.carrier == left.m_link ? -1 : 1;
                const auto traction = rectangularSlidingTraction(begin, end, outer, event.sampleCoordinate,
                        supportSpeed, phaseStart.velocity, event.state.velocity, .2 * expected / (end - begin));
                const auto& applied = w.traction.value();
                passed &= btFabs(w.frictionImpulse.x() - traction.impulse) < 1e-10;
                passed &= btFabs(applied.jointImpulse - traction.jointImpulse) < 1e-10;
                passed &= btFabs(applied.relativeWork - traction.relativeWork) < 1e-10;
                std::vector<MaterialImpulse> history;
                w.appendHistory(history);
                double pointImpulse = 0;
                double tangential = 0;
                double supportLoad = 0;
                for (const auto& point : history) {
                    const bool first = point.carrier == left.m_link;
                    const double weight = first ? point.coordinate.fraction : 1 - point.coordinate.fraction;
                    const double x = outer + weight * (event.sampleCoordinate - outer);
                    passed &= btFabs(x - point.materialPoint.x()) < 1e-12;
                    passed &= (point.materialPoint - point.otherPoint).length() < 1e-12;
                    passed &= x >= begin - 1e-12 && x <= end + 1e-12;
                    pointImpulse += weight * point.frictionImpulse.x();
                    tangential += point.frictionImpulse.x();
                    supportLoad += point.normalImpulse.y();
                }
                passed &= btFabs(pointImpulse - applied.jointImpulse) < 1e-10;
                passed &= btFabs(tangential - traction.impulse) < 1e-10;
                passed &= btFabs(supportLoad - w.normalImpulse.y()) < 1e-10;
                impulse += applied.jointImpulse;
            }
            passed &= btFabs(normal - expected) < 1e-10;
            passed &= btFabs(2 * (event.state.velocity - phaseStart.velocity) - impulse) < 1e-10;
            passed &= btFabs(phaseStart.coordinate + duration * (phaseStart.velocity + event.state.velocity) / 2 - target) < 1e-12;
            phaseStart = event.state;
        };
        if (result.entrance) {
            auditArrival(*result.entrance, edge + result.entrance->state.time * supportSpeed);
        }
        auditArrival(arrival, boundary);
        const auto restTime = dt - h;
        const auto& atStop = arrival.impulses.attachments;
        const auto& impact = result.afterArrival.value().impact;
        passed &= btFabs(impact.jointVelocity) < 1e-10;
        passed &= btFabs(impact.lowerImpulse - impact.upperImpulse + 2 * arrival.state.velocity) < 1e-10;
        passed &= impact.attachments.impulses.empty();
        passed &= impact.attachments.trees.at(0).positions == atStop.trees.at(0).positions;
        passed &= impact.attachments.trees.at(0).velocities == atStop.trees.at(0).velocities;
        for (const auto& witness : impact.witnesses) {
            passed &= witness.normalImpulse.length() < 1e-10 && witness.frictionImpulse.length() < 1e-10;
        }
        const auto& remainder = result.afterArrival.value().remainder;
        const auto& tail = remainder.phase;
        const bool holds = boundary * supportSpeed > 0;
        passed &= holds ? remainder.state.coordinate == boundary && remainder.state.velocity == 0 :
                         boundary * remainder.state.coordinate < 1 && boundary * remainder.state.velocity < 0;
        const double midTime = h + restTime / 2;
        const double supportX = support.getWorldTransform().getOrigin().x() + midTime * supportSpeed;
        const double a = std::max(-1., supportX - .125);
        const double b = std::min(1., supportX + .125);
        double tailAxial = remainder.stopImpulse;
        double work = 0;
        for (const auto& w : tail.witnesses) {
            const double outer = w.carrier == left.m_link ? -1 : 1;
            const double weight = (w.materialPoint.x() - outer) / (remainder.sampleCoordinate - outer);
            tailAxial += weight * w.frictionImpulse.x();
            work += w.traction.value().relativeWork + w.frictionImpulse.x() * supportSpeed;
            passed &= btFabs(w.traction.value().jointImpulse - weight * w.frictionImpulse.x()) < 1e-10;
        }
        passed &= btFabs(tailAxial - 2 * remainder.state.velocity) < 1e-10;
        passed &= btFabs(work - remainder.state.velocity * remainder.state.velocity) < 1e-10;
        double tailLoad = 0;
        for (const auto& w : tail.witnesses) {
            tailLoad += w.normalImpulse.y();
        }
        double tailExpected = 60 * restTime;
        for (int i = 0; i < 2; ++i) {
            const double v0 = atStop.trees.at(0).velocities.at(6 + i);
            const double q0 = displacements[i];
            passed &= btFabs(atStop.trees.at(0).positions.at(i) - q0) < 1e-12;
            const double cap = restTime * (30 + restTime * 600);
            const double damp = restTime * (2 + restTime * 300);
            const double force = -10 * mass[i] - 600 * q0 + 300 * (rest[i] - q0);
            const double v1 = (mass[i] * v0 + restTime * force) / (mass[i] + cap + damp);
            tailExpected -= restTime * 600 * q0 + cap * v1;
            passed &= btFabs(tail.attachments.trees.at(0).velocities.at(6 + i) - v1) < 1e-10;
            passed &= btFabs(tail.attachments.trees.at(0).positions.at(i) - q0 - restTime * v1) < 1e-12;
            const auto& end = tail.attachments.trees.at(0);
            passed &= btFabs(wheelEnergyDefect(mass[i], rest[i], restTime, q0, v0,
                                               end.positions.at(i), end.velocities.at(6 + i))) < 1e-12;
            passed &= wheels.getJointPos(i) == 0 && wheels.getJointVel(i) == 0;
        }
        passed &= btFabs(tailLoad - tailExpected) < 1e-10;
        for (const auto& w : tail.witnesses) {
            const double lo = w.carrier == left.m_link ? -1 : remainder.sampleCoordinate;
            const double hi = w.carrier == left.m_link ? remainder.sampleCoordinate : 1;
            const double fraction = std::max(0., std::min(b, hi) - std::max(a, lo)) / (b - a);
            passed &= btFabs(w.normalImpulse.y() - fraction * tailExpected) < 1e-10;
        }
        std::printf("continued_slide q=%.15g v=%.15g limit=%.15g totalUpdates=%d pass=%d\n",
                    remainder.state.coordinate, remainder.state.velocity, remainder.stopImpulse, result.updates, passed);
        std::printf("suspended_impact stop=%.15g rate=%.15g updates=%d\n",
                    impact.lowerImpulse - impact.upperImpulse, impact.jointVelocity, impact.iterations);
        std::printf("continued_wheels load=%.15g oracle=%.15g updates=%d pass=%d\n",
                    tailLoad, tailExpected, tail.iterations, passed);
        std::printf("attached_arrival h=%.15g normal=%.15g oracle=%.15g pass=%d\n", h, normal, expected, passed);
        accepted.emplace(std::move(result));
    } catch (const std::domain_error& error) {
        std::printf("attached_arrival rejected: %s\n", error.what());
        passed = false;
    }
    support.getMotionState()->setWorldTransform(pose);
    if (installedLimit) {
        if (accepted) {
            passed &= auditInstalledSuspension(world, material, wheels, support, *installedLimit,
                                               captures, springs, *accepted, dt);
        }
    } else {
    std::vector<MaterialImpulse> samples;
    {
        MaterialImpulseHistory history(material, samples);
        // This control audits a single frozen contact configuration's
        // pressure partition. The event case above audits moving geometry.
        world.btMultiBodyDynamicsWorld::stepSimulation(dt, 0, dt);
    }
    // The grounded guide has zero vertical rate. At the wheel, capture and
    // spring velocity coefficients add to its mass in the implicit equation.
    double expectedTotal = 6 * 10 * dt;
    for (int i = 0; i < 2; ++i) {
        const auto captureCoeff = dt * (30 + dt * 600);
        const auto springCoeff = dt * (2 + dt * 300);
        const auto freeImpulse = dt * (-10 * mass[i] + 300 * rest[i]);
        const auto rate = freeImpulse / (mass[i] + captureCoeff + springCoeff);
        const auto capture = -captureCoeff * rate;
        const auto spring = dt * 300 * rest[i] - springCoeff * rate;
        expectedTotal += capture;
        passed &= btFabs(rate - wheels.getJointVel(i)) < 2e-7;
        passed &= btFabs(capture - captures[i]->getAppliedImpulse(1)) < 2e-7;
        passed &= btFabs(spring - springs[i]->getAppliedImpulse(0)) < 2e-7;
    }
    std::array<double, 2> loads{};
    for (const auto& sample : samples) {
        loads.at(sample.carrier) += sample.normalImpulse.y();
    }
    const auto start = std::max(-1., pose.getOrigin().x() - .125);
    const auto end = std::min(1., pose.getOrigin().x() + .125);
    const auto leftFraction = std::clamp((initialFold - start) / (end - start), 0., 1.);
    const auto expectedLeft = leftFraction * expectedTotal;
    passed &= btFabs(material.getJointVel(0)) < 2e-7;
    passed &= btFabs(loads[0] + loads[1] - expectedTotal) < 2e-7;
    std::printf("island total=%.12g expected=%.12g wheel_balance=%d left=%.12g area_load=%.12g right=%.12g\n",
                loads[0] + loads[1], expectedTotal, passed, loads[0], expectedLeft, loads[1]);
    passed &= btFabs(loads[0] - expectedLeft) < 2e-7;
    }
    for (int i = 1; i >= 0; --i) {
        world.removeMultiBodyConstraint(springs[i].get());
        world.removeMultiBodyConstraint(captures[i].get());
        world.removeCollisionObject(colliders[i].get());
        wheels.getLink(i).m_collider = nullptr;
    }
    world.removeMultiBody(&wheels);
    return passed;
}
} // namespace material_surface
