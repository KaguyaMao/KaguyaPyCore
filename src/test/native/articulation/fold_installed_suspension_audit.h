#pragma once

#include "fold_suspended_step.h"
#include "fold_surface_state.h"
#include "../../../main/native/articulation/swept_prismatic_limit.h"
#include <array>
#include <cstdio>

namespace material_surface {
inline std::vector<btScalar> suspendedFoldSnapshot(btMultiBodyDynamicsWorld& world, const btMultiBody& material,
                                                  const btRigidBody& support) {
    auto values = foldSurfaceState(*world.getDispatcher(), *material.getLinkCollider(0), *material.getLinkCollider(1));
    for (auto i = 0; i < world.getNumMultibodies(); ++i) {
        const auto& tree = *world.getMultiBody(i);
        for (auto link = 0; link < tree.getNumLinks(); ++link) {
            values.push_back(tree.getJointPos(link));
        }
        const auto* v = tree.getVelocityVector();
        values.insert(values.end(), v, v + 6 + tree.getNumDofs());
    }
    for (auto i = 0; i < world.getNumMultiBodyConstraints(); ++i) {
        auto& c = *world.getMultiBodyConstraint(i);
        for (int row = 0; row < c.getNumRows(); ++row) {
            values.push_back(c.getAppliedImpulse(row));
        }
    }
    for (const auto& v : {support.getWorldTransform().getOrigin(),
                          support.getInterpolationWorldTransform().getOrigin(), support.getLinearVelocity()}) {
        values.insert(values.end(), {v.x(), v.y(), v.z()});
    }
    return values;
}

inline bool checkSuspendedFoldRejection(btMultiBodyDynamicsWorld& world, btMultiBody& material,
                                        const btRigidBody& support, SweptPrismaticLimit& limit, double dt) {
    const auto before = suspendedFoldSnapshot(world, material, support);
    const auto maxImpulse = limit.getMaxAppliedImpulse();
    limit.setMaxAppliedImpulse(1);
    bool rejected = false;
    std::vector<MaterialImpulse> rejectedLoads;
    {
        MaterialImpulseHistory history(material, rejectedLoads);
        try {
            world.stepSimulation(dt, 0, dt);
        } catch (const std::domain_error& error) {
            rejected = std::string_view(error.what()) == "Guided fold exceeds stop impulse bound";
            if (!rejected) {
                std::printf("suspended rejection reason: %s\n", error.what());
            }
        }
    }
    limit.setMaxAppliedImpulse(maxImpulse);
    const bool unchanged = before == suspendedFoldSnapshot(world, material, support);
    std::printf("suspended_rejected=%d unchanged_fields=%zu history=%zu\n",
                rejected, unchanged ? before.size() : 0, rejectedLoads.size());
    return rejected && unchanged && rejectedLoads.empty();
}

inline std::array<double, 2> installedNormalLoads(const std::vector<MaterialImpulse>& history) {
    std::array<double, 2> loads{};
    for (const auto& point : history) {
        loads.at(point.carrier) += point.normalImpulse.y();
    }
    return loads;
}

inline double installedFoldImpulse(const std::vector<MaterialImpulse>& history) {
    double impulse = 0;
    for (const auto& point : history) {
        const auto weight = point.carrier == 0 ? point.coordinate.fraction : 1 - point.coordinate.fraction;
        impulse += weight * point.frictionImpulse.x();
    }
    return impulse;
}

inline bool checkInstalledHulls(const btMultiBody& material, bool holds, int donor) {
    for (int link = 0; link < 2; ++link) {
        const auto* compound = dynamic_cast<const btCompoundShape*>(material.getLinkCollider(link)->getCollisionShape());
        const int expectedCount = holds && link == donor ? 0 : 1;
        if (!compound || compound->getNumChildShapes() != expectedCount) {
            return false;
        }
    }
    return true;
}

// The second step starts with the installed wheel displacement and velocity,
// including spring preload. The guide is still supported over the interval.
inline bool auditSuspendedContinuation(btMultiBodyDynamicsWorld& world, btMultiBody& material,
                                       const btMultiBody& wheels, btRigidBody& support, SweptPrismaticLimit& limit,
                                       const std::array<std::unique_ptr<FiniteCapture>, 2>& captures,
                                       const std::array<std::unique_ptr<ImplicitSpring>, 2>& springs,
                                       const btVector3& supportDisplacement, bool holds, int donor, double dt) {
    const auto q0 = material.getJointPos(1);
    const auto v0 = material.getJointVel(1);
    std::array<double, 2> qWheel{wheels.getJointPos(0), wheels.getJointPos(1)};
    std::array<double, 2> vWheel{wheels.getJointVel(0), wheels.getJointVel(1)};
    auto pose = support.getWorldTransform();
    pose.getOrigin() += supportDisplacement;
    support.getMotionState()->setWorldTransform(pose);
    std::vector<MaterialImpulse> history;
    {
        MaterialImpulseHistory observer(material, history);
        try {
            world.stepSimulation(dt, 0, dt);
        } catch (const std::exception& error) {
            std::printf("suspended continuation rejected: %s\n", error.what());
            return false;
        }
    }
    const auto rate = material.getJointVel(1);
    const auto position = material.getJointPos(1);
    const auto stopImpulse = limit.getAppliedImpulse(0) - limit.getAppliedImpulse(1);
    const auto loads = installedNormalLoads(history);
    const auto sign = donor == 0 ? -1 : 1;
    bool passed = holds ? position == q0 && rate == 0 : sign * position < sign * q0 && sign * rate < 0;
    passed &= btFabs(position - q0 - dt * (v0 + rate) / 2) < 1e-12;
    passed &= btFabs(material.getLinkMass(1) * (rate - v0) - stopImpulse - installedFoldImpulse(history)) < 1e-10;
    passed &= checkInstalledHulls(material, holds, donor);
    passed &= btFabs(material.getJointVel(0)) < 1e-10;
    passed &= loads[1 - donor] > 0 && (holds ? loads[donor] == 0 : loads[donor] > 0);

    const auto gravity = world.getGravity().y();
    auto expectedTotal = -dt * gravity * (material.getLinkMass(0) + material.getLinkMass(1));
    for (int i = 0; i < 2; ++i) {
        auto& capture = *captures[i];
        auto& spring = *springs[i];
        const auto mass = wheels.getLinkMass(i);
        const auto cap = dt * (capture.damping + dt * capture.stiffness);
        const auto damp = dt * (spring.damping + dt * spring.stiffness);
        const auto springForce = spring.stiffness * (*spring.restPosition - qWheel[i]);
        const auto captureForce = -capture.stiffness * qWheel[i];
        const auto velocity = (mass * vWheel[i] + dt * (mass * gravity + springForce + captureForce)) /
                              (mass + cap + damp);
        const auto captureImpulse = dt * captureForce - cap * velocity;
        const auto springImpulse = dt * springForce - damp * velocity;
        expectedTotal += captureImpulse;
        passed &= btFabs(wheels.getJointVel(i) - velocity) < 1e-10;
        passed &= btFabs(wheels.getJointPos(i) - qWheel[i] - dt * velocity) < 1e-12;
        passed &= btFabs(capture.getAppliedImpulse(1) - captureImpulse) < 1e-10;
        passed &= btFabs(spring.getAppliedImpulse(0) - springImpulse) < 1e-10;
    }
    passed &= btFabs(loads[0] + loads[1] - expectedTotal) < 1e-10;
    std::printf("suspended_next q=%.15g v=%.15g load=(%.15g, %.15g) expected_total=%.15g pass=%d\n",
                position, rate, loads[0], loads[1], expectedTotal, passed);
    return passed;
}

inline bool auditInstalledSuspension(btMultiBodyDynamicsWorld& world, btMultiBody& material,
                                     const btMultiBody& wheels, btRigidBody& support, SweptPrismaticLimit& limit,
                                     const std::array<std::unique_ptr<FiniteCapture>, 2>& captures,
                                     const std::array<std::unique_ptr<ImplicitSpring>, 2>& springs,
                                     const SuspendedFoldStep& trial, double dt) {
    world.performDiscreteCollisionDetection();
    if (!checkSuspendedFoldRejection(world, material, support, limit, dt)) {
        return false;
    }
    const auto initialRate = material.getJointVel(1);
    btTransform target;
    support.getMotionState()->getWorldTransform(target);
    const auto supportDisplacement = target.getOrigin() - support.getWorldTransform().getOrigin();
    std::vector<MaterialImpulse> samples;
    {
        MaterialImpulseHistory history(material, samples);
        world.stepSimulation(dt, 0, dt);
    }

    const auto& after = trial.afterArrival.value();
    const auto& remainder = after.remainder;
    const auto& targetWheels = remainder.phase.attachments.trees.at(0);
    const auto expectedLower = after.impact.lowerImpulse + std::max(0., remainder.stopImpulse);
    const auto expectedUpper = after.impact.upperImpulse + std::max(0., -remainder.stopImpulse);
    const auto cap = limit.getAppliedImpulse(0) - limit.getAppliedImpulse(1);
    std::array<double, 2> expectedLoad{};
    auto sumPhase = [&](const ContactPhaseResult& phase) {
        for (const auto& witness : phase.witnesses) {
            expectedLoad.at(witness.carrier) += witness.normalImpulse.y();
        }
    };
    if (trial.entrance) {
        sumPhase(trial.entrance->impulses);
    }
    sumPhase(trial.stop.impulses);
    sumPhase(after.impact);
    sumPhase(remainder.phase);

    const auto installedLoad = installedNormalLoads(samples);
    const auto axialImpulse = installedFoldImpulse(samples);
    bool passed = btFabs(material.getJointPos(1) - remainder.state.coordinate) < 1e-12
               && btFabs(material.getJointVel(1) - remainder.state.velocity) < 1e-10
               && btFabs(material.getJointVel(0)) < 1e-10
               && btFabs(limit.getAppliedImpulse(0) - expectedLower) < 1e-10
               && btFabs(limit.getAppliedImpulse(1) - expectedUpper) < 1e-10
               && btFabs(2 * (material.getJointVel(1) - initialRate) - cap - axialImpulse) < 1e-10;
    for (int i = 0; i < 2; ++i) {
        const auto wheelImpulse = captures[i]->getAppliedImpulse(1) + springs[i]->getAppliedImpulse(0);
        passed &= btFabs(wheels.getJointPos(i) - targetWheels.positions.at(i)) < 1e-12;
        passed &= btFabs(wheels.getJointVel(i) - targetWheels.velocities.at(6 + i)) < 1e-10;
        passed &= btFabs(wheels.getLinkMass(i) * (wheels.getJointVel(i) - dt * world.getGravity().y()) -
                        wheelImpulse) < 1e-10;
        passed &= btFabs(installedLoad[i] - expectedLoad[i]) < 1e-10;
    }
    const int donor = initialRate > 0 ? 1 : 0;
    const bool holds = remainder.stopImpulse != 0;
    passed &= checkInstalledHulls(material, holds, donor);
    std::printf("suspended_installed q=%.15g expected=%.15g v=%.15g expected=%.15g "
                "load=(%.15g, %.15g) expected=(%.15g, %.15g) wheels=(%.15g, %.15g) pass=%d\n",
                material.getJointPos(1), remainder.state.coordinate, material.getJointVel(1), remainder.state.velocity,
                installedLoad[0], installedLoad[1], expectedLoad[0], expectedLoad[1],
                wheels.getJointVel(0), wheels.getJointVel(1), passed);
    return auditSuspendedContinuation(world, material, wheels, support, limit, captures, springs,
                                      supportDisplacement, holds, donor, dt) && passed;
}
} // namespace material_surface
