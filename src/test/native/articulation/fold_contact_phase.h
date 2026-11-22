#pragma once

#include <unordered_set>

#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraintSolver.h"
#include "BulletDynamics/Featherstone/btMultiBodyJointLimitConstraint.h"
#include "../../../main/native/articulation/inertia_snapshot.h"
#include "material_span_hull.h"
#include "fold_phase_attachments.h"
#include "fold_phase_response.h"
#include "phase_sliding_response.h"
#include "../../../main/native/articulation/material_pressure.h"
#include "material_face_patch.h"
#include "../../../main/native/articulation/material_impulse_history.h"
#include "distributed_patch_friction.h"

namespace material_surface {

class PhaseContactSolver final : public btMultiBodyConstraintSolver {
public:
    PhaseContactSolver(bool reverse, bool separateTraction, std::optional<btVector3> supportNormal, bool impact)
        : reverseManifolds(reverse), normalOnly(separateTraction), supportNormal(supportNormal), impact(impact) {}

private:
    void installImpulse(btMultiBodySolverConstraint& row, btScalar impulse) {
        const auto lower = row.m_lowerLimit;
        const auto upper = row.m_upperLimit;
        row.m_lowerLimit = impulse;
        row.m_upperLimit = impulse;
        resolveSingleConstraintRowGeneric(row);
        row.m_lowerLimit = lower;
        row.m_upperLimit = upper;
    }

    void distributePressure(btPersistentManifold** manifolds, int count) {
        MaterialPressureGroups groups;
        auto& rows = m_multiBodyNormalContactConstraints;
        // Transverse dot products of the verified guide's normal rows
        // can differ by roundoff after rotation.
        const btScalar roundoff = supportNormal ? 64 * std::numeric_limits<btScalar>::epsilon() : 0;
        MaterialPressureGroups::prepare(manifolds, count, rows, m_data, roundoff);
        MaterialPressureGroups::distribute(rows, [&](auto& row, btScalar impulse) {
            installImpulse(row, impulse);
        });
    }

protected:
    void convertContacts(btPersistentManifold** manifolds, int count, const btContactSolverInfo& info) override {
        for (int i = 0; i < count; ++i) {
            auto& manifold = *manifolds[i];
            if (manifold.getNumContacts() != 1) {
                continue;
            }
            const auto* a = manifold.getBody0();
            const auto* b = manifold.getBody1();
            const bool plateFirst = dynamic_cast<const ContactCollider*>(a) != nullptr;
            if (!plateFirst && !dynamic_cast<const ContactCollider*>(b)) {
                continue;
            }
            const auto& plate = plateFirst ? *a : *b;
            const auto& support = plateFirst ? *b : *a;
            auto& point = manifold.getContactPoint(0);
            const auto normal = plateFirst ? point.m_normalWorldOnB : -point.m_normalWorldOnB;
            // A GJK witness at a tangency can have an ill-conditioned
            // separation direction. The guide supplies a candidate normal.
            // The overlapping faces must independently certify it.
            const auto intersection = intersectMaterialFaces(plate, support, supportNormal.value_or(normal));
            const auto& patch = intersection.patch;
            if (supportNormal && intersection.coplanar && !patch) {
                // In this phase both hulls stay on opposite sides of the
                // common plane. A disjoint footprint has no normal load.
                manifold.clearManifold();
                continue;
            }
            if (!patch || !support.isStaticOrKinematicObject()) {
                continue;
            }
            point.m_normalWorldOnB = plateFirst ? patch->normal : -patch->normal;
            point.m_positionWorldOnA = patch->center;
            point.m_positionWorldOnB = patch->center;
            point.m_localPointA = a->getWorldTransform().invXform(patch->center);
            point.m_localPointB = b->getWorldTransform().invXform(patch->center);
            point.setDistance(0);
        }
        if (!reverseManifolds || count < 2) {
            btMultiBodyConstraintSolver::convertContacts(manifolds, count, info);
        } else {
            std::vector<btPersistentManifold*> order(manifolds, manifolds + count);
            std::reverse(order.begin(), order.end());
            btMultiBodyConstraintSolver::convertContacts(order.data(), count, info);
        }
        if (normalOnly) {
            for (int i = 0; i < m_multiBodyFrictionContactConstraints.size(); ++i) {
                auto& row = m_multiBodyFrictionContactConstraints[i];
                if ((row.m_multiBodyA && ContactCollider::lookup(*row.m_multiBodyA, row.m_linkA)) ||
                    (row.m_multiBodyB && ContactCollider::lookup(*row.m_multiBodyB, row.m_linkB))) {
                    row.m_friction = 0;
                }
            }
        }
    }

    btScalar solveSingleIteration(int iteration, btCollisionObject** bodies, int bodyCount,
            btPersistentManifold** manifolds, int manifoldCount, btTypedConstraint** constraints,
            int constraintCount, const btContactSolverInfo& info, btIDebugDraw* debug) override {
        bool normalBatch = normalOnly &&
                m_tmpSolverNonContactConstraintPool.size() == 0 && m_tmpSolverContactConstraintPool.size() == 0 &&
                m_multiBodyTorsionalFrictionContactConstraints.size() == 0 && m_multiBodySpinningFrictionContactConstraints.size() == 0;
        for (int i = 0; normalBatch && i < m_multiBodyFrictionContactConstraints.size(); ++i) {
            normalBatch = m_multiBodyFrictionContactConstraints[i].m_friction == 0;
        }
        if (iteration == 0 && normalBatch && m_multiBodyNonContactConstraints.size() > 0) {
            std::vector<btMultiBodySolverConstraint*> rows;
            for (auto* pool : {&m_multiBodyNonContactConstraints, &m_multiBodyNormalContactConstraints}) {
                for (int i = 0; i < pool->size(); ++i) {
                    rows.push_back(&(*pool)[i]);
                }
            }
            if (sliding) {
                const btScalar roundoff = supportNormal ? 64 * std::numeric_limits<btScalar>::epsilon() : 0;
                sliding->assemble(manifolds, manifoldCount, m_multiBodyNormalContactConstraints, rows, m_data, roundoff);
            }
            int updates = 0;
            const auto impulses = phaseBlockCandidate(rows, m_data, info.m_numIterations, updates);
            if (std::getenv("FOLD_TRACE")) {
                std::printf("phase block=%d rows=%zu updates=%d\n", bool(impulses), rows.size(), updates);
            }
            if (impulses) {
                for (size_t i = 0; i < rows.size(); ++i) {
                    installImpulse(*rows[i], (*impulses)[i]);
                }
                distributePressure(manifolds, manifoldCount);
                if (sliding) {
                    std::vector<btScalar> response(6 + sliding->tree.getNumDofs());
                    for (auto& column : sliding->columns) {
                        const auto load = column.normal->m_appliedImpulse;
                        for (size_t k = 0; k < response.size(); ++k) {
                            response[k] += load * column.velocityPerNormal[k];
                        }
                        column.applied = sliding->installed(column);
                        column.normal = nullptr;
                    }
                    applyDeltaVee(response.data(), 1, sliding->velocityIndex, int(response.size()));
                    sliding->tree.applyDeltaVeeMultiDof2(response.data(), 1);
                }
                verifyPhaseInstallation(rows, m_data);
                blockExtraUpdates += updates - 1; // Bullet accounts for this invocation.
                return 0;
            }
            if (sliding) {
                throw std::domain_error("Sliding block has no verified normal solution");
            }
            blockExtraUpdates += updates;
        }
        if (iteration + blockExtraUpdates >= info.m_numIterations) {
            throw std::domain_error("Suspended contact phase exhausted shared update budget");
        }
        const auto residual = btMultiBodyConstraintSolver::solveSingleIteration(iteration, bodies, bodyCount,
                manifolds, manifoldCount, constraints, constraintCount, info, debug);
        if (impact && residual > 0 && impactEquationsSatisfied(info)) {
            return 0;
        }
        if (normalBatch && supportNormal && m_multiBodyNonContactConstraints.size() == 0) {
            distributePressure(manifolds, manifoldCount);
            std::vector<btMultiBodySolverConstraint*> rows;
            for (int i = 0; i < m_multiBodyNormalContactConstraints.size(); ++i) {
                rows.push_back(&m_multiBodyNormalContactConstraints[i]);
            }
            verifyPhaseInstallation(rows, m_data);
            // The installed equations certify convergence. The stock
            // iteration reports its last impulse change, even at roundoff.
            return 0;
        }
        return residual;
    }

public:
    int blockExtraUpdates = 0;
    PhaseSlidingResponse* sliding = nullptr;

private:
    bool impactEquationsSatisfied(const btContactSolverInfo& info) const {
        if (m_tmpSolverNonContactConstraintPool.size() || m_tmpSolverContactConstraintPool.size() ||
            m_tmpSolverContactFrictionConstraintPool.size() || m_tmpSolverContactRollingFrictionConstraintPool.size() ||
            m_multiBodyTorsionalFrictionContactConstraints.size() || m_multiBodySpinningFrictionContactConstraints.size()) {
            return false;
        }
        for (const auto* pool : {&m_multiBodyNonContactConstraints, &m_multiBodyNormalContactConstraints}) {
            for (int i = 0; i < pool->size(); ++i) {
                if (!phaseBoundSatisfied((*pool)[i], m_data)) {
                    return false;
                }
            }
        }
        const auto& friction = m_multiBodyFrictionContactConstraints;
        if (friction.size() == 0) {
            return true;
        }
        if (!(info.m_solverMode & SOLVER_USE_2_FRICTION_DIRECTIONS) ||
            (info.m_solverMode & SOLVER_DISABLE_IMPLICIT_CONE_FRICTION) || friction.size() % 2 != 0) {
            return false;
        }
        for (int i = 0; i < friction.size(); i += 2) {
            const auto& first = friction[i];
            const auto& second = friction[i + 1];
            const auto normal = first.m_frictionIndex;
            if (normal < 0 || normal >= m_multiBodyNormalContactConstraints.size() ||
                normal != second.m_frictionIndex ||
                !phaseFrictionSatisfied(first, second, m_multiBodyNormalContactConstraints[normal].m_appliedImpulse, m_data)) {
                return false;
            }
        }
        return true;
    }

    bool reverseManifolds;
    bool normalOnly;
    std::optional<btVector3> supportNormal;
    bool impact;
};

// Impulse evaluation at one supplied configuration. No position integration
// or accumulator update occurs, including for the prescribed support.
class ContactPhaseWorld final : public btMultiBodyDynamicsWorld {
public:
    using btMultiBodyDynamicsWorld::btMultiBodyDynamicsWorld;

    void impulses(btScalar duration, bool impact) {
        if (!(duration > 0) || !std::isfinite(duration)) {
            throw std::invalid_argument("Contact phase requires positive finite duration");
        }
        if (!impact) {
            applyGravity();
        }
        performDiscreteCollisionDetection();
        calculateSimulationIslands();
        auto& info = getSolverInfo();
        if (impact) {
            // Zero-time ABA prepares inverse inertia without applying a
            // finite-duration external load. The callback retains &info.
            info.m_timeStep = 0;
            solveExternalForces(info);
            info.m_timeStep = duration; // only normalizes Bullet row feedback
            info.m_erp = 0;
            info.m_erp2 = 0;
            info.m_splitImpulse = false;
            buildIslands();
            solveInternalConstraints(info);
        } else {
            info.m_timeStep = duration;
            solveConstraints(info);
        }
    }
};

struct PhaseWitness {
    int carrier;
    Coordinates coordinate;
    btVector3 materialPoint;
    btVector3 supportPoint;
    btVector3 normalImpulse;
    btVector3 frictionImpulse;
    btVector3 normal;
    btVector3 relativeBefore;
    btVector3 relativeAfter;
    btScalar separation;
    btScalar friction;
    std::optional<AxialSlipPatch> axialPatch;
    std::optional<PatchTraction> traction;
    btVector3 tangent;
    double centroidJacobian;
    SpanFrame frame;

    // Each point keeps its own material coordinates even after the phase
    // world and the contact manifold have been retired.
    void appendHistory(std::vector<MaterialImpulse>& history, const btCollisionObject* partner = nullptr) const {
        const auto closingSpeed = btMax(btScalar(0), -normal.dot(relativeBefore));
        if (!traction) {
            history.push_back({carrier, coordinate, materialPoint, supportPoint, normal, normalImpulse,
                               frictionImpulse, separation, friction, partner, closingSpeed});
            return;
        }
        for (const auto& region : traction->regions) {
            if (region.areaFraction > 0) {
                const auto otherPoint = region.center + (supportPoint - materialPoint);
                history.push_back({carrier, frame.locate(region.center), region.center, otherPoint, normal,
                                   normalImpulse * region.areaFraction, tangent * region.impulse, separation, friction,
                                   partner, closingSpeed});
            }
        }
    }
};

struct ContactPhaseResult {
    std::vector<PhaseWitness> witnesses;
    btScalar jointVelocity;
    btScalar lowerImpulse;
    btScalar upperImpulse;
    int iterations;
    AttachmentResult attachments;
};

// A single tree, its two material carriers, a prismatic stop and one
// prescribed support. Caller supplies the event pose and interval length.
enum class PhaseTravelLimit { Solve, Defer };

inline ContactPhaseResult evaluateFoldPhase(
        btMultiBodyDynamicsWorld* attachmentWorld, const btMultiBody& source, const btMultiBodyLinkCollider& left, const btMultiBodyLinkCollider& right,
        const SpanHull& leftShape, const SpanHull& rightShape, const btRigidBody& support,
        const btTransform& supportPose, const btVector3& supportVelocity,
        const btVector3& gravity, const btContactSolverInfo& settings,
        int joint, btScalar lower, btScalar upper, btScalar coordinate, btScalar velocity,
        btScalar duration, bool reverseManifolds = false, bool normalOnly = false,
        const AttachmentResult* initial = nullptr, bool impact = false,
        std::optional<double> slidingRate = std::nullopt,
        std::optional<btVector3> supportNormal = std::nullopt,
        PhaseTravelLimit travelLimit = PhaseTravelLimit::Solve,
        const std::unordered_set<const btCollisionObject*>* isolatedTerrain = nullptr) {
    if (!support.isStaticOrKinematicObject()) {
        throw std::invalid_argument("Contact phase requires a prescribed support");
    }
    const bool solveTravelLimit = travelLimit == PhaseTravelLimit::Solve;
    if (!solveTravelLimit && !(coordinate >= lower && coordinate <= upper)) {
        throw std::domain_error("Free contact phase is outside the travel interval");
    }
    btDefaultCollisionConfiguration configuration;
    btCollisionDispatcher dispatcher(&configuration);
    btDbvtBroadphase broadphase;
    PhaseContactSolver solver(reverseManifolds, normalOnly, supportNormal, impact);
    ContactPhaseWorld world(&dispatcher, &broadphase, &solver, &configuration);
    auto tree = articulation::inertiaSnapshot(source);
    tree->setBaseCollider(nullptr);
    for (int i = 0; i < tree->getNumLinks(); ++i) {
        tree->getLink(i).m_collider = nullptr;
    }
    tree->clearForcesAndTorques();
    tree->setLinearDamping(source.getLinearDamping());
    tree->setAngularDamping(source.getAngularDamping());
    tree->setJointPos(joint, coordinate);
    tree->setJointVel(joint, velocity);

    ContactCollider trialLeft(*tree, left);
    ContactCollider trialRight(*tree, right);
    tree->getLink(left.m_link).m_collider = &trialLeft;
    tree->getLink(right.m_link).m_collider = &trialRight;
    SpanHull first(trialLeft, leftShape);
    SpanHull second(trialRight, rightShape);
    world.addMultiBody(tree.get());
    world.forwardKinematics();
    trialLeft.setWorldTransform(spanCarrierPose(*tree, left.m_link));
    trialRight.setWorldTransform(spanCarrierPose(*tree, right.m_link));
    first.refreshPair(world, second);
    const auto* leftProxy = left.getBroadphaseHandle();
    const auto* rightProxy = right.getBroadphaseHandle();
    world.addCollisionObject(&trialLeft, leftProxy->m_collisionFilterGroup, leftProxy->m_collisionFilterMask);
    world.addCollisionObject(&trialRight, rightProxy->m_collisionFilterGroup, rightProxy->m_collisionFilterMask);

    // Only the collision shape is borrowed for narrowphase reads.
    btRigidBody ground(0, nullptr, const_cast<btCollisionShape*>(support.getCollisionShape()));
    ground.setCollisionFlags(support.getCollisionFlags());
    ground.setFriction(support.getFriction());
    ground.setWorldTransform(supportPose);
    ground.setLinearVelocity(supportVelocity);
    ground.setActivationState(DISABLE_DEACTIVATION);
    const auto* supportProxy = support.getBroadphaseHandle();
    world.addRigidBody(&ground, supportProxy->m_collisionFilterGroup, supportProxy->m_collisionFilterMask);
    btMultiBodyJointLimitConstraint stop(tree.get(), joint, lower, upper);
    if (solveTravelLimit) {
        stop.finalizeMultiDof();
        world.addMultiBodyConstraint(&stop);
    }
    PhaseAttachments attachments(world);
    if (attachmentWorld) {
        attachments.populate(*attachmentWorld, source, *tree, left, right, support, ground, joint, initial, impact, isolatedTerrain);
    }
    world.setGravity(gravity);
    world.getSolverInfo() = settings;
    const int dofs = 6 + tree->getNumDofs();
    const std::vector<btScalar> prior(tree->getVelocityVector(), tree->getVelocityVector() + dofs);
    PhaseSlidingResponse sliding{*tree, joint, slidingRate.value_or(0)};
    if (slidingRate) {
        solver.sliding = &sliding;
    }
    std::vector<MaterialImpulse> samples;
    {
        MaterialImpulseHistory history(*tree, samples);
        world.impulses(duration, impact);
    }

    ContactPhaseResult result{{}, tree->getJointVel(joint), solveTravelLimit ? stop.getAppliedImpulse(0) : 0,
                              solveTravelLimit ? stop.getAppliedImpulse(1) : 0,
                              solver.m_analyticsData.m_numIterationsUsed + solver.blockExtraUpdates,
                              attachments.result(impact ? 0 : duration)};
    for (const auto& sample : samples) {
        const auto& witness = sample.materialPoint;
        const auto& carrier = sample.carrier == trialLeft.m_link ? trialLeft : trialRight;
        btAlignedObjectArray<btScalar> scalars;
        btAlignedObjectArray<btVector3> vectors;
        btAlignedObjectArray<btMatrix3x3> matrices;
        std::vector<btScalar> row(dofs);
        auto before = -supportVelocity;
        auto after = -supportVelocity;
        for (int axis = 0; axis < 3; ++axis) {
            btVector3 unit(0, 0, 0);
            unit[axis] = 1;
            carrier.mapping().fill(witness, unit, row.data(), scalars, vectors, matrices);
            for (int k = 0; k < dofs; ++k) {
                before[axis] += row[k] * prior[k];
                after[axis] += row[k] * tree->getVelocityVector()[k];
            }
        }
        result.witnesses.push_back({sample.carrier, sample.coordinate, witness, sample.otherPoint,
            sample.normalImpulse, sample.frictionImpulse, sample.normal, before, after,
            sample.separation, sample.friction, std::nullopt, std::nullopt, btVector3(0, 0, 0), 0,
            carrier.mapping().frame(*tree, btTransform::getIdentity())});
        if (slidingRate) {
            const auto column = std::find_if(sliding.columns.begin(), sliding.columns.end(),
                    [&](const auto& c) { return c.carrier == sample.carrier; });
            if (column == sliding.columns.end()) {
                throw std::domain_error("Missing installed distributed traction");
            }
            auto& w = result.witnesses.back();
            w.traction = column->applied;
            w.tangent = column->tangent;
            w.frictionImpulse = w.tangent * w.traction->impulse;
            continue;
        }
        const auto& normal = sample.normal;
        const auto patch = materialFacePatch(carrier, ground, normal);
        const auto axis = tree->localDirToWorld(joint, tree->getLink(joint).getAxisBottom(0));
        const auto tangent = axis - normal * axis.dot(normal);
        if (patch && tangent.length2() > 0 && tree->getLink(joint).m_jointType == btMultibodyLink::ePrismatic) {
            const auto direction = tangent.normalized();
            AxialSlipPatch slip{{}, patch->area, sample.friction * sample.normalImpulse.dot(normal), patch->origin};
            const int index = 6 + tree->getLink(joint).m_dofOffset;
            for (const auto& offset : patch->offsets) {
                carrier.mapping().fill(patch->origin + offset, direction, row.data(), scalars, vectors, matrices);
                double bias = -supportVelocity.dot(direction);
                for (int k = 0; k < dofs; ++k) {
                    if (k != index) {
                        bias += row[k] * prior[k];
                    }
                }
                slip.polygon.push_back({offset, row[index], bias});
            }
            result.witnesses.back().axialPatch = std::move(slip);
            result.witnesses.back().tangent = direction;
            carrier.mapping().fill(witness, direction, row.data(), scalars, vectors, matrices);
            result.witnesses.back().centroidJacobian = row[index];
        }
    }
    if (solveTravelLimit) {
        world.removeMultiBodyConstraint(&stop);
    }
    world.removeRigidBody(&ground);
    world.removeCollisionObject(&trialRight);
    world.removeCollisionObject(&trialLeft);
    world.removeMultiBody(tree.get());
    return result;
}
} // namespace material_surface
