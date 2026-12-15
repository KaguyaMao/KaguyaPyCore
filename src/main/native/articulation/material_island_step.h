#pragma once

#include "BulletCollision/CollisionDispatch/btCollisionWorld.h"
#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
#include "BulletCollision/CollisionShapes/btCollisionShape.h"
#include "BulletDynamics/ConstraintSolver/btSolverBody.h"
#include "BulletDynamics/ConstraintSolver/btTypedConstraint.h"
#include "BulletDynamics/Dynamics/btRigidBody.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraint.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btMultiBodySolverConstraint.h"
#include "slider_momentum.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <optional>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace material_surface {
struct MaterialTreeLoad {
    btMultiBody& tree;
    std::vector<btScalar> impulse;
    std::vector<btScalar> transportRate;
    bool transportsBase = false;

    // For a floating assembly this includes integrated external and slider
    // impulses and the change of momentum coordinates between stage poses.
    std::vector<btScalar> floatingMomentum;

    explicit MaterialTreeLoad(btMultiBody& owner)
        : tree(owner), impulse(6 + owner.getNumDofs()), transportRate(impulse.size()) {}

    void apply() const {
        btAlignedObjectArray<btScalar> scalars;
        btAlignedObjectArray<btVector3> vectors;
        std::vector<btScalar> delta(impulse.size());
        auto applied = impulse;
        if (!floatingMomentum.empty()) {
            const auto free = sliderMomentum(tree, tree.getBasePos());
            for (size_t i = 0; i < free.size(); ++i) {
                applied[i] += floatingMomentum[i] - free[i];
            }
        }
        tree.calcAccelerationDeltasMultiDof(applied.data(), delta.data(), scalars, vectors);
        tree.applyDeltaVeeMultiDof2(delta.data(), 1);

        // The split velocity contributes only to position integration.
        // Each mean rate comes from the accepted phase trajectories.
        std::vector<btScalar> split(delta.size());
        const size_t firstDof = transportsBase || !floatingMomentum.empty() ? 0 : 6;
        for (size_t dof = firstDof; dof < delta.size(); ++dof) {
            const auto momentumRate = tree.getVelocityVector()[dof] + tree.getDeltaVelocityVector()[dof];
            split[dof] = transportRate[dof] - momentumRate;
        }
        tree.applyDeltaSplitVeeMultiDof(split.data(), 1);
    }
};

struct RigidSolverResponse {
    btVector3 linearDelta;
    btVector3 angularDelta;
    btVector3 pushVelocity;
    btVector3 turnVelocity;

    explicit RigidSolverResponse(const btSolverBody& solved)
        : linearDelta(solved.m_deltaLinearVelocity), angularDelta(solved.m_deltaAngularVelocity),
          pushVelocity(solved.m_pushVelocity), turnVelocity(solved.m_turnVelocity) {}

    explicit RigidSolverResponse(const btVector3& linearChange, const btVector3& angularChange = btVector3(0, 0, 0))
        : linearDelta(linearChange), angularDelta(angularChange), pushVelocity(0, 0, 0), turnVelocity(0, 0, 0) {}

    void apply(btSolverBody& target) const {
        // Bullet adds external force, gravity and gyroscopic response at
        // writeback. The push and turn rates only correct the transform.
        target.m_deltaLinearVelocity = linearDelta;
        target.m_deltaAngularVelocity = angularDelta;
        target.m_pushVelocity = pushVelocity;
        target.m_turnVelocity = turnVelocity;
    }
};

using TrialRigidResponses = std::unordered_map<const btRigidBody*, RigidSolverResponse>;

struct RigidPhaseMotion {
    btVector3 displacement;
    std::optional<btQuaternion> endRotation;
};

using RigidPhaseMotions = std::unordered_map<const btRigidBody*, RigidPhaseMotion>;

// Install the rows of one detached world solve at the corresponding live
// Bullet batches. A batch can contain multiple independent islands or a
// contact between different material trees.
class MaterialTrialInstall {
    inline static thread_local MaterialTrialInstall* current = nullptr;
    MaterialTrialInstall* previous;
    std::unordered_map<const btMultiBody*, const MaterialTreeLoad*> pending;
    TrialRigidResponses rigidResponses;
    RigidPhaseMotions phaseMotions;
    std::unordered_set<const btMultiBodyConstraint*> rows;
    std::unordered_set<const btTypedConstraint*> rigidRows;
    std::unordered_set<const btCollisionObject*> objects;

    struct Batch {
        std::unordered_set<const MaterialTreeLoad*> trees;
        bool containsRigidResponse = false;
    };

    void include(const btMultiBody* tree, Batch& batch) const {
        if (!tree) {
            return;
        }
        const auto load = pending.find(tree);
        if (load == pending.end()) {
            throw std::logic_error("Unprepared tree in material solver batch");
        }
        batch.trees.insert(load->second);
    }

    void include(const btCollisionObject* object, Batch& batch) const {
        if (!objects.count(object)) {
            throw std::logic_error("Unprepared collider in material solver batch");
        }
        const auto* collider = btMultiBodyLinkCollider::upcast(object);
        if (collider && !collider->isStaticOrKinematicObject()) {
            include(collider->m_multiBody, batch);
        } else if (const auto* rigid = btRigidBody::upcast(object)) {
            batch.containsRigidResponse |= rigidResponses.count(rigid) != 0;
        }
    }

public:
    MaterialTrialInstall(const btCollisionWorld& world, const std::vector<MaterialTreeLoad>& loads,
                         const std::vector<btMultiBodyConstraint*>& constraints,
                         const std::vector<btTypedConstraint*>& rigidConstraints, TrialRigidResponses responses,
                         RigidPhaseMotions motions)
        : previous(current), rigidResponses(std::move(responses)), phaseMotions(std::move(motions)),
          rows(constraints.begin(), constraints.end()), rigidRows(rigidConstraints.begin(), rigidConstraints.end()) {
        for (const auto& load : loads) {
            pending.emplace(&load.tree, &load);
        }
        const auto& admitted = world.getCollisionObjectArray();
        for (int i = 0; i < admitted.size(); ++i) {
            objects.insert(admitted[i]);
        }
        current = this;
    }

    ~MaterialTrialInstall() { current = previous; }
    MaterialTrialInstall(const MaterialTrialInstall&) = delete;
    MaterialTrialInstall& operator=(const MaterialTrialInstall&) = delete;

    bool applied() const {
        return pending.empty() && rigidResponses.empty() && phaseMotions.empty() && rows.empty() && rigidRows.empty();
    }

    static void retainUnsolvedJoints(btTypedConstraint**& constraints, int& count,
                                     std::vector<btTypedConstraint*>& unsolved) {
        if (!current || current->rigidRows.empty() || count == 0) {
            return;
        }
        for (int i = 0; i < count; ++i) {
            auto* joint = constraints[i];
            if (!current->rigidRows.erase(joint)) {
                unsolved.push_back(joint);
            }
        }
        if (unsolved.size() != size_t(count)) {
            constraints = unsolved.data();
            count = int(unsolved.size());
        }
    }

    static void transportRigidBody(const btRigidBody& body, btTransform& predicted) {
        if (!current) {
            return;
        }
        auto& motions = current->phaseMotions;
        const auto found = motions.find(&body);
        if (found != motions.end()) {
            const auto& motion = found->second;
            predicted.setOrigin(body.getWorldTransform().getOrigin() + motion.displacement);
            if (motion.endRotation) {
                predicted.setRotation(*motion.endRotation);
            }
            motions.erase(found);
        }
    }

    static void writeBack(btAlignedObjectArray<btSolverBody>& solverBodies) {
        if (!current || current->rigidResponses.empty()) {
            return;
        }
        auto& responses = current->rigidResponses;
        for (int i = 0; i < solverBodies.size(); ++i) {
            auto& body = solverBodies[i];
            const auto response = responses.find(body.m_originalBody);
            if (response != responses.end()) {
                response->second.apply(body);
                responses.erase(response);
            }
        }
    }

    static bool consume(btCollisionObject** bodies, int bodyCount, btMultiBodyConstraint** constraints,
                        int constraintCount, btPersistentManifold** manifolds, int manifoldCount) {
        if (!current) {
            return false;
        }
        auto& trial = *current;
        Batch batch;
        for (int i = 0; i < bodyCount; ++i) {
            trial.include(bodies[i], batch);
        }
        for (int i = 0; i < constraintCount; ++i) {
            auto* constraint = constraints[i];
            if (!trial.rows.erase(constraint)) {
                throw std::logic_error("Unprepared bilateral row in material solver batch");
            }
            trial.include(constraint->getMultiBodyA(), batch);
            trial.include(constraint->getMultiBodyB(), batch);
        }
        for (int i = 0; i < manifoldCount; ++i) {
            const auto& manifold = *manifolds[i];
            if (manifold.getNumContacts() > 0) {
                trial.include(manifold.getBody0(), batch);
                trial.include(manifold.getBody1(), batch);
            }
        }
        for (const auto* load : batch.trees) {
            load->apply();
            trial.pending.erase(&load->tree);
        }
        return !batch.trees.empty() || batch.containsRigidResponse;
    }
};

// Commit a pre-solved guided island at Bullet's regular constraint stage,
// after the free velocity and the articulated inverse inertia are available.
// Supply the integrated applied loads (N s), not a target joint velocity.
class MaterialIslandStep {
    inline static thread_local MaterialIslandStep* current = nullptr;
    MaterialIslandStep* previous;
    btMultiBody& tree;
    const std::vector<const btCollisionObject*>& supports;
    const std::vector<MaterialTreeLoad>& loads;
    const std::vector<btMultiBodyConstraint*>& consumed;
    bool installed = false;

public:
    MaterialIslandStep(btMultiBody& owner, const std::vector<const btCollisionObject*>& ground,
                       const std::vector<MaterialTreeLoad>& loads,
                       const std::vector<btMultiBodyConstraint*>& constraints)
        : previous(current), tree(owner), supports(ground), loads(loads), consumed(constraints) {
        current = this;
    }
    ~MaterialIslandStep() { current = previous; }
    MaterialIslandStep(const MaterialIslandStep&) = delete;
    MaterialIslandStep& operator=(const MaterialIslandStep&) = delete;
    bool applied() const { return installed; }

    static bool consume(btCollisionObject** bodies, int bodyCount, btMultiBodyConstraint** constraints,
                        int constraintCount, btPersistentManifold** manifolds, int manifoldCount) {
        if (!current) {
            return MaterialTrialInstall::consume(bodies, bodyCount, constraints, constraintCount,
                                                 manifolds, manifoldCount);
        }
        auto& step = *current;
        if (step.consumed.empty()) {
            bool containsOwner = false;
            for (int index = 0; index < bodyCount; ++index) {
                const auto* collider = btMultiBodyLinkCollider::upcast(bodies[index]);
                if (collider && collider->m_multiBody == &step.tree) {
                    containsOwner = true;
                    break;
                }
            }
            if (!containsOwner) {
                return false;
            }
        } else if (constraintCount == 0 ||
                   std::find(constraints, constraints + constraintCount, step.consumed.front()) ==
                           constraints + constraintCount) {
            return false;
        }
        if (size_t(constraintCount) != step.consumed.size() ||
            (constraintCount && !std::is_permutation(constraints, constraints + constraintCount, step.consumed.begin()))) {
            throw std::logic_error("Unexpected bilateral rows in the prepared material island");
        }
        // Refuse a batched manifold outside the prepared support set.
        for (int i = 0; i < manifoldCount; ++i) {
            const auto& m = *manifolds[i];
            // An overlapping empty collider may have a persistent manifold
            // object. With zero contact points it contributes no solver rows.
            if (m.getNumContacts() == 0) {
                continue;
            }
            const auto* plate = btMultiBodyLinkCollider::upcast(m.getBody0());
            const auto* other = m.getBody1();
            if (!plate) {
                plate = btMultiBodyLinkCollider::upcast(m.getBody1());
                other = m.getBody0();
            }
            if (!plate || plate->m_multiBody != &step.tree ||
                std::find(step.supports.begin(), step.supports.end(), other) == step.supports.end()) {
                if (std::getenv("FOLD_TRACE")) {
                    std::fprintf(stderr, "unexpected material manifold contacts=%d shapes=%d,%d\n",
                                 m.getNumContacts(), m.getBody0()->getCollisionShape()->getShapeType(),
                                 m.getBody1()->getCollisionShape()->getShapeType());
                }
                throw std::logic_error("Unexpected contact in the prepared material island");
            }
        }
        if (step.installed) {
            throw std::logic_error("Material island impulse already applied");
        }
        for (const auto& load : step.loads) {
            load.apply();
        }
        step.installed = true;
        return true;
    }
};

// Accumulate J^T times the actual impulse written by the detached solver.
// Both endpoint rows contribute, including two endpoints on the same tree.
class TrialRowImpulses {
    inline static thread_local TrialRowImpulses* active = nullptr;
    TrialRowImpulses* previous;
    const std::vector<std::unique_ptr<btMultiBody>>& trees;
    std::vector<MaterialTreeLoad>& loads;
    TrialRigidResponses& rigidResponses;

    void add(const btMultiBody* tree, int jacobian, btScalar impulse, const btMultiBodyJacobianData& data) {
        if (!tree || !impulse) {
            return;
        }
        for (size_t i = 0; i < trees.size(); ++i) {
            if (trees[i].get() == tree) {
                auto& generalized = loads[i].impulse;
                for (size_t dof = 0; dof < generalized.size(); ++dof) {
                    generalized[dof] += data.m_jacobians[jacobian + int(dof)] * impulse;
                }
                return;
            }
        }
        throw std::logic_error("Detached solver produced an impulse for an unregistered tree");
    }

public:
    TrialRowImpulses(const std::vector<std::unique_ptr<btMultiBody>>& trials, std::vector<MaterialTreeLoad>& destination,
                     TrialRigidResponses& rigidDestination)
        : previous(active), trees(trials), loads(destination), rigidResponses(rigidDestination) {
        active = this;
    }

    ~TrialRowImpulses() { active = previous; }
    TrialRowImpulses(const TrialRowImpulses&) = delete;
    TrialRowImpulses& operator=(const TrialRowImpulses&) = delete;

    static void record(const btMultiBodySolverConstraint& row, const btMultiBodyJacobianData& data) {
        if (active) {
            active->add(row.m_multiBodyA, row.m_jacAindex, row.m_appliedImpulse, data);
            active->add(row.m_multiBodyB, row.m_jacBindex, row.m_appliedImpulse, data);
        }
    }

    static void recordRigidBodies(const btAlignedObjectArray<btSolverBody>& solverBodies) {
        if (!active) {
            return;
        }
        for (int i = 0; i < solverBodies.size(); ++i) {
            const auto& body = solverBodies[i];
            const auto* trial = body.m_originalBody;
            if (!trial || trial->isStaticOrKinematicObject()) {
                continue;
            }
            const auto* source = static_cast<const btCollisionObject*>(trial->getUserPointer());
            if (!active->rigidResponses.try_emplace(btRigidBody::upcast(source), body).second) {
                throw std::logic_error("Rigid body solved twice in a material trial");
            }
        }
    }
};
} // namespace material_surface
