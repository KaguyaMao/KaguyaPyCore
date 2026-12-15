#include "contact_step.h"
#include "contact_friction.h"

#include "coupled_contact_solver.h"
#include "multibody_world_mt.h"
#include "swept_prismatic_limit.h"
#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"

#include <typeinfo>
#include <unordered_set>

namespace articulation {
std::vector<SweptPrismaticLimit*> contactedTravelStops(
        btPersistentManifold** manifolds, int manifoldCount,
        btMultiBodyConstraint** constraints, int constraintCount) {
    if (constraintCount == 0 || manifoldCount == 0) {
        return {};
    }
    std::unordered_set<int> contactIslands;
    for (int index = 0; index < manifoldCount; ++index) {
        const auto& manifold = *manifolds[index];
        if (manifold.getNumContacts() > 0) {
            contactIslands.insert(manifold.getBody0()->getIslandTag());
            contactIslands.insert(manifold.getBody1()->getIslandTag());
        }
    }
    contactIslands.erase(-1);
    std::vector<SweptPrismaticLimit*> stops;
    for (int index = 0; index < constraintCount; ++index) {
        auto* stop = dynamic_cast<SweptPrismaticLimit*>(constraints[index]);
        if (stop && (contactIslands.count(stop->getIslandIdA()) || contactIslands.count(stop->getIslandIdB()))) {
            stops.push_back(stop);
        }
    }
    return stops;
}

namespace {
class TravelContactSolver final : public CoupledContactSolver {
    ContactFriction friction;
    bool grouped = false;

    btScalar solveSingleIteration(int iteration, btCollisionObject** bodies, int count,
            btPersistentManifold** manifolds, int manifoldCount, btTypedConstraint** constraints,
            int constraintCount, const btContactSolverInfo& info, btIDebugDraw* debug) override {
        if (grouped && iteration == 0) {
            friction.collect(m_multiBodyNonContactConstraints, m_multiBodyNormalContactConstraints,
                    m_multiBodyFrictionContactConstraints, m_fixedBodyId);
        }
        auto residual = CoupledContactSolver::solveSingleIteration(iteration, bodies, count,
                manifolds, manifoldCount, constraints, constraintCount, info, debug);
        if (!grouped) return residual;
        friction.project([&](btMultiBodySolverConstraint& row, btScalar impulse) {
            if (btScalar(row.m_appliedImpulse) == impulse || row.m_jacDiagABInv <= 0) return;
            const auto low = row.m_lowerLimit;
            const auto high = row.m_upperLimit;
            row.m_lowerLimit = impulse;
            row.m_upperLimit = impulse;
            const auto correction = resolveSingleConstraintRowGeneric(row);
            residual = btMax(residual, correction * correction);
            row.m_lowerLimit = low;
            row.m_upperLimit = high;
        });
        return residual;
    }

public:
    void solveMultiBodyGroup(btCollisionObject** bodies, int bodyCount,
            btPersistentManifold** manifolds, int manifoldCount, btTypedConstraint** rigidConstraints,
            int rigidCount, btMultiBodyConstraint** multiConstraints, int multiCount,
            const btContactSolverInfo& info, btIDebugDraw* debug, btDispatcher* dispatcher) override {
        resetPerIslandState();
        // Internal-face contacts must not mark an island as contacted (decision D8).
        articulation::removeInternalFaceContacts(manifolds, manifoldCount);
        // Bullet may batch independent islands. Only stops in an island
        // with contact need the velocity bound assembled before the solve.
        const auto stops = rigidCount == 0 ? contactedTravelStops(manifolds, manifoldCount, multiConstraints, multiCount)
                                          : std::vector<SweptPrismaticLimit*>{};
        enabled = !stops.empty();
        grouped = friction.prepare(multiConstraints, multiCount);
        if (grouped) friction.passiveFrames(manifolds, manifoldCount);
        stickingFriction = enabled || grouped;
        for (auto* stop : stops) {
            stop->useCoupledInterval(true);
        }
        const auto restore = [&] {
            for (auto* stop : stops) {
                stop->useCoupledInterval(false);
            }
        };
        try {
            CoupledContactSolver::solveMultiBodyGroup(bodies, bodyCount, manifolds, manifoldCount, rigidConstraints,
                    rigidCount, multiConstraints, multiCount, info, debug, dispatcher);
        } catch (...) {
            restore();
            throw;
        }
        restore();
    }
};
} // namespace

int stepWithCoupledTravel(btMultiBodyDynamicsWorld& world, btScalar seconds) {
    bool needsSolver = false;
    for (int index = 0; index < world.getNumMultiBodyConstraints() && !needsSolver; ++index) {
        auto* constraint = world.getMultiBodyConstraint(index);
        auto* weighted = dynamic_cast<WeightedRow*>(constraint);
        needsSolver = weighted ? bool(weighted->group) : dynamic_cast<SweptPrismaticLimit*>(constraint) != nullptr;
    }
    auto* original = dynamic_cast<btMultiBodyConstraintSolver*>(world.getConstraintSolver());
    if (!needsSolver || !original || typeid(*original) != typeid(btMultiBodyConstraintSolver)) {
        return world.stepSimulation(seconds, 0, seconds);
    }

    if (auto* mtWorld = dynamic_cast<SparkMultiBodyDynamicsWorldMt*>(&world)) {
        auto* primarySolver = mtWorld->ensureCustomSolverPool<TravelContactSolver>(
                resolvePhysicsThreadCount());
        SparkMultiBodyDynamicsWorldMt::ScopedCustomSolverPool scope(*mtWorld, primarySolver);
        return mtWorld->stepSimulation(seconds, 0, seconds);
    }

    TravelContactSolver solver;
    // This also binds the Featherstone island callback.
    world.setMultiBodyConstraintSolver(&solver);
    int completed;
    try {
        completed = world.stepSimulation(seconds, 0, seconds);
    } catch (...) {
        world.setMultiBodyConstraintSolver(original);
        throw;
    }
    world.setMultiBodyConstraintSolver(original);
    return completed;
}
} // namespace articulation
