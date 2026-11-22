#include "contact_step.h"

#include "coupled_contact_solver.h"
#include "swept_prismatic_limit.h"
#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"

#include <typeinfo>
#include <unordered_set>

namespace articulation {
namespace {
class TravelContactSolver final : public CoupledContactSolver {
    static std::vector<SweptPrismaticLimit*> contactedStops(
            btPersistentManifold** manifolds, int manifoldCount,
            btMultiBodyConstraint** constraints, int constraintCount) {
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

public:
    void solveMultiBodyGroup(btCollisionObject** bodies, int bodyCount,
            btPersistentManifold** manifolds, int manifoldCount, btTypedConstraint** rigidConstraints,
            int rigidCount, btMultiBodyConstraint** multiConstraints, int multiCount,
            const btContactSolverInfo& info, btIDebugDraw* debug, btDispatcher* dispatcher) override {
        // Bullet may batch independent islands. Only stops in an island
        // with contact need the velocity bound assembled before the solve.
        const auto stops = rigidCount == 0 ? contactedStops(manifolds, manifoldCount, multiConstraints, multiCount)
                                          : std::vector<SweptPrismaticLimit*>{};
        enabled = !stops.empty();
        stickingFriction = enabled;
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
    bool hasStop = false;
    for (int index = 0; index < world.getNumMultiBodyConstraints() && !hasStop; ++index) {
        hasStop = dynamic_cast<SweptPrismaticLimit*>(world.getMultiBodyConstraint(index)) != nullptr;
    }
    auto* original = dynamic_cast<btMultiBodyConstraintSolver*>(world.getConstraintSolver());
    if (!hasStop || !original || typeid(*original) != typeid(btMultiBodyConstraintSolver)) {
        return world.stepSimulation(seconds, 0, seconds);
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
