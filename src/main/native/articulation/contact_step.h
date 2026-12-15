#pragma once

#include "LinearMath/btScalar.h"
#include <vector>

class btMultiBodyDynamicsWorld;
class btMultiBodyConstraint;
class btPersistentManifold;
class SweptPrismaticLimit;

namespace articulation {
std::vector<SweptPrismaticLimit*> contactedTravelStops(
        btPersistentManifold** manifolds, int manifoldCount,
        btMultiBodyConstraint** constraints, int constraintCount);

int stepWithCoupledTravel(btMultiBodyDynamicsWorld& world, btScalar seconds);
}
