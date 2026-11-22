#pragma once

#include "LinearMath/btScalar.h"

class btMultiBodyDynamicsWorld;

namespace articulation {
int stepWithCoupledTravel(btMultiBodyDynamicsWorld& world, btScalar seconds);
}
