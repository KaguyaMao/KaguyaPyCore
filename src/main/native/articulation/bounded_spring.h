#pragma once

#include "LinearMath/btScalar.h"

namespace articulation {
// Integrate the rest force clamp(k * displacement, -limit, limit).
// Displacement is in metres, stiffness in N/m, force in N and energy in J.
inline btScalar boundedSpringEnergy(btScalar displacement, btScalar stiffness, btScalar forceLimit) {
    const btScalar excursion = btFabs(displacement);
    const btScalar transition = forceLimit / stiffness;
    if (excursion <= transition) {
        return btScalar(0.5) * (stiffness * excursion) * excursion;
    }
    return forceLimit * (excursion - btScalar(0.5) * transition);
}
} // namespace articulation
