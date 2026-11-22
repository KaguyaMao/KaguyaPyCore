// Work-conjugate constrained suspension geometry in the planar director oracle.
// The coordinate and transverse constraint are quadratic in COM/director state.
#pragma once

#include <array>
#include <cmath>
#include <stdexcept>

namespace director_planar {

struct Prismatic {
    int parent;
    int child;
    std::array<double, 2> axis;   // parent-local unit translation axis
    std::array<double, 2> offset; // parent-local COM offset at zero coordinate
    double stiffness;             // N/m
    double damping;               // N s/m
};

struct PrismaticKinematics {
    double coordinate;
    double coordinateSpeed;
    double transverseError;
    double transverseSpeed;
    double axisY;
    double axisZ;
    double axisMoment;
    double transverseMoment;
};

inline PrismaticKinematics prismaticKinematics(const std::array<double, 7>& parent,
                                               const std::array<double, 7>& child,
                                               const Prismatic& joint) {
    const double axisY = parent[2] * joint.axis[0] - parent[3] * joint.axis[1];
    const double axisZ = parent[3] * joint.axis[0] + parent[2] * joint.axis[1];
    const double deltaY = child[0] - parent[0];
    const double deltaZ = child[1] - parent[1];
    const double velocityY = child[4] - parent[4];
    const double velocityZ = child[5] - parent[5];
    const double axisMoment = axisY * deltaZ - axisZ * deltaY;
    const double transverseMoment = -axisZ * deltaZ - axisY * deltaY;
    return {axisY * deltaY + axisZ * deltaZ - joint.axis[0] * joint.offset[0] -
                joint.axis[1] * joint.offset[1],
            axisY * velocityY + axisZ * velocityZ + parent[6] * axisMoment,
            -axisZ * deltaY + axisY * deltaZ + joint.axis[1] * joint.offset[0] -
                joint.axis[0] * joint.offset[1],
            -axisZ * velocityY + axisY * velocityZ + parent[6] * transverseMoment,
            axisY,
            axisZ,
            axisMoment,
            transverseMoment};
}

} // namespace director_planar
