#pragma once

#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "BulletDynamics/Dynamics/btRigidBody.h"
#include "flat_fold_geometry.h"

#include <array>

namespace material_surface {

// The supporting edge is parallel to a principal axis. Its centre follows
// a circular arc in the plane containing the strip normal.
struct PlanarBoxEdge {
    struct Boundary {
        btScalar angle;
        size_t side;
    };

    btVector3 axis;
    btVector3 startOffset;
    btVector3 tangent;
    btScalar radius;
    btScalar minimumDepth;
    btScalar directionMargin;
    btScalar halfWidth;
    btScalar inverseInertia;
    std::array<btVector3, 2> sides;

    static std::optional<PlanarBoxEdge> measure(const btRigidBody& box, const btBoxShape& shape,
            const btVector3& lateral, const btVector3& normal) {
        const auto& basis = box.getWorldTransform().getBasis();
        const auto half = shape.getHalfExtentsWithoutMargin();
        for (int lateralIndex = 0; lateralIndex < 3; ++lateralIndex) {
            const auto axis = basis.getColumn(lateralIndex);
            if (!parallelFoldAxis(axis, lateral)) {
                continue;
            }
            const int first = (lateralIndex + 1) % 3;
            const int second = (lateralIndex + 2) % 3;
            const auto u = basis.getColumn(first);
            const auto v = basis.getColumn(second);
            const auto dotU = u.dot(normal);
            const auto dotV = v.dot(normal);
            const auto margin = btMin(btFabs(dotU), btFabs(dotV));
            const auto invInertia = box.getInvInertiaDiagLocal()[lateralIndex];
            if (!(invInertia > 0) ||
                !parallelFoldAxis(box.getAngularVelocity(), axis)) {
                return std::nullopt;
            }
            const auto firstSide = (dotU > 0 ? -half[first] : half[first]) * u;
            const auto secondSide = (dotV > 0 ? -half[second] : half[second]) * v;
            const auto offset = firstSide + secondSide;
            return PlanarBoxEdge{axis, offset, axis.cross(offset), offset.length(),
                    btMin(half[first], half[second]), margin, half[lateralIndex], invInertia,
                    {firstSide, secondSide}};
        }
        return std::nullopt;
    }

    btVector3 offset(btScalar radians) const {
        return btCos(radians) * startOffset + btSin(radians) * tangent;
    }

    btScalar lever(const btVector3& normal, btScalar radians) const {
        return normal.dot(axis.cross(offset(radians)));
    }

    bool keepsSupporting(btScalar angularTravel) const {
        // The variation of each basis direction is bounded by angular travel.
        return angularTravel + contactAxisRoundoff < directionMargin;
    }

    bool faceAligned() const {
        return directionMargin <= contactAxisRoundoff;
    }

    size_t faceSide(const btVector3& normal) const {
        return btFabs(normal.dot(sides[0])) < btFabs(normal.dot(sides[1])) ? 0 : 1;
    }

    Boundary nextBoundary(const btVector3& normal, btScalar direction) const {
        const auto angleForSide = [&](const btVector3& side) {
            // The gap between edges is the normal projection of -2 * side
            // rotated through the box angle. It vanishes at face alignment.
            const auto depth = -normal.dot(side);
            const auto slope = -normal.dot(axis.cross(side));
            return std::atan2(depth, -direction * slope);
        };
        const auto first = angleForSide(sides[0]);
        const auto second = angleForSide(sides[1]);
        return first < second ? Boundary{direction * first, 0} : Boundary{direction * second, 1};
    }

    PlanarBoxEdge across(Boundary boundary) const {
        auto other = *this;
        other.sides[boundary.side] = -other.sides[boundary.side];
        other.startOffset = other.sides[0] + other.sides[1];
        other.tangent = axis.cross(other.startOffset);
        return other;
    }

    bool fitsFootprint(const FlatFoldFootprint& strip, const btVector3& relativeCenter,
            btScalar stripHalfWidth, btScalar angularTravel) const {
        const auto axial = strip.axis.dot(relativeCenter + startOffset);
        const auto sweep = radius * angularTravel;
        return axial - sweep > contactPlaneRoundoff &&
               axial + sweep < strip.length - contactPlaneRoundoff &&
               btFabs(strip.lateral.dot(relativeCenter)) + halfWidth < stripHalfWidth - contactPlaneRoundoff;
    }
};

} // namespace material_surface
