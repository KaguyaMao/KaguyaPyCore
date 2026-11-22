#pragma once

#include "material_span_hull.h"
#include "prismatic_fold_motion.h"
#include "translated_convex_contact.h"

namespace material_surface {

inline bool parallelFoldAxis(const btVector3& first, const btVector3& second) {
    return first.cross(second).length() <= contactAxisRoundoff * first.length() * second.length();
}

// A stationary footprint in the contact plane. The normal guide translates
// both ends together and the axial guide moves the internal cut between them.
struct FlatFoldFootprint {
    btVector3 origin;
    btVector3 axis;
    btVector3 lateral;
    btScalar length;
    btScalar fold;
    btScalar orientation;
    size_t leftCarrier;

    static bool supports(const btMultiBody& tree) {
        return tree.getNumLinks() == 2 && tree.getParent(0) == -1 && tree.getParent(1) == 0 &&
               PrismaticFoldMotion::supports(tree);
    }

    static std::optional<FlatFoldFootprint> measure(PrismaticFoldMotion& motion,
            const PrismaticFoldMotion::State& start, const std::vector<btMultiBodyLinkCollider*>& carriers,
            const std::vector<SpanHull*>& hulls, btScalar seconds) {
        const auto& axes = motion.axes();
        if (btFabs(axes[0].dot(axes[1])) > contactAxisRoundoff ||
            hulls[0]->sectionHalfHeight() != hulls[1]->sectionHalfHeight() ||
            hulls[0]->sectionHalfWidth() != hulls[1]->sectionHalfWidth()) {
            return std::nullopt;
        }
        const auto& first = ContactCollider::installedMap(*carriers[0]);
        const auto& second = ContactCollider::installedMap(*carriers[1]);
        const bool firstIsLeft = first.endpointLinks() == std::pair{0, 1};
        const auto& left = firstIsLeft ? first : second;
        const auto& right = firstIsLeft ? second : first;
        if (left.endpointLinks() != std::pair{0, 1} || right.endpointLinks() != std::pair{1, 0} ||
            left.adjacentOuterLink() != 0 || right.adjacentOuterLink() != 0 ||
            left.collapsed(motion.posedTree()) || right.collapsed(motion.posedTree())) {
            return std::nullopt;
        }
        const auto leftFrame = left.frame(motion.posedTree(), btTransform::getIdentity());
        const auto rightFrame = right.frame(motion.posedTree(), btTransform::getIdentity());
        if (!parallelFoldAxis(leftFrame.span, axes[1]) || !parallelFoldAxis(rightFrame.span, axes[1]) ||
            !parallelFoldAxis(leftFrame.normal, axes[0]) || !parallelFoldAxis(rightFrame.normal, axes[0]) ||
            !parallelFoldAxis(leftFrame.axis, rightFrame.axis) ||
            btFabs(leftFrame.axis.dot(axes[1])) > contactAxisRoundoff ||
            (leftFrame.start + leftFrame.span - rightFrame.start).length() > contactPlaneRoundoff) {
            return std::nullopt;
        }

        // Check the endpoints and any internal extremum of the cut's path.
        const auto leftLength = leftFrame.span.dot(axes[1]);
        const auto rightLength = rightFrame.span.dot(axes[1]);
        const auto orientation = leftLength > 0 ? btScalar(1) : btScalar(-1);
        const TranslationalPath slide{btVector3(0, 0, 0),
                btVector3(orientation * start.velocity[1], 0, 0),
                btVector3(orientation * motion.gravityAndForceAcceleration()[1], 0, 0)};
        const auto bounds = slide.bounds(seconds);
        if (orientation * leftLength + bounds.Mins().x() <= contactPlaneRoundoff ||
            orientation * rightLength - bounds.Maxs().x() <= contactPlaneRoundoff) {
            return std::nullopt;
        }
        return FlatFoldFootprint{leftFrame.start, orientation * axes[1], leftFrame.axis,
                orientation * (leftLength + rightLength), orientation * leftLength,
                orientation, firstIsLeft ? size_t(0) : size_t(1)};
    }
};

// First closing root of the normal gap under constant relative acceleration.
// The gap uses metres and the returned time uses seconds.
inline std::optional<btScalar> flatFoldImpactTime(btScalar gap, btScalar speed,
                                                btScalar acceleration, btScalar seconds) {
    const auto discriminant = std::fma(-2 * acceleration, gap, speed * speed);
    if (!(gap > contactPlaneRoundoff) || !(discriminant > 0)) {
        return std::nullopt;
    }
    const auto denominator = std::sqrt(discriminant) - speed;
    if (!(denominator > 0)) {
        return std::nullopt;
    }
    const auto time = 2 * gap / denominator;
    return time > 0 && time <= seconds ? std::optional<btScalar>(time) : std::nullopt;
}

} // namespace material_surface
