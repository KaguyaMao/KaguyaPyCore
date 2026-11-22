#pragma once

#include "material_span_hull.h"
#include "prismatic_fold_motion.h"
#include "translated_convex_contact.h"

namespace material_surface {

struct DeformingRidgeSample {
    Coordinates coordinate;
    btVector3 platePoint;
    btVector3 ridgePoint;
    btVector3 normal;
    btVector3 tangent;
    btScalar gap;
    btScalar curvature;
    btScalar outerDistance;
    btScalar outerRate;
    PrismaticFoldMotion::JointVector normalRow;
    PrismaticFoldMotion::JointVector tangentRow;
};

// Use the same material map for the surface velocity and the transposed
// reaction. The signed gap derivative includes rotation of the lower plane.
class DeformingRidgeContact {
    ContactMap map;
    const btCollisionObject& ground;
    btScalar halfHeight;
    btScalar halfWidth;

public:
    DeformingRidgeContact(const btMultiBodyLinkCollider& plate, const SpanHull& hull,
                         const btCollisionObject& support, btMultiBody& trial)
        : map(ContactCollider::installedMap(plate).forTrial(trial)), ground(support),
          halfHeight(hull.sectionHalfHeight()), halfWidth(hull.sectionHalfWidth()) {}

    static std::optional<ExtrudedSection> section(const SpanFrame& frame, btScalar height, btScalar width) {
        if (btFabs(frame.axis.dot(frame.span)) > contactAxisRoundoff * frame.span.length() ||
            !(frame.axialExtent(-height) > 0 && frame.axialExtent(height) > 0)) {
            return std::nullopt;
        }
        const std::array<btVector3, 4> outline{frame.point({0, -height, 0}), frame.point({1, -height, 0}),
                                              frame.point({1, height, 0}), frame.point({0, height, 0})};
        const auto middle = frame.start.dot(frame.axis);
        return ExtrudedSection{outline, middle - width, middle + width};
    }

    // Bound each face over the cubic joining a phase's endpoint states.
    // Prismatic endpoint motion is affine in the joint positions.
    static std::optional<btDbvtAabbMm> sweptBounds(
            const ContactMap& map, const SpanFrame& frame, const PrismaticFoldMotion& motion,
            const std::array<PrismaticFoldMotion::JointVector, 3>& controls, btScalar height, btScalar width) {
        const auto outerLink = map.adjacentOuterLink();
        if (!frame.fold || !outerLink) {
            return std::nullopt;
        }
        const auto [left, right] = map.endpointLinks();
        const auto shared = frame.fold->atStart ? left : right;
        btVector3 startLow(0, 0, 0), startHigh(0, 0, 0);
        btVector3 endLow(0, 0, 0), endHigh(0, 0, 0);
        btScalar spanChange = 0;
        btScalar neighborChange = 0;
        for (const auto& control : controls) {
            const auto start = motion.pointRate(left, control);
            const auto end = motion.pointRate(right, control);
            const auto junction = motion.pointRate(shared, control);
            const auto outer = motion.pointRate(*outerLink, control);
            startLow.setMin(start);
            startHigh.setMax(start);
            endLow.setMin(end);
            endHigh.setMax(end);
            spanChange = btMax(spanChange, start.distance(end));
            neighborChange = btMax(neighborChange, junction.distance(outer));
        }
        const auto spanMin = frame.transverseLength - spanChange;
        const auto neighborMin = frame.fold->neighborLength - neighborChange;
        if (!(spanMin > 0 && neighborMin > 0)) {
            return std::nullopt;
        }
        // The derivative norm of normalization is at most inverse length.
        const auto normalChange = spanChange / spanMin;
        const auto summedChange = normalChange + neighborChange / neighborMin;
        const auto denominator = frame.fold->denominator - summedChange;
        if (!(denominator > 0)) {
            return std::nullopt;
        }
        const auto foldChange = (1 + frame.fold->section.length()) * summedChange / denominator;
        const auto sectionChange = frame.section(true).distance(frame.section(false)) + normalChange + foldChange;
        if (!(spanMin > height * sectionChange)) {
            return std::nullopt;
        }
        auto endpointBounds = [&](bool start, const btVector3& low, const btVector3& high) {
            const auto direction = frame.section(start);
            const auto point = start ? frame.start : frame.start + frame.span;
            const auto sectionError = height * (start == frame.fold->atStart ? foldChange : normalChange);
            const auto extent = height * direction.absolute() + width * frame.axis.absolute() +
                                btVector3(sectionError, sectionError, sectionError);
            return btDbvtAabbMm::FromMM(point + low - extent, point + high + extent);
        };
        btDbvtAabbMm result;
        Merge(endpointBounds(true, startLow, startHigh), endpointBounds(false, endLow, endHigh), result);
        return result;
    }

    std::optional<DeformingRidgeSample> sample(PrismaticFoldMotion& motion,
                                             const PrismaticFoldMotion::JointVector& rates) const {
        const auto& tree = motion.posedTree();
        if (map.collapsed(tree)) {
            return std::nullopt;
        }
        const auto frame = map.frame(tree, btTransform::getIdentity());
        if (!frame.fold || !section(frame, halfHeight, halfWidth)) {
            return std::nullopt;
        }
        const auto edge = materialSupportEdge(ground, frame.normal);
        if (!edge || ((*edge)[1] - (*edge)[0]).cross(frame.axis).length() > contactPlaneRoundoff) {
            return std::nullopt;
        }

        const auto lateral = frame.start.dot(frame.axis);
        const auto edgeA = (*edge)[0].dot(frame.axis);
        const auto edgeB = (*edge)[1].dot(frame.axis);
        const auto low = btMax(lateral - halfWidth, btMin(edgeA, edgeB));
        const auto high = btMin(lateral + halfWidth, btMax(edgeA, edgeB));
        if (!(high > low)) {
            return std::nullopt;
        }
        const auto edgeWidth = low + (high - low) / 2;
        const auto ridge = (*edge)[0] + (edgeWidth - edgeA) * frame.axis;
        const auto tangent = frame.normal.cross(frame.axis);
        const auto toRidge = ridge - frame.start;
        const auto gap = -frame.normal.dot(toRidge) - halfHeight;
        const auto lowerStart = frame.point({0, -halfHeight, 0});
        const auto length = frame.axialExtent(-halfHeight);
        const auto fraction = tangent.dot(ridge - lowerStart) / length;
        const Coordinates coordinate{fraction, -halfHeight, edgeWidth - lateral};
        const auto plate = frame.point(coordinate);

        const auto [left, right] = map.endpointLinks();
        const auto leftRate = motion.pointRate(left, rates);
        const auto rightRate = motion.pointRate(right, rates);
        const auto spanRate = rightRate - leftRate;
        const auto angleRate = frame.normal.dot(spanRate) / frame.transverseLength;
        const auto angleCurvature = -2 * angleRate * tangent.dot(spanRate) / frame.transverseLength;
        const auto normalRate = -angleRate * tangent;
        const auto normalCurvature = -angleRate * angleRate * frame.normal - angleCurvature * tangent;
        const auto curvature = 2 * normalRate.dot(leftRate) - normalCurvature.dot(toRidge);

        const bool outerAtStart = !frame.fold->atStart;
        const auto outerFraction = outerAtStart ? btScalar(0) : btScalar(1);
        const auto outerPoint = frame.point({outerFraction, -halfHeight, 0});
        const auto along = outerAtStart ? btScalar(1) : btScalar(-1);
        const auto outerRate = (outerAtStart ? leftRate : rightRate) - halfHeight * normalRate;
        const auto margin = along * tangent.dot(ridge - outerPoint);
        const auto marginRate = along * (angleRate * frame.normal.dot(ridge - outerPoint) - tangent.dot(outerRate));

        DeformingRidgeSample result{coordinate, plate, ridge, frame.normal, tangent, gap, curvature,
                                    margin, marginRate, {}, {}};
        // The plane and its derivatives extend beyond the material during
        // event searches. Integration and load recording check the fraction.
        result.normalRow = materialRow(frame, coordinate, frame.normal, tree.getNumDofs());
        result.tangentRow = materialRow(frame, coordinate, tangent, tree.getNumDofs());
        return result;
    }

    bool movesAsOneSpan() const {
        const auto [left, right] = map.endpointLinks();
        // Each prismatic ancestor contributes its own independent coordinate.
        return left == right;
    }

    btScalar translatingOuterDerivative(PrismaticFoldMotion& motion,
                                        const PrismaticFoldMotion::JointVector& derivative) const {
        const auto frame = map.frame(motion.posedTree(), btTransform::getIdentity());
        const auto [left, right] = map.endpointLinks();
        const auto tangent = frame.normal.cross(frame.axis);
        return frame.fold->atStart ? tangent.dot(motion.pointRate(right, derivative)) :
                                    -tangent.dot(motion.pointRate(left, derivative));
    }

private:
    PrismaticFoldMotion::JointVector materialRow(const SpanFrame& frame, Coordinates coordinate,
                                                const btVector3& direction, int dofs) const {
        btAlignedObjectArray<btScalar> scalars;
        btAlignedObjectArray<btVector3> vectors;
        btAlignedObjectArray<btMatrix3x3> matrices;
        PrismaticFoldMotion::JointVector row(6 + dofs);
        map.fillAtCoordinates(frame, coordinate, direction, row.data(), scalars, vectors, matrices);
        return {row.begin() + 6, row.end()};
    }
};

} // namespace material_surface
