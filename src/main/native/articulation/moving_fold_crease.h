#pragma once

#include "flat_fold_geometry.h"

namespace material_surface {

// The miter is a material edge of both adjacent hulls. Its position and
// curvature follow the same section vector as SpanFrame::shareFace().
class MovingFoldCrease {
public:
    struct Sample {
        btVector3 point;
        btVector3 axialDerivative;
        btVector3 axialCurvature;
        std::array<btScalar, 2> row;
    };

    struct Sweep {
        btScalar normalSlope;
        btScalar normalCurvature;
    };

    static std::optional<MovingFoldCrease> measure(PrismaticFoldMotion& motion,
            const std::vector<btMultiBodyLinkCollider*>& carriers, const std::vector<SpanHull*>& hulls,
            const btVector3& origin, const btVector3& outward, const btVector3& lateral) {
        const auto& axial = motion.axes()[1];
        if (btFabs(axial.dot(outward)) > contactAxisRoundoff ||
            btFabs(axial.dot(lateral)) > contactAxisRoundoff) {
            return std::nullopt;
        }
        const auto& a = ContactCollider::installedMap(*carriers[0]);
        const auto& b = ContactCollider::installedMap(*carriers[1]);
        const auto left = a.endpointLinks() == std::pair{0, 1} ? size_t(0) : size_t(1);
        const auto& first = left == 0 ? a : b;
        const auto& second = left == 0 ? b : a;
        if (first.endpointLinks() != std::pair{0, 1} || second.endpointLinks() != std::pair{1, 0} ||
            first.adjacentOuterLink() != 0 || second.adjacentOuterLink() != 0 ||
            first.collapsed(motion.posedTree()) || second.collapsed(motion.posedTree()) ||
            hulls[0]->sectionHalfHeight() != hulls[1]->sectionHalfHeight()) {
            return std::nullopt;
        }

        const btTransform local(btQuaternion::getIdentity(), -origin);
        const auto frames = std::array{first.frame(motion.posedTree(), local),
                                       second.frame(motion.posedTree(), local)};
        const auto& l = frames[0];
        const auto& r = frames[1];
        if (!l.fold || !r.fold || l.fold->atStart || !r.fold->atStart ||
            !parallelFoldAxis(l.axis, lateral) || !parallelFoldAxis(r.axis, lateral) ||
            l.axis.dot(r.axis) <= 0 ||
            btFabs(l.span.dot(lateral)) > contactPlaneRoundoff ||
            btFabs(r.span.dot(lateral)) > contactPlaneRoundoff ||
            (l.start + l.span - r.start).length() > contactPlaneRoundoff ||
            (l.fold->neighborSpan - r.span).length() > contactPlaneRoundoff ||
            (r.fold->neighborSpan - l.span).length() > contactPlaneRoundoff) {
            return std::nullopt;
        }
        const auto height = std::copysign(hulls[0]->sectionHalfHeight(), outward.dot(l.fold->section));
        const auto tip = r.start + height * l.fold->section;
        MovingFoldCrease crease(first, second, motion, {left, 1 - left}, frames, origin,
                                outward, lateral, height);
        for (size_t span = 0; span < 2; ++span) {
            const auto index = crease.indices[span];
            const auto section = ExtrudedSection::span(*carriers[index], lateral, origin);
            if (!section) {
                return std::nullopt;
            }
            unsigned copies = 0;
            for (const auto& vertex : section->corners) {
                const auto delta = vertex - tip;
                if ((delta - lateral * delta.dot(lateral)).length() <= contactPlaneRoundoff) {
                    ++copies;
                } else {
                    crease.margin = btMin(crease.margin, -outward.dot(delta));
                }
            }
            if (copies != 1 || crease.margin <= contactPlaneRoundoff) {
                return std::nullopt;
            }
            crease.widths[index] = {section->lateralMin, section->lateralMax};
        }
        return crease;
    }

    const auto& lateralIntervals() const { return widths; }

    bool reflects(const MovingFoldCrease& other) const {
        // Reflection in the contact plane preserves the tangential crease
        // trajectory under equal physical axial travel.
        if (btFabs(btFabs(height) - btFabs(other.height)) > contactPlaneRoundoff) {
            return false;
        }
        const auto reflect = [&](const btVector3& v) { return v - 2 * v.dot(outward) * outward; };
        auto difference = initial[1].start - other.initial[1].start;
        difference -= lateral * difference.dot(lateral);
        difference -= outward * difference.dot(outward);
        return difference.length() <= contactPlaneRoundoff &&
            (reflect(initial[0].span) - other.initial[0].span).length() <= contactPlaneRoundoff &&
            (reflect(initial[1].span) - other.initial[1].span).length() <= contactPlaneRoundoff;
    }

    std::optional<Sweep> sweep(btScalar travel) const {
        // Bound axial variation of an edge's direction on the whole trial
        // interval. The cross product with its constant rate is invariant.
        struct Bound {
            btScalar change;
            btScalar slope;
            btScalar curvature;
            btScalar length;
        };
        std::array<Bound, 2> limits;
        for (size_t span = 0; span < limits.size(); ++span) {
            const auto& frame = initial[span];
            const auto length = frame.transverseLength - travel;
            if (!(length > 0)) {
                return std::nullopt;
            }
            const auto slope = btFabs(frame.normal.dot(motion.axes()[1])) *
                    frame.transverseLength / (length * length);
            limits[span] = {slope * travel, slope, slope * (slope + 2 / length), length};
        }
        const auto variation = limits[0].change + limits[1].change;
        const auto& fold = *initial[0].fold;
        const auto denominator = fold.denominator - variation;
        if (!(denominator > 0)) {
            return std::nullopt;
        }
        const auto sectionChange = (1 + fold.section.length()) * variation / denominator;
        for (size_t span = 0; span < limits.size(); ++span) {
            const auto& limit = limits[span];
            const auto edgeChange = btFabs(height) * (sectionChange + btMax(sectionChange, limit.change));
            const auto endOffset = btFabs(height) * (initial[span].normal.distance(fold.section) +
                    sectionChange + limit.change);
            if (!(margin > edgeChange + contactPlaneRoundoff && limit.length > endOffset)) {
                return std::nullopt;
            }
        }
        // Bounds for two derivatives of (n0+n1)/(1+n0*n1).
        const auto numeratorSlope = limits[0].slope + limits[1].slope;
        const auto numeratorCurvature = limits[0].curvature + limits[1].curvature;
        const auto denominatorCurvature = numeratorCurvature + 2 * limits[0].slope * limits[1].slope;
        const auto miterSlope = (numeratorSlope + 2 * numeratorSlope / denominator) / denominator;
        const auto miterCurvature = (numeratorCurvature + 2 * miterSlope * numeratorSlope +
                2 * denominatorCurvature / denominator) / denominator;
        return Sweep{btFabs(height) * miterSlope, btFabs(height) * miterCurvature};
    }

    std::optional<Sample> sample() const {
        const btTransform local(btQuaternion::getIdentity(), -origin);
        const auto left = maps[0].frame(motion.posedTree(), local);
        const auto right = maps[1].frame(motion.posedTree(), local);
        const auto& axial = motion.axes()[1];
        const auto d0 = normalDerivatives(left, axial);
        const auto d1 = normalDerivatives(right, -axial);
        const auto& fold = *left.fold;
        const auto rate = d0.first.dot(right.normal) + left.normal.dot(d1.first);
        const auto curvature = d0.second.dot(right.normal) + 2 * d0.first.dot(d1.first) +
                left.normal.dot(d1.second);
        const auto sectionRate = (d0.first + d1.first - rate * fold.section) / fold.denominator;
        const auto sectionCurvature = (d0.second + d1.second - 2 * rate * sectionRate -
                curvature * fold.section) / fold.denominator;
        const auto axialDerivative = axial + height * sectionRate;
        const auto guideRow = -outward.dot(motion.axes()[0]);
        const auto axialRow = -outward.dot(axialDerivative);

        // Each chart at the common edge must give the same transpose.
        btAlignedObjectArray<btScalar> scalars;
        btAlignedObjectArray<btVector3> vectors;
        btAlignedObjectArray<btMatrix3x3> matrices;
        std::array<btScalar, 8> row{};
        maps[0].fillAtCoordinates(left, {1, height, 0}, -outward, row.data(), scalars, vectors, matrices);
        if (btFabs(row[6] - guideRow) > contactAxisRoundoff ||
            btFabs(row[7] - axialRow) > contactAxisRoundoff) {
            return std::nullopt;
        }
        maps[1].fillAtCoordinates(right, {0, height, 0}, -outward, row.data(), scalars, vectors, matrices);
        if (btFabs(row[6] - guideRow) > contactAxisRoundoff ||
            btFabs(row[7] - axialRow) > contactAxisRoundoff) {
            return std::nullopt;
        }
        return Sample{right.start + height * fold.section, axialDerivative, height * sectionCurvature,
                      {guideRow, axialRow}};
    }

private:
    const std::array<ContactMap, 2> maps;
    PrismaticFoldMotion& motion;
    const std::array<size_t, 2> indices;
    const std::array<SpanFrame, 2> initial;
    const btVector3 origin;
    const btVector3 outward;
    const btVector3 lateral;
    const btScalar height;
    btScalar margin = std::numeric_limits<btScalar>::infinity();
    std::array<std::pair<btScalar, btScalar>, 2> widths;

    MovingFoldCrease(const ContactMap& left, const ContactMap& right, PrismaticFoldMotion& motion,
            std::array<size_t, 2> indices, std::array<SpanFrame, 2> frames, const btVector3& origin,
            const btVector3& outward, const btVector3& lateral, btScalar height)
        : maps{left.forTrial(motion.posedTree()), right.forTrial(motion.posedTree())}, motion(motion),
          indices(indices), initial(frames), origin(origin), outward(outward), lateral(lateral), height(height) {}

    static std::pair<btVector3, btVector3> normalDerivatives(const SpanFrame& frame, const btVector3& change) {
        const auto tangent = frame.normal.cross(frame.axis);
        const auto rate = frame.normal.dot(change) / frame.transverseLength;
        const auto curvature = -2 * rate * tangent.dot(change) / frame.transverseLength;
        return {-rate * tangent, -curvature * tangent - rate * rate * frame.normal};
    }
};

} // namespace material_surface
