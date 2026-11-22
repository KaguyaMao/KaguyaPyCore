#pragma once

#include "flat_fold_geometry.h"
#include "fold_supported_remainder.h"

namespace material_surface {

// A moving line on the common contact plane. Offset is measured in metres
// along axis and is quadratic in the normalized phase time u.
struct FoldCutPath {
    btVector3 axis;
    btScalar offset;
    btScalar linear;
    btScalar quadratic;
};

inline btVertexArray flatFoldRectangle(const FlatFoldFootprint& footprint, btScalar halfWidth,
        const btVector3& reference, const btVector3& normal) {
    const auto delta = footprint.origin - reference;
    const auto start = delta - normal.dot(delta) * normal;
    const auto end = start + footprint.length * footprint.axis;
    const auto width = (footprint.axis.cross(footprint.lateral).dot(normal) > 0 ? halfWidth : -halfWidth)
                     * footprint.lateral;
    btVertexArray rectangle;
    rectangle.push_back(start - width);
    rectangle.push_back(end - width);
    rectangle.push_back(end + width);
    rectangle.push_back(start + width);
    return rectangle;
}

inline std::vector<btScalar> flatFoldOverlapEvents(const btVertexArray& overlap,
        const std::array<FoldCutPath, 2>& paths, const btVector3& normal) {
    std::vector<btScalar> events{0, 1};
    for (const auto& path : paths) {
        for (int i = 0; i < overlap.size(); ++i) {
            stripCrossings(events, path.quadratic, path.linear, path.offset - path.axis.dot(overlap[i]));
        }
    }

    const auto& a = paths[0];
    const auto& b = paths[1];
    const auto perpendicularA = normal.cross(a.axis);
    const auto orientation = perpendicularA.dot(b.axis);
    if (btFabs(orientation) <= contactAxisRoundoff) {
        const auto sign = a.axis.dot(b.axis) > 0 ? btScalar(1) : btScalar(-1);
        stripCrossings(events, a.quadratic - sign * b.quadratic, a.linear - sign * b.linear,
                       a.offset - sign * b.offset);
    } else {
        // Solve both cut equations in the common plane. Their intersection
        // crosses an edge when that edge's plane equation vanishes. Keep
        // the signed determinant in the equation to avoid division.
        const auto perpendicularB = b.axis.cross(normal);
        for (int i = 0; i < overlap.size(); ++i) {
            const auto& start = overlap[i];
            const auto edge = overlap[(i + 1) % overlap.size()] - start;
            const auto outward = edge.cross(normal);
            const auto weightA = outward.dot(perpendicularB);
            const auto weightB = outward.dot(perpendicularA);
            stripCrossings(events, weightA * a.quadratic + weightB * b.quadratic,
                           weightA * a.linear + weightB * b.linear,
                           weightA * a.offset + weightB * b.offset - orientation * outward.dot(start));
        }
    }
    std::sort(events.begin(), events.end());
    return events;
}

} // namespace material_surface
