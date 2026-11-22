#pragma once

#include "BulletCollision/CollisionShapes/btPolyhedralConvexShape.h"
#include "BulletCollision/CollisionShapes/btCompoundShape.h"
#include "BulletCollision/NarrowPhaseCollision/btPolyhedralContactClipping.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <vector>

namespace material_surface {

struct FacePatch {
    btScalar area;
    btVector3 center;
    btVector3 origin;
    std::vector<btVector3> offsets;
    btVector3 normal;
};

struct FaceIntersection {
    bool coplanar = false;
    std::optional<FacePatch> patch;
};

// Return vertices on the extremal plane of the actual eight-vertex shape
// in a common local frame. The tolerance is in metres.
inline std::vector<btVector3> supportVertices(const btCollisionObject& object, const btVector3& direction,
                                              const btVector3& origin) {
    const auto* installed = object.getCollisionShape();
    auto pose = object.getWorldTransform();
    // JNI keeps one stable wrapper while its material hull changes length.
    // A collapsed wrapper has no child, and a compound with multiple
    // children needs a specific contact child before it defines one face.
    if (const auto* compound = dynamic_cast<const btCompoundShape*>(installed)) {
        if (compound->getNumChildShapes() != 1) {
            return {};
        }
        installed = compound->getChildShape(0);
        pose *= compound->getChildTransform(0);
    }
    const auto* shape = dynamic_cast<const btPolyhedralConvexShape*>(installed);
    if (!shape || shape->getMargin() != 0 || shape->getNumVertices() != 8) {
        return {};
    }
    std::array<btVector3, 8> vertices;
    btScalar extent = -SIMD_INFINITY;
    for (int i = 0; i < 8; ++i) {
        shape->getVertex(i, vertices[i]);
        vertices[i] = pose.getBasis() * vertices[i]
                    + (pose.getOrigin() - origin);
        extent = btMax(extent, direction.dot(vertices[i]));
    }
    std::vector<btVector3> corners;
    for (const auto& v : vertices) {
        if (extent - direction.dot(v) <= 1e-12) {
            corners.push_back(v);
        }
    }
    return corners;
}

// The four extremal vertices are ordered about the same normal so the clip
// half-planes point outward.
inline btVertexArray contactQuad(const btCollisionObject& object, const btVector3& normal,
                                 const btVector3& origin, bool maximum) {
    btVertexArray face;
    auto corners = supportVertices(object, maximum ? normal : -normal, origin);
    if (corners.size() != 4) {
        return face;
    }
    btVector3 center(0, 0, 0);
    for (const auto& corner : corners) {
        center += corner;
    }
    center /= 4;
    btVector3 u, v;
    btPlaneSpace1(normal, u, v);
    auto angle = [&](const btVector3& p) {
        return std::atan2(v.dot(p - center), u.dot(p - center));
    };
    std::sort(corners.begin(), corners.end(), [&](const auto& a, const auto& b) { return angle(a) < angle(b); });
    for (const auto& corner : corners) {
        face.push_back(corner);
    }
    return face;
}

inline void clipMaterialFace(btVertexArray& polygon, const btVertexArray& boundary,
                             const btVector3& inward) {
    for (int i = 0; i < boundary.size() && polygon.size() >= 3; ++i) {
        const auto& start = boundary[i];
        const auto outward = (boundary[(i + 1) % boundary.size()] - start).cross(inward);
        btVertexArray clipped;
        btPolyhedralContactClipping::clipFace(polygon, clipped, outward, -outward.dot(start));
        polygon = clipped;
    }
}

inline FaceIntersection intersectMaterialFaces(const btCollisionObject& plate,
                                               const btCollisionObject& support,
                                               const btVector3& inward) {
    const auto& origin = support.getWorldTransform().getOrigin();
    auto polygon = contactQuad(plate, inward, origin, false);
    const auto boundary = contactQuad(support, inward, origin, true);
    if (polygon.size() != 4 || boundary.size() != 4 ||
        btFabs(inward.dot(polygon[0] - boundary[0])) > 1e-12) {
        return {};
    }
    clipMaterialFace(polygon, boundary, inward);
    btScalar area = 0;
    btVector3 moment(0, 0, 0);
    for (int i = 1; i + 1 < polygon.size(); ++i) {
        const auto triangle = inward.dot((polygon[i] - polygon[0]).cross(polygon[i + 1] - polygon[0])) / 2;
        area += triangle;
        moment += triangle * (polygon[0] + polygon[i] + polygon[i + 1]) / 3;
    }
    if (!(area > 0)) {
        return {true, std::nullopt};
    }
    const auto faceNormal = (boundary[1] - boundary[0]).cross(boundary[2] - boundary[0]).normalized();
    FacePatch result{area, origin + moment / area, origin, {}, faceNormal};
    for (int i = 0; i < polygon.size(); ++i) {
        result.offsets.push_back(polygon[i]);
    }
    return {true, std::move(result)};
}

inline std::optional<FacePatch> materialFacePatch(const btCollisionObject& plate,
                                                  const btCollisionObject& support,
                                                  const btVector3& inward) {
    return intersectMaterialFaces(plate, support, inward).patch;
}

using SupportEdge = std::array<btVector3, 2>;

struct EdgePatch {
    btScalar length;
    btVector3 center;
};

inline std::optional<SupportEdge> materialSupportEdge(const btCollisionObject& support, const btVector3& normal) {
    const auto& origin = support.getWorldTransform().getOrigin();
    const auto vertices = supportVertices(support, normal, origin);
    if (vertices.size() != 2) {
        return std::nullopt;
    }
    return SupportEdge{origin + vertices[0], origin + vertices[1]};
}

// Clip the segment against the underside of a plate in their common
// separating plane. Both patch length and the returned witness use SI units.
inline std::optional<EdgePatch> materialEdgePatch(const btCollisionObject& plate, const SupportEdge& edge,
                                                  const btVector3& normal) {
    const auto direction = edge[1] - edge[0];
    const auto polygon = contactQuad(plate, normal, edge[0], false);
    if (polygon.size() != 4 || btFabs(normal.dot(polygon[0])) > 1e-12 ||
        btFabs(normal.dot(direction)) > 1e-12) {
        return std::nullopt;
    }
    btScalar first = 0;
    btScalar last = 1;
    for (int i = 0; i < polygon.size(); ++i) {
        const auto& a = polygon[i];
        const auto side = polygon[(i + 1) % polygon.size()] - a;
        const auto outward = side.cross(normal);
        const auto startDistance = -outward.dot(a);
        const auto endDistance = outward.dot(direction - a);
        if (startDistance > 0 && endDistance > 0) {
            return std::nullopt;
        }
        if (startDistance > 0) {
            first = btMax(first, startDistance / (startDistance - endDistance));
        } else if (endDistance > 0) {
            last = btMin(last, startDistance / (startDistance - endDistance));
        }
    }
    const auto length = (last - first) * direction.length();
    if (!(length > 0)) {
        return std::nullopt;
    }
    return EdgePatch{length, edge[0] + ((first + last) / 2) * direction};
}
} // namespace material_surface
