#pragma once

#include "BulletCollision/BroadphaseCollision/btDbvt.h"
#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "BulletCollision/CollisionShapes/btCompoundShape.h"
#include "BulletCollision/CollisionShapes/btConvexHullShape.h"
#include "BulletCollision/CollisionDispatch/btCollisionObject.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

namespace material_surface {

inline constexpr btScalar contactPlaneRoundoff = 1e-12; // metres
inline constexpr btScalar contactAxisRoundoff = 64 * std::numeric_limits<btScalar>::epsilon();

// A hull extruded along a stationary common axis has an exact 2D collision
// cross section. The lateral intervals still determine whether it can touch.
struct ExtrudedSection {
    std::array<btVector3, 4> corners;
    btScalar lateralMin;
    btScalar lateralMax;

    static std::optional<ExtrudedSection> span(const btCollisionObject& object, const btVector3& axis,
                                               const btVector3& origin) {
        auto pose = object.getWorldTransform();
        const auto* shape = object.getCollisionShape();
        if (const auto* compound = dynamic_cast<const btCompoundShape*>(shape)) {
            if (compound->getNumChildShapes() != 1) {
                return std::nullopt;
            }
            shape = compound->getChildShape(0);
            pose *= compound->getChildTransform(0);
        }
        const auto* hull = dynamic_cast<const btConvexHullShape*>(shape);
        if (!hull || hull->getNumPoints() != 8 || hull->getMargin() != 0) {
            return std::nullopt;
        }
        // SpanHull stores the end, then height, then width in vertex order.
        constexpr std::array<int, 4> outline{4, 0, 2, 6};
        ExtrudedSection section;
        pose.getOrigin() -= origin;
        const auto first = pose * hull->getScaledPoint(outline[0]);
        const auto extrusion = pose.getBasis() * (hull->getScaledPoint(5) - hull->getScaledPoint(4));
        if (!(extrusion.length2() > 0) ||
            extrusion.cross(axis).length() > contactAxisRoundoff * extrusion.length()) {
            return std::nullopt;
        }
        const auto width = extrusion.dot(axis);
        const auto side = first.dot(axis);
        section.lateralMin = side + btMin(btScalar(0), width);
        section.lateralMax = side + btMax(btScalar(0), width);
        for (size_t i = 0; i < outline.size(); ++i) {
            const auto a = pose * hull->getScaledPoint(outline[i]);
            const auto b = pose * hull->getScaledPoint(outline[i] + 1);
            if (btFabs(a.dot(axis) - side) > contactPlaneRoundoff ||
                (b - a - extrusion).length() > contactPlaneRoundoff) {
                return std::nullopt;
            }
            section.corners[i] = a;
        }
        return section;
    }

    static std::optional<ExtrudedSection> box(const btCollisionObject& support, const btVector3& axis,
                                              const btVector3& origin) {
        const auto* box = dynamic_cast<const btBoxShape*>(support.getCollisionShape());
        if (!box || box->getMargin() != 0) {
            return std::nullopt;
        }
        const auto& pose = support.getWorldTransform();
        const auto& basis = pose.getBasis();
        const auto extents = box->getHalfExtentsWithMargin();
        const auto center = pose.getOrigin() - origin;
        const auto localAxis = basis.transpose() * axis;
        const auto widthAxis = localAxis.absolute().maxAxis();
        if (basis.getColumn(widthAxis).cross(axis).length() > contactAxisRoundoff) {
            return std::nullopt;
        }
        const auto u = basis.getColumn((widthAxis + 1) % 3) * extents[(widthAxis + 1) % 3];
        const auto v = basis.getColumn((widthAxis + 2) % 3) * extents[(widthAxis + 2) % 3];
        const auto centerWidth = center.dot(axis);
        return ExtrudedSection{{center - u - v, center + u - v, center + u + v, center - u + v},
                               centerWidth - extents[widthAxis], centerWidth + extents[widthAxis]};
    }

    bool sharesWidth(const ExtrudedSection& other) const {
        return btMin(lateralMax, other.lateralMax) > btMax(lateralMin, other.lateralMin);
    }
};

struct TranslationalPath {
    btVector3 displacement;
    btVector3 velocity;
    btVector3 acceleration;

    btVector3 at(btScalar seconds) const {
        return displacement + seconds * (velocity + (seconds / 2) * acceleration);
    }

    // A coordinate can reach a turning point inside a constant-force phase.
    btDbvtAabbMm bounds(btScalar seconds) const {
        auto low = displacement;
        auto high = displacement;
        const auto end = at(seconds);
        low.setMin(end);
        high.setMax(end);
        for (int axis = 0; axis < 3; ++axis) {
            if (acceleration[axis] == 0) {
                continue;
            }
            const auto turn = -velocity[axis] / acceleration[axis];
            if (turn > 0 && turn < seconds) {
                const auto position = at(turn)[axis];
                low[axis] = btMin(low[axis], position);
                high[axis] = btMax(high[axis], position);
            }
        }
        return btDbvtAabbMm::FromMM(low, high);
    }
};

// Each outward projection is a signed plane gap. Nonpositive gaps on all
// axes are the exact overlap inequalities for the extruded convex sections.
struct TranslationContact {
    struct Plane {
        btVector3 normal;
        btScalar initialGap;

        btScalar gap(const btVector3& displacement) const {
            return initialGap + normal.dot(displacement);
        }
    };
    struct Window {
        btScalar enter;
        btScalar exit;
    };

    std::vector<Plane> planes;

    TranslationContact(const ExtrudedSection& material, const ExtrudedSection& support, const btVector3& lateral) {
        for (const auto* section : {&material, &support}) {
            for (size_t i = 0; i < section->corners.size(); ++i) {
                const auto& start = section->corners[i];
                const auto& end = section->corners[(i + 1) % section->corners.size()];
                const auto inward = (end - start).cross(lateral).normalized();
                for (const auto& axis : {inward, -inward}) {
                    if (std::any_of(planes.begin(), planes.end(), [&](const auto& existing) {
                        return axis.dot(existing.normal) > 0 &&
                               axis.cross(existing.normal).length() <= contactAxisRoundoff;
                    })) {
                        continue;
                    }
                    auto low = axis.dot(material.corners[0]);
                    auto high = axis.dot(support.corners[0]);
                    for (size_t vertex = 1; vertex < material.corners.size(); ++vertex) {
                        low = btMin(low, axis.dot(material.corners[vertex]));
                        high = btMax(high, axis.dot(support.corners[vertex]));
                    }
                    planes.push_back({axis, low - high});
                }
            }
        }
    }

    btScalar gap(const btVector3& displacement) const {
        btScalar maximum = -std::numeric_limits<btScalar>::infinity();
        for (const auto& plane : planes) {
            maximum = btMax(maximum, plane.gap(displacement));
        }
        return maximum;
    }

    std::optional<size_t> separatingPlane(const btVector3& displacement) const {
        std::optional<size_t> separating;
        for (size_t i = 0; i < planes.size(); ++i) {
            const auto distance = planes[i].gap(displacement);
            if (distance > contactPlaneRoundoff) {
                return std::nullopt;
            }
            if (distance >= -contactPlaneRoundoff) {
                if (separating) {
                    return std::nullopt;
                }
                separating = i;
            }
        }
        return separating;
    }

private:
    static void roots(const Plane& plane, const TranslationalPath& path, btScalar duration,
                      std::vector<btScalar>& events) {
        const auto a = plane.normal.dot(path.acceleration) / 2;
        const auto b = plane.normal.dot(path.velocity);
        const auto c = plane.gap(path.displacement);
        const auto add = [&](btScalar seconds) {
            if (seconds > 0 && seconds < duration) {
                events.push_back(seconds);
            }
        };
        if (a == 0) {
            if (b != 0) {
                add(-c / b);
            }
            return;
        }
        const auto halfB = b / 2;
        const auto discriminant = std::fma(-a, c, halfB * halfB);
        if (discriminant >= 0) {
            const auto numerator = -halfB - std::copysign(std::sqrt(discriminant), halfB);
            if (numerator != 0) {
                add(numerator / a);
                add(c / numerator);
            } else {
                add(-halfB / a);
            }
        }
    }

public:
    // Translation is quadratic during one phase. Each gap can change sign
    // only at its roots. Test the open intervals between consecutive roots.
    std::optional<Window> firstOverlap(const TranslationalPath& path, btScalar duration,
                                       std::optional<size_t> activePlane = std::nullopt) const {
        std::vector<btScalar> events{0, duration};
        for (size_t i = 0; i < planes.size(); ++i) {
            if (!activePlane || *activePlane != i) {
                roots(planes[i], path, duration, events);
            }
        }
        std::sort(events.begin(), events.end());
        std::optional<Window> overlap;
        for (size_t i = 1; i < events.size(); ++i) {
            if (events[i] == events[i - 1]) {
                continue;
            }
            const auto midpoint = path.at(events[i - 1] + (events[i] - events[i - 1]) / 2);
            bool intersects = true;
            for (size_t j = 0; j < planes.size(); ++j) {
                if ((!activePlane || *activePlane != j) && planes[j].gap(midpoint) > 0) {
                    intersects = false;
                    break;
                }
            }
            if (intersects) {
                if (!overlap) {
                    overlap = Window{events[i - 1], events[i]};
                } else {
                    overlap->exit = events[i];
                }
            } else if (overlap) {
                break;
            }
        }
        return overlap;
    }
};

} // namespace material_surface
