#pragma once

#include "material_surface_map.h"
#include <algorithm>
#include <limits>
#include <optional>

namespace material_surface {
struct Coordinates {
    btScalar fraction;
    btScalar height;
    btScalar width;
};

struct SpanFrame {
    btVector3 start;
    btVector3 span;
    btVector3 axis;
    btVector3 normal;
    btScalar transverseLength;
    struct Fold {
        bool atStart;
        btVector3 neighborSpan;
        btVector3 neighborNormal;
        btScalar neighborLength;
        btVector3 section;
        btScalar denominator;
    };
    std::optional<Fold> fold;

    static SpanFrame between(const btVector3& a, const btVector3& b, const btVector3& director) {
        requireFinite(b);
        return fromSpan(a, b - a, director);
    }

    static SpanFrame fromSpan(const btVector3& start, const btVector3& span, const btVector3& director) {
        validate(start, span, director, 0, 0, 0, btVector3(0, 0, 0));
        const auto perpendicular = director.cross(span);
        const auto length = perpendicular.length();
        if (!(length > 0) || !std::isfinite(length)) {
            throw std::domain_error("Material collision requires a finite, noncollapsed span");
        }
        return {start, span, director, perpendicular / length, length, std::nullopt};
    }

    void shareFace(bool atStart, const btVector3& neighborSpan) {
        if (neighborSpan == btVector3(0, 0, 0)) return;
        const auto cross = axis.cross(neighborSpan);
        const auto length = cross.length();
        if (!(length > 0) || !std::isfinite(length)) throw std::domain_error("Undefined adjacent span normal");
        setSharedFace(atStart, neighborSpan, cross / length, length);
    }

    // For two spans evaluated with the same director, the neighboring frame
    // already contains the normalized edge and length needed by the miter.
    void shareFace(bool atStart, const SpanFrame& neighbor) {
        setSharedFace(atStart, neighbor.span, neighbor.normal, neighbor.transverseLength);
    }

    btVector3 section(bool startFace) const {
        return fold && startFace == fold->atStart ? fold->section : normal;
    }

    bool hasSameCoordinates(const SpanFrame& other) const {
        return start == other.start && span == other.span && axis == other.axis &&
               normal == other.normal && transverseLength == other.transverseLength &&
               section(true) == other.section(true) && section(false) == other.section(false);
    }

    btScalar axialExtent(btScalar height) const {
        return transverseLength + height * (section(false) - section(true)).dot(normal.cross(axis));
    }

    btVector3 point(Coordinates coordinate) const {
        const auto offset = section(true).lerp(section(false), coordinate.fraction);
        return start + coordinate.fraction * span + coordinate.height * offset + coordinate.width * axis;
    }

    Coordinates locate(const btVector3& point) const {
        return locate(point, nullptr);
    }

    Coordinates locateCachedWitness(const btVector3& local, const btVector3& world) const {
        return locate(local, &world);
    }

private:
    void setSharedFace(bool atStart, const btVector3& neighborSpan, const btVector3& neighborNormal,
            btScalar neighborLength) {
        const auto denominator = 1 + normal.dot(neighborNormal);
        if (!(denominator > 1e-12)) {
            throw std::domain_error("Opposed spans have no finite shared face");
        }
        // Both outward normal projections of the common section vector equal one.
        fold = Fold{atStart, neighborSpan, neighborNormal, neighborLength,
                    (normal + neighborNormal) / denominator, denominator};
    }

    Coordinates locate(const btVector3& point, const btVector3* cachedWorldPoint) const {
        requireFinite(point);
        const auto offset = point - start;
        // Reciprocal basis also handles a span oblique to the director.
        const auto height = offset.dot(normal);
        const auto extent = axialExtent(height);
        if (!(extent > 0)) throw std::domain_error("Fold face crosses the opposite end");
        const auto tangent = normal.cross(axis);
        auto fraction = (offset - height * section(true)).dot(tangent) / extent;
        if (!std::isfinite(fraction)) {
            throw std::domain_error("Manifold witness lies beyond the installed material span");
        }
        if (fraction < 0 || fraction > 1) {
            const bool beforeStart = fraction < 0;
            const auto endpoint = beforeStart ? start : start + span;
            const auto gradient = tangent - normal * section(beforeStart).dot(tangent);
            const auto outside = extent * (beforeStart ? -fraction : fraction - 1);
            // Clipped witnesses and endpoints have been rounded in their
            // storage frame. Project those coordinate errors onto the face
            // normal in metres, then include the existing local arithmetic
            // allowance for the dimensionless material inverse.
            constexpr auto epsilon = std::numeric_limits<btScalar>::epsilon();
            auto roundoff = epsilon * gradient.absolute().dot(point.absolute() + endpoint.absolute());
            if (cachedWorldPoint) {
                // Bullet rounds the witness in world coordinates before storing
                // it in the carrier frame. The inverse rotation preserves the
                // Euclidean norm of this input error. The local inverse below
                // projects that error onto the material end face in metres.
                requireFinite(*cachedWorldPoint);
                const auto& world = *cachedWorldPoint;
                const auto worldRoundoff = std::hypot(world.x(), world.y(), world.z()) * (epsilon / 2);
                roundoff += gradient.length() * worldRoundoff;
            }
            if (outside > roundoff + 32 * epsilon * extent) {
                throw std::domain_error("Manifold witness lies beyond the installed material span");
            }
        }
        fraction = std::clamp(fraction, btScalar(0), btScalar(1));
        return {fraction, height, (offset - fraction * span).dot(axis)};
    }

public:
    // Transpose of point(s,h,w) at fixed material coordinates. The third
    // endpoint receives load through the neighboring span's unit normal.
    struct Reaction {
        btVector3 first, second, neighbor, torque;
    };
    Reaction reaction(Coordinates c, const btVector3& impulse) const {
        const btVector3 zero(0, 0, 0);
        Reaction result{(1 - c.fraction) * impulse, c.fraction * impulse, zero, zero};
        btVector3 normalLoad = c.height * impulse;
        btVector3 directorLoad = c.width * impulse;
        auto edgeLoad = [&](const btVector3& edge, const btVector3& n, btScalar length, const btVector3& load) {
            // The derivative of a unit normal acts only on its tangent
            // plane. The cross products annihilate exactly parallel loads
            // even when the computed unit length differs by a few ulps.
            const auto projected = n.cross(load.cross(n)) / length;
            directorLoad += edge.cross(projected);
            return projected.cross(axis);
        };
        if (fold) {
            const auto weight = fold->atStart ? 1 - c.fraction : c.fraction;
            const auto faceLoad = normalLoad * (weight / fold->denominator);
            const auto correction = faceLoad.dot(fold->section);
            normalLoad = (1 - weight) * normalLoad + faceLoad - correction * fold->neighborNormal;
            const auto transfer = edgeLoad(fold->neighborSpan, fold->neighborNormal, fold->neighborLength,
                                           faceLoad - correction * normal);
            if (fold->atStart) {
                result.first += transfer;
                result.neighbor -= transfer;
            } else {
                result.second -= transfer;
                result.neighbor += transfer;
            }
        }
        const auto transfer = edgeLoad(span, normal, transverseLength, normalLoad);
        result.first -= transfer;
        result.second += transfer;
        result.torque = axis.cross(directorLoad);
        return result;
    }
};
}
