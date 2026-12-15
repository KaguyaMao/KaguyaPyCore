#pragma once

#include "material_span_hull.h"

namespace material_surface {
// Keep the collider's shape identity through collapse and reactivation.
class MaterialShape final : public btCompoundShape, public ContactMap, public MaterialHullOwner {
    SpanHull geometry;

public:
    MaterialShape(btMultiBodyLinkCollider& carrier, OwnerPoint start, OwnerPoint end,
                  int director, const btVector3& axis, btScalar halfHeight, btScalar halfWidth,
                  std::optional<AdjacentSpan> adjacent, std::optional<CreaseCoordinates> crease = std::nullopt)
        : btCompoundShape(false),
          ContactMap(*carrier.m_multiBody, carrier.m_link, start, end, director, axis, adjacent, crease),
          geometry(carrier, *this, halfHeight, halfWidth, this) {}

    SpanHull& spanHull() override { return geometry; }
};
} // namespace material_surface
