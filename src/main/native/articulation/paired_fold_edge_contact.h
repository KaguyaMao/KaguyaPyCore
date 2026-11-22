#pragma once

#include "flat_fold_geometry.h"

namespace material_surface {

// Two guided folds can meet on the extrema of their installed convex
// sections. A common separating plane stays exact while the folds translate
// along the guide and their axial coordinates stay fixed.
struct PairedFoldEdgeContact {
    struct Feature {
        btVector3 point;
        btScalar low;
        btScalar high;
    };

    struct Witness {
        size_t first;
        size_t second;
        btVector3 point;
        btScalar width;
    };

    btScalar gap;
    std::vector<Witness> witnesses;

    static std::optional<PairedFoldEdgeContact> measure(const btVector3& normal, const btVector3& lateral,
            const btVector3& origin, const std::array<PrismaticFoldMotion, 2>& motions,
            const std::array<PrismaticFoldMotion::State, 2>& initial,
            const std::array<const std::vector<btMultiBodyLinkCollider*>*, 2>& carriers) {
        if (btFabs(normal.dot(lateral)) > contactAxisRoundoff) {
            return std::nullopt;
        }
        std::array<std::array<std::optional<Feature>, 2>, 2> features;
        std::array<btScalar, 2> heights;
        for (size_t owner = 0; owner < motions.size(); ++owner) {
            const auto& motion = motions[owner];
            if (initial[owner].velocity[1] != 0 || motion.gravityAndForceAcceleration()[1] != 0) {
                return std::nullopt;
            }
            const auto outward = owner == 0 ? -normal : normal;
            std::array<ExtrudedSection, 2> sections;
            auto extreme = -std::numeric_limits<btScalar>::infinity();
            for (size_t span = 0; span < sections.size(); ++span) {
                const auto section = ExtrudedSection::span(*(*carriers[owner])[span], lateral, origin);
                if (!section) {
                    return std::nullopt;
                }
                sections[span] = *section;
                for (const auto& corner : section->corners) {
                    extreme = btMax(extreme, corner.dot(outward));
                }
            }
            heights[owner] = extreme;
            for (size_t span = 0; span < sections.size(); ++span) {
                const auto& section = sections[span];
                for (const auto& corner : section.corners) {
                    if (extreme - corner.dot(outward) > contactPlaneRoundoff) {
                        continue;
                    }
                    if (features[owner][span]) {
                        return std::nullopt;
                    }
                    features[owner][span] = Feature{corner - lateral * corner.dot(lateral),
                            section.lateralMin, section.lateralMax};
                }
            }
        }

        PairedFoldEdgeContact contact{-heights[0] - heights[1], {}};
        const auto tangent = lateral.cross(normal);
        for (size_t a = 0; a < features[0].size(); ++a) {
            if (!features[0][a]) {
                continue;
            }
            const auto& first = *features[0][a];
            for (size_t b = 0; b < features[1].size(); ++b) {
                if (!features[1][b]) {
                    continue;
                }
                const auto& second = *features[1][b];
                const auto low = btMax(first.low, second.low);
                const auto high = btMin(first.high, second.high);
                if (!(high > low) || btFabs(tangent.dot(first.point - second.point)) > contactPlaneRoundoff) {
                    continue;
                }
                const auto mid = low + (high - low) / 2;
                const auto point = origin + first.point + mid * lateral;
                const auto peerPoint = origin + second.point + mid * lateral;
                if (!pureGuideRow(*(*carriers[0])[a], normal, point, motions[0].axes()[0]) ||
                    !pureGuideRow(*(*carriers[1])[b], -normal, peerPoint, motions[1].axes()[0])) {
                    return std::nullopt;
                }
                contact.witnesses.push_back({a, b, point, high - low});
            }
        }
        if (contact.witnesses.empty()) {
            return std::nullopt;
        }
        return contact;
    }

private:
    static bool pureGuideRow(const btMultiBodyLinkCollider& carrier, const btVector3& normal,
            const btVector3& point, const btVector3& guide) {
        btAlignedObjectArray<btScalar> scalars;
        btAlignedObjectArray<btVector3> vectors;
        btAlignedObjectArray<btMatrix3x3> matrices;
        std::array<btScalar, 8> row{};
        ContactCollider::installedMap(carrier).fill(point, normal, row.data(), scalars, vectors, matrices);
        // Check the transpose on each carrier. Either span's share must
        // leave the axial coordinate at rest for the whole, fixed-shape step.
        return btFabs(row[6] - normal.dot(guide)) <= contactAxisRoundoff &&
                btFabs(row[7]) <= contactAxisRoundoff;
    }
};

} // namespace material_surface
