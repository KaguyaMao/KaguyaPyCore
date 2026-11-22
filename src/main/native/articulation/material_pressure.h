#pragma once

#include "material_contact_collider.h"
#include "material_face_patch.h"
#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
#include "BulletDynamics/Dynamics/btRigidBody.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraint.h"
#include <map>
#include <tuple>
#include <unordered_map>

namespace material_surface {
// Identical normal rows determine only a total impulse. For a continuous
// coplanar strip with uniform normal compliance, the rigid limit distributes
// that total by contact area. Do this before Bullet sets the friction bounds.
class MaterialPressureGroups {
    struct Pair {
        int first;
        int second;
        btScalar fraction;
    };
    struct Face {
        int row;
        int carrier;
        int jacobian;
        btScalar area;
        btVector3 normal;
    };
    inline static thread_local MaterialPressureGroups* active = nullptr;
    MaterialPressureGroups* previous;
    std::vector<Pair> pairs;

    static bool sameComponent(btScalar a, btScalar b, btScalar roundoff) {
        const auto scale = btMax(btScalar(1), btMax(btFabs(a), btFabs(b)));
        return btFabs(a - b) <= roundoff * scale;
    }

    static bool identicalRows(const Face& a, const Face& b, const btMultiBody& tree,
                              const btMultiBodyConstraintArray& rows, const btMultiBodyJacobianData& data,
                              btScalar roundoff) {
        const auto& first = rows[a.row];
        const auto& second = rows[b.row];
        if (a.carrier == b.carrier || a.normal != b.normal ||
            !sameComponent(first.m_rhs, second.m_rhs, roundoff) ||
            !sameComponent(first.m_jacDiagABInv, second.m_jacDiagABInv, roundoff) ||
            !(first.m_jacDiagABInv > 0)) {
            return false;
        }
        for (int k = tree.hasFixedBase() ? 6 : 0; k < tree.getNumDofs() + 6; ++k) {
            if (!sameComponent(data.m_jacobians[a.jacobian + k], data.m_jacobians[b.jacobian + k], roundoff) ||
                !sameComponent(data.m_deltaVelocitiesUnitImpulse[a.jacobian + k],
                               data.m_deltaVelocitiesUnitImpulse[b.jacobian + k], roundoff)) {
                return false;
            }
        }
        return true;
    }

    // Equal point rows alone do not establish uniform compression over two
    // faces that can tilt independently. Check the normal velocity field
    // at the vertices of each affine material patch in every movable DOF.
    static bool uniformFace(const ContactMap& map, const btMultiBody& tree, const FacePatch& patch,
                            int jacobian, const btMultiBodyJacobianData& data, btScalar roundoff) {
        btAlignedObjectArray<btScalar> scalars;
        btAlignedObjectArray<btVector3> vectors;
        btAlignedObjectArray<btMatrix3x3> matrices;
        std::vector<btScalar> row(6 + tree.getNumDofs());
        for (const auto& offset : patch.offsets) {
            const auto corner = patch.origin + offset;
            try {
                map.fill(corner, patch.normal, row.data(), scalars, vectors, matrices);
            } catch (const std::domain_error&) {
                // A clipped corner outside the material coordinate domain
                // cannot certify the face. Keep its original point rows.
                return false;
            }
            for (int k = tree.hasFixedBase() ? 6 : 0; k < int(row.size()); ++k) {
                if (!sameComponent(row[k], data.m_jacobians[jacobian + k], roundoff)) {
                    return false;
                }
            }
        }
        return true;
    }

public:
    MaterialPressureGroups() : previous(active) { active = this; }
    ~MaterialPressureGroups() { active = previous; }
    MaterialPressureGroups(const MaterialPressureGroups&) = delete;
    MaterialPressureGroups& operator=(const MaterialPressureGroups&) = delete;

    static void prepare(btPersistentManifold** manifolds, int count, const btMultiBodyConstraintArray& rows,
                        const btMultiBodyJacobianData& data, btScalar rowRoundoff = 0) {
        if (!active) {
            return;
        }
        active->pairs.clear();
        if (rows.size() < 2) {
            return;
        }
        std::unordered_map<const void*, int> indices;
        for (int i = 0; i < rows.size(); ++i) {
            indices.emplace(rows[i].m_originalContactPoint, i);
        }
        using Key = std::tuple<const btMultiBody*, const btRigidBody*, int, int>;
        std::map<Key, std::vector<Face>> groups;
        for (int i = 0; i < count; ++i) {
            const auto& manifold = *manifolds[i];
            if (manifold.getNumContacts() != 1) {
                continue;
            }
            const auto* a = manifold.getBody0();
            const auto* b = manifold.getBody1();
            const bool plateFirst = btMultiBodyLinkCollider::upcast(a) != nullptr;
            const auto* plate = btMultiBodyLinkCollider::upcast(plateFirst ? a : b);
            const auto* support = btRigidBody::upcast(plateFirst ? b : a);
            if (!plate || !support || !support->isStaticOrKinematicObject() || !support->getAngularVelocity().isZero()) {
                continue;
            }
            const auto& tree = *plate->m_multiBody;
            const auto* map = ContactCollider::lookup(*plate->m_multiBody, plate->m_link);
            if (!map || map->neighborLink() < -1) {
                continue;
            }
            const auto& point = manifold.getContactPoint(0);
            const auto it = indices.find(&point);
            if (it == indices.end()) {
                continue;
            }
            const auto& row = rows[it->second];
            if (row.m_cfm != 0 || row.m_lowerLimit != 0) {
                continue;
            }
            const auto normal = plateFirst ? point.m_normalWorldOnB : -point.m_normalWorldOnB;
            const auto patch = materialFacePatch(*plate, *support, normal);
            const auto jacobian = plateFirst ? row.m_jacAindex : row.m_jacBindex;
            if (!patch || patch->normal != normal || !uniformFace(*map, tree, *patch, jacobian, data, rowRoundoff)) {
                continue;
            }
            const int peer = map->neighborLink();
            auto& faces = groups[{&tree, support, std::min(plate->m_link, peer), std::max(plate->m_link, peer)}];
            faces.push_back({it->second, plate->m_link, jacobian, patch->area, normal});
        }
        for (const auto& [key, faces] : groups) {
            if (faces.size() == 2 && identicalRows(faces[0], faces[1], *std::get<0>(key), rows, data, rowRoundoff)) {
                active->pairs.push_back({faces[0].row, faces[1].row, faces[0].area / (faces[0].area + faces[1].area)});
            }
        }
    }

    static void distribute(btMultiBodyConstraintArray& rows) {
        distribute(rows, [](btMultiBodySolverConstraint& row, btScalar impulse) {
            // The ordinary world groups exactly equal impulse responses.
            row.m_appliedImpulse = impulse;
        });
    }

    template<class Install>
    static void distribute(btMultiBodyConstraintArray& rows, Install install) {
        if (!active) {
            return;
        }
        for (const auto& pair : active->pairs) {
            auto& a = rows[pair.first];
            auto& b = rows[pair.second];
            const btScalar total = a.m_appliedImpulse + b.m_appliedImpulse;
            const btScalar first = pair.fraction * total;
            const btScalar second = total - first;
            if (first <= a.m_upperLimit && second <= b.m_upperLimit) {
                install(a, first);
                install(b, second);
            }
        }
    }
};
} // namespace material_surface
