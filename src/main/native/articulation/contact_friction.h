#pragma once

#include "weighted_row.h"
#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btMultiBodySolverConstraint.h"
#include "BulletCollision/NarrowPhaseCollision/btManifoldPoint.h"

namespace articulation {
// Per-island workspace. Solver row addresses are valid from setup until writeback.
// A pair may have both a hard stop and a compliant normal on the same support.
class ContactFriction {
    using Row = btMultiBodySolverConstraint;
    struct Contact {
        const WeightedRow::Pair* source = nullptr;
        Row* normal = nullptr;
        Row* compliant = nullptr;
        Row* forward = nullptr;
        Row* lateral = nullptr;
        btScalar coefficient = 0;

        btScalar load() const {
            const btScalar hard = normal ? btScalar(normal->m_appliedImpulse) : 0;
            const btScalar soft = compliant ? btScalar(compliant->m_appliedImpulse) : 0;
            return btMax(btScalar(0), hard + soft);
        }
    };
    struct Group {
        const WeightedRow::Group* settings;
        btMultiBody* tree;
        std::vector<Contact> points;
    };
    std::vector<Group> groups;
    int activeGroups = 0;

public:
    bool prepare(btMultiBodyConstraint** rows, int count) {
        activeGroups = 0;
        for (int i = 0; i < count; ++i) {
            auto* row = dynamic_cast<WeightedRow*>(rows[i]);
            if (!row || !row->group) continue;
            if (activeGroups == int(groups.size())) groups.emplace_back();
            auto& group = groups[activeGroups++];
            group.settings = row->group.get();
            group.tree = row->getMultiBodyA();
            group.points.clear();
        }
        return activeGroups != 0;
    }

    // Passive groups need a stable tangent frame but no conveyor speed. Install
    // it once per manifold on the solving thread, before Bullet converts rows.
    void passiveFrames(btPersistentManifold** manifolds, int count) const {
        for (int i = 0; i < count; ++i) {
            auto& manifold = *manifolds[i];
            const auto* a = manifold.getBody0();
            const auto* b = manifold.getBody1();
            const bool fixedA = a->isStaticObject();
            const auto* ground = fixedA ? a : b;
            if (!ground->isStaticObject() || ground->isKinematicObject()) continue;
            const auto* link = btMultiBodyLinkCollider::upcast(fixedA ? b : a);
            if (!link) continue;
            for (int g = 0; g < activeGroups; ++g) {
                const auto& group = groups[g];
                const auto& settings = *group.settings;
                if (group.tree != link->m_multiBody || settings.passiveAxle.fuzzyZero()) continue;
                const auto& links = settings.links;
                if (std::find(links.begin(), links.end(), link->m_link) == links.end()) continue;
                for (int k = 0; k < manifold.getNumContacts(); ++k) {
                    auto& cp = manifold.getContactPoint(k);
                    const auto n = fixedA ? -cp.m_normalWorldOnB : cp.m_normalWorldOnB;
                    auto forward = settings.passiveAxle.cross(n);
                    cp.m_contactMotion1 = 0;
                    cp.m_contactMotion2 = 0;
                    cp.m_appliedImpulseLateral1 = 0;
                    cp.m_appliedImpulseLateral2 = 0;
                    if (n.y() < settings.minUp || forward.length2() < 1e-10) {
                        cp.m_contactPointFlags &= ~BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED;
                        cp.m_combinedFriction = settings.wallFriction;
                        continue;
                    }
                    cp.m_combinedFriction = settings.longitudinal;
                    cp.m_lateralFrictionDir1 = forward.normalized();
                    cp.m_lateralFrictionDir2 = n.cross(cp.m_lateralFrictionDir1);
                    cp.m_contactPointFlags |= BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED;
                }
                break;
            }
        }
    }

    void collect(btMultiBodyConstraintArray& weighted, btMultiBodyConstraintArray& normals,
                 btMultiBodyConstraintArray& tangents, int fixedBody) {
        if (!activeGroups) return;
        for (int i = 0; i < weighted.size(); ++i) {
            auto& row = weighted[i];
            auto* source = dynamic_cast<WeightedRow*>(row.m_orgConstraint);
            if (!source || !source->contact) continue;
            const auto owner = source->contact->owner.lock();
            for (int g = 0; g < activeGroups; ++g) {
                auto& group = groups[g];
                if (owner.get() != group.settings) continue;
                auto& points = group.points;
                auto point = std::find_if(points.begin(), points.end(), [&](const Contact& item) {
                    return item.source == source->contact.get();
                });
                if (point == points.end()) {
                    points.push_back(Contact{source->contact.get()});
                    point = points.end() - 1;
                }
                point->coefficient = owner->longitudinal;
                switch (source->role) {
                    case WeightedRow::Role::Normal: point->normal = &row; break;
                    case WeightedRow::Role::Compliant: point->compliant = &row; break;
                    case WeightedRow::Role::Forward: point->forward = &row; break;
                    case WeightedRow::Role::Lateral: point->lateral = &row; break;
                    default: break;
                }
                break;
            }
        }
        for (int i = 0; i < normals.size(); ++i) {
            auto& row = normals[i];
            const int first = row.m_frictionIndex;
            if (first < 0 || first + 1 >= tangents.size() || tangents[first + 1].m_frictionIndex != i) continue;
            const auto* contact = static_cast<const btManifoldPoint*>(row.m_originalContactPoint);
            if (!contact || !(contact->m_contactPointFlags & BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED)) continue;
            for (int g = 0; g < activeGroups; ++g) {
                auto& group = groups[g];
                int link;
                if (row.m_multiBodyA == group.tree && !row.m_multiBodyB && row.m_solverBodyIdB == fixedBody) link = row.m_linkA;
                else if (row.m_multiBodyB == group.tree && !row.m_multiBodyA && row.m_solverBodyIdA == fixedBody) link = row.m_linkB;
                else continue;
                const auto& links = group.settings->links;
                if (std::find(links.begin(), links.end(), link) == links.end()) continue;
                group.points.push_back(Contact{nullptr, &row, nullptr, &tangents[first], &tangents[first + 1],
                        btMin(group.settings->longitudinal, tangents[first].m_friction)});
                break;
            }
        }
    }

    // Use current normal impulses, including the first sweep. Correct the actual
    // generalized velocities through Bullet's row solver before the next sweep.
    template<typename Apply>
    void project(Apply apply) {
        for (int g = 0; g < activeGroups; ++g) {
            const auto& group = groups[g];
            btScalar load = 0;
            for (const auto& p : group.points) {
                if (p.forward && p.lateral) load += p.load();
            }
            const btScalar limit = load > 0 ? group.settings->budget / load : 0;
            for (const auto& p : group.points) {
                const btScalar normal = p.load();
                if (!p.forward || !p.lateral || normal <= 0 || p.coefficient <= 0) {
                    if (p.forward) apply(*p.forward, 0);
                    if (p.lateral) apply(*p.lateral, 0);
                    continue;
                }
                const btScalar longitudinal = p.coefficient * normal;
                const btScalar lateral = btMin(p.coefficient, group.settings->lateral) * normal;
                const btScalar bound = btMin(longitudinal, limit * normal);
                btScalar lowBound = -bound;
                btScalar highBound = bound;
                if (group.settings->driveSign != 0) {
                    const btScalar roll = btMin(bound, group.settings->rollingRatio * normal);
                    const int rowSign = (p.forward->m_multiBodyA == group.tree) ? 1 : -1;
                    if (group.settings->driveSign * rowSign > 0) {
                        lowBound = -roll;
                    } else {
                        highBound = roll;
                    }
                }
                const btScalar x = btClamped(btScalar(p.forward->m_appliedImpulse), lowBound, highBound);
                const btScalar y = p.lateral->m_appliedImpulse;
                const btScalar norm2 = (x / longitudinal) * (x / longitudinal) + (y / lateral) * (y / lateral);
                const btScalar scale = norm2 > 1 ? btScalar(1) / btSqrt(norm2) : btScalar(1);
                apply(*p.forward, x * scale);
                apply(*p.lateral, y * scale);
                if (p.source) {
                    p.forward->m_lowerLimit = lowBound;
                    p.forward->m_upperLimit = highBound;
                    p.lateral->m_lowerLimit = -lateral;
                    p.lateral->m_upperLimit = lateral;
                }
            }
        }
    }
};
} // namespace articulation
