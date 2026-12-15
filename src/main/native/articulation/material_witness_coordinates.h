#pragma once

#include "../../../test/native/articulation/material_contact_collider.h"
#include "../../../test/native/articulation/material_span_hull.h"

#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"

#include <stdexcept>
#include <vector>

// Material coordinates of the material-side witnesses of one solve batch.
//
// A narrow-phase witness is generated against the installed hull and transported with the installed
// frame, while row assembly, impulse records and load distribution used to locate the same world
// point again in the current kinematic frame. The two frames differ slightly, so a witness on an
// end face of one was rejected by the other (99A: a 0.05 m crease half, 2.1 pm). The batch locates
// every witness once, in the frame it was generated in, and the consumers reuse those coordinates;
// fillAtCoordinates then evaluates the Jacobian at that material point in the current frame.
//
// Ordinary points: the installed frame, through SpanFrame::locateCachedWitness (the computation
// hull transport uses). Predicted points (BT_CONTACT_FLAG_PREDICTIVE): the current frame they were
// built in. A point whose generation frame rejects it is recorded as rejected, and a consumer that
// uses it reports that rejection. Manifold slots identify the surviving witnesses from filtering
// until the end of the solve, including load writeback.
namespace material_surface {
class WitnessCoordinates final : public WitnessCoordinateLookup {
  public:
    WitnessCoordinates() : previousLookup(witnessCoordinates) {
        witnessCoordinates = this;
    }

    // Capture each manifold after its internal points are removed. Removing a
    // point can move another contact into its slot, changing the pointer's identity.
    static void capture(const btPersistentManifold& manifold) {
        if (auto* batch = dynamic_cast<WitnessCoordinates*>(witnessCoordinates)) {
            batch->record(manifold, 0);
            batch->record(manifold, 1);
        }
    }

    WitnessCoordinates(const WitnessCoordinates&) = delete;
    WitnessCoordinates& operator=(const WitnessCoordinates&) = delete;

    ~WitnessCoordinates() {
        if (witnessCoordinates == this) {
            witnessCoordinates = previousLookup;
        }
    }

    // Coordinates of `point`'s material side `side` (0: body 0, 1: body 1) in this batch, if
    // recorded.
    const Coordinates* find(const btManifoldPoint* point, int side, bool& rejected) const override {
        rejected = false;
        for (const auto& entry : entries) {
            if (entry.point == point && entry.side == side) {
                rejected = entry.rejected;
                return entry.rejected ? nullptr : &entry.coordinates;
            }
        }
        return nullptr;
    }

  private:
    struct Entry {
        const btManifoldPoint* point;
        int side;
        Coordinates coordinates;
        bool rejected;
    };

    void record(const btPersistentManifold& manifold, int side) {
        const auto* object = side == 0 ? manifold.getBody0() : manifold.getBody1();
        const auto* collider = btMultiBodyLinkCollider::upcast(object);
        if (!collider || !collider->m_multiBody) {
            return;
        }
        const auto* map = ContactCollider::lookup(*collider->m_multiBody, collider->m_link);
        // A collapsed span has no frame; its contacts keep the original handling and errors.
        if (!map || manifold.getNumContacts() == 0 || map->collapsed(*collider->m_multiBody)) {
            return;
        }
        // Read-only use: spanHull() has no const overload.
        auto* owner = dynamic_cast<MaterialHullOwner*>(
            const_cast<btCollisionShape*>(collider->getCollisionShape()));
        const auto* installed = owner && owner->spanHull().installedFrame()
                                    ? &*owner->spanHull().installedFrame()
                                    : nullptr;
        const auto kinematic = map->frame(*collider->m_multiBody, btTransform::getIdentity());
        for (int index = 0; index < manifold.getNumContacts(); ++index) {
            const auto& point = manifold.getContactPoint(index);
            const auto& world =
                side == 0 ? point.getPositionWorldOnA() : point.getPositionWorldOnB();
            const auto& local = side == 0 ? point.m_localPointA : point.m_localPointB;
            const bool predicted = (point.m_contactPointFlags & BT_CONTACT_FLAG_PREDICTIVE) != 0;
            try {
                const auto coordinates = !predicted && installed
                                             ? installed->locateCachedWitness(local, world)
                                             : kinematic.locate(world);
                entries.push_back({&point, side, coordinates, false});
            } catch (const std::domain_error&) {
                // Claimed but rejected in its generation frame: a consumer that uses it reports it
                // instead of relocating in another frame.
                entries.push_back({&point, side, Coordinates{}, true});
            }
        }
    }

    std::vector<Entry> entries;
    WitnessCoordinateLookup* previousLookup = nullptr;
};
} // namespace material_surface
