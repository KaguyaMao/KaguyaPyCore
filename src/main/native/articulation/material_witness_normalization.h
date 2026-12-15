#pragma once

#include "internal_face_contacts.h"
#include "../../../test/native/articulation/material_contact_collider.h"
#include "../../../test/native/articulation/material_span_hull.h"

#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"

#include <cmath>
#include <limits>

// Material witnesses reconstructed by the narrow phase.
//
// Bullet's convex contact stores the material-side point as A = B + distance * normal, built from
// the terrain-side point B. When B lies on an end face of a material span and the contact normal is
// not parallel to that face, A leaves the face tangentially by at most |distance| (99A: a 0.05 m
// crease half, distance 15.6 nm, normal tilt 1.8e-4, A 2.1 pm beyond the start face;
// SpanFrame::locate allows only storage rounding, about 1e-14 m, and rejects it).
//
// At the entry of a material solve, before any row, record or load uses the point, such a witness
// is moved back onto the face it left, along p = g - n (g . n) / (n . n) where g is the face
// gradient and n the contact normal: (A - B) . n, the normal gap, is unchanged. Only an overshoot
// proven to be this reconstruction (B on the face, A - B explaining the rest) is corrected; any
// other overshoot is a real misassignment and is left for SpanFrame::locate to reject. Units:
// metres.
namespace material_surface {
namespace witness_normalization {
// The installed frame (carrier-local) expressed in world coordinates: points take the full
// transform, directions only the rotation, lengths are unchanged. Correcting in world coordinates
// avoids the inverse-transform rounding of B, which exceeds locate's allowance.
inline SpanFrame frameInWorld(const SpanFrame& local, const btTransform& transform) {
    auto world = local;
    const auto& rotation = transform.getBasis();
    world.start = transform(local.start);
    world.span = rotation * local.span;
    world.axis = rotation * local.axis;
    world.normal = rotation * local.normal;
    if (world.fold) {
        world.fold->neighborSpan = rotation * local.fold->neighborSpan;
        world.fold->neighborNormal = rotation * local.fold->neighborNormal;
        world.fold->section = rotation * local.fold->section;
    }
    return world;
}

// Signed overshoot of `point` beyond the crossed end face and SpanFrame::locate's rounding
// allowance for it, computed with the same formulas as locate for that end.
struct Overshoot {
    btScalar outside;
    btScalar allowance;
};

inline Overshoot overshoot(const SpanFrame& frame, const btVector3& point, bool startFace) {
    constexpr auto epsilon = std::numeric_limits<btScalar>::epsilon();
    const auto offset = point - frame.start;
    const auto height = offset.dot(frame.normal);
    const auto extent = frame.axialExtent(height);
    const auto tangent = frame.normal.cross(frame.axis);
    const auto fraction = (offset - height * frame.section(true)).dot(tangent) / extent;
    const auto endpoint = startFace ? frame.start : frame.start + frame.span;
    const auto gradient = tangent - frame.normal * frame.section(startFace).dot(tangent);
    const auto allowance =
        epsilon * gradient.absolute().dot(point.absolute() + endpoint.absolute()) +
        32 * epsilon * extent;
    return {extent * (startFace ? -fraction : fraction - 1), allowance};
}

// Check the three stored coordinates against Bullet's reconstruction after its local/world
// round trip. The allowance scales with the arithmetic operands in each coordinate, in metres.
inline bool
matchesReconstruction(const btVector3& material, const btVector3& other, const btVector3& advance) {
    constexpr auto epsilon = std::numeric_limits<btScalar>::epsilon();
    const auto error = (material - other - advance).absolute();
    const auto allowance =
        (4 * epsilon) * (material.absolute() + other.absolute() + advance.absolute());
    return error.x() <= allowance.x() && error.y() <= allowance.y() && error.z() <= allowance.z();
}

// A point on the end plane must also lie inside the installed rectangular section. The
// axial component is checked by returnToFace; here both coordinates and bounds are in metres.
inline bool withinEndSection(const SpanFrame& frame,
                             bool startFace,
                             const btVector3& point,
                             const SpanHull& hull) {
    constexpr auto epsilon = std::numeric_limits<btScalar>::epsilon();
    const auto endpoint = startFace ? frame.start : frame.start + frame.span;
    const auto fromStart = point - frame.start;
    const auto fromEnd = point - endpoint;
    const auto height = fromStart.dot(frame.normal);
    const auto width = fromEnd.dot(frame.axis);
    const auto heightError =
        4 * epsilon * frame.normal.absolute().dot(point.absolute() + frame.start.absolute());
    const auto widthError =
        4 * epsilon * frame.axis.absolute().dot(point.absolute() + endpoint.absolute());
    return std::abs(height) <= hull.sectionHalfHeight() + heightError &&
           std::abs(width) <= hull.sectionHalfWidth() + widthError;
}

// Preserve the gap along the narrow-phase normal while returning its reconstructed witness
// to the material end. In the raw zero-margin box pass the paired anchor may lie inside
// the span axially. A crossing in that pass must follow the complete reconstruction vector
// and the resulting witness must lie on the finite installed end section.
inline bool returnToFace(const SpanFrame& frame,
                         btVector3& material,
                         const btVector3& other,
                         const btVector3& contactNormal,
                         btScalar distance,
                         const SpanHull* installedHull = nullptr) {
    const auto offset = material - frame.start;
    const auto height = offset.dot(frame.normal);
    const auto extent = frame.axialExtent(height);
    if (!(extent > 0)) {
        return false;
    }
    const auto tangent = frame.normal.cross(frame.axis);
    const auto fraction = (offset - height * frame.section(true)).dot(tangent) / extent;
    if (!(fraction < 0 || fraction > 1)) {
        return false;
    }
    const bool startFace = fraction < 0;
    const auto materialSide = overshoot(frame, material, startFace);
    const auto otherSide = overshoot(frame, other, startFace);
    if (!(materialSide.outside > materialSide.allowance)) {
        return false;
    }
    // The reconstruction moves A from B by distance * normal; its share along the outward face
    // direction is what A gains over B. The outward direction is -gradient at the start face.
    const auto gradient = tangent - frame.normal * frame.section(startFace).dot(tangent);
    const auto reconstructed = distance * contactNormal.dot(startFace ? -gradient : gradient);
    const bool onEnd = std::abs(otherSide.outside) <= otherSide.allowance;
    if (!onEnd) {
        if (!installedHull || otherSide.outside > 0) {
            return false;
        }
        const auto opposite = overshoot(frame, other, !startFace);
        if (opposite.outside > opposite.allowance ||
            !matchesReconstruction(material, other, distance * contactNormal)) {
            return false;
        }
    }
    if (!(std::abs(materialSide.outside - otherSide.outside - reconstructed) <=
          materialSide.allowance + otherSide.allowance)) {
        return false;
    }
    const btScalar target = startFace ? 0 : frame.transverseLength;
    const auto along =
        gradient - contactNormal * (gradient.dot(contactNormal) / contactNormal.length2());
    const auto rate = along.dot(gradient);
    if (!(std::abs(rate) > 0)) {
        return false;
    }
    const auto corrected = material + along * ((target - offset.dot(gradient)) / rate);
    if (!onEnd && !withinEndSection(frame, startFace, corrected, *installedHull)) {
        return false;
    }
    material = corrected;
    return true;
}
} // namespace witness_normalization

// Applies the correction to every manifold point that has a material carrier on either side.
// Returns the number of moved witnesses. Repeated calls move nothing further.
inline int normalizeMaterialWitnesses(btPersistentManifold* const* manifolds,
                                      int manifoldCount,
                                      bool rawBoxContacts = false) {
    int moved = 0;
    for (int index = 0; index < manifoldCount; ++index) {
        auto* manifold = manifolds[index];
        for (int side = 0; side < 2; ++side) {
            const auto* object = side == 0 ? manifold->getBody0() : manifold->getBody1();
            const auto* collider = btMultiBodyLinkCollider::upcast(object);
            if (!collider || !collider->m_multiBody) {
                continue;
            }
            const auto* map = ContactCollider::lookup(*collider->m_multiBody, collider->m_link);
            // A collapsed span has no frame; its contacts keep the original handling and errors.
            if (!map || manifold->getNumContacts() == 0 || map->collapsed(*collider->m_multiBody)) {
                continue;
            }
            // Witnesses are generated against, and transported with, the installed hull's frame in
            // carrier-local coordinates; use it when present, else the current frame in world
            // coordinates. Read-only use: spanHull() has no const overload.
            auto* owner = dynamic_cast<MaterialHullOwner*>(
                const_cast<btCollisionShape*>(collider->getCollisionShape()));
            const auto* installed = owner && owner->spanHull().installedFrame()
                                        ? &*owner->spanHull().installedFrame()
                                        : nullptr;
            const auto& transform = object->getWorldTransform();
            // The installed hull's frame in world coordinates when present, else the current frame.
            const auto frame = installed
                                   ? witness_normalization::frameInWorld(*installed, transform)
                                   : map->frame(*collider->m_multiBody, btTransform::getIdentity());
            const SpanHull* rawBoxSpan = nullptr;
            if (rawBoxContacts && installed) {
                const auto* other = side == 0 ? manifold->getBody1() : manifold->getBody0();
                const auto* box = articulation::internal_face::staticBox(other);
                if (box && box->getMargin() == 0) {
                    rawBoxSpan = &owner->spanHull();
                }
            }
            for (int point = 0; point < manifold->getNumContacts(); ++point) {
                auto& contact = manifold->getContactPoint(point);
                const auto& otherWorld =
                    side == 0 ? contact.getPositionWorldOnB() : contact.getPositionWorldOnA();
                // m_normalWorldOnB points from body 1 towards body 0; the material side's
                // reconstruction runs along it when the carrier is body 0 and against it when it is
                // body 1.
                const auto towardMaterial =
                    side == 0 ? contact.m_normalWorldOnB : -contact.m_normalWorldOnB;
                auto material =
                    side == 0 ? contact.getPositionWorldOnA() : contact.getPositionWorldOnB();
                const auto* rawHull =
                    contact.m_contactPointFlags & BT_CONTACT_FLAG_PREDICTIVE ? nullptr : rawBoxSpan;
                const bool returned = witness_normalization::returnToFace(
                    frame, material, otherWorld, towardMaterial, contact.getDistance(), rawHull);
                if (!returned) {
                    continue;
                }
                const auto world = material;
                const auto local = transform.invXform(material);
                if (side == 0) {
                    contact.m_positionWorldOnA = world;
                    contact.m_localPointA = local;
                } else {
                    contact.m_positionWorldOnB = world;
                    contact.m_localPointB = local;
                }
                ++moved;
            }
        }
    }
    return moved;
}
} // namespace material_surface
