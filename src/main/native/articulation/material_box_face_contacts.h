#pragma once

#include "internal_face_contacts.h"
#include "../../../test/native/articulation/material_contact_collider.h"

#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"

#include <limits>
#include <vector>

// Exact face normals for cached material contacts on static boxes (SuperbWarfare 99A structure
// static contact, 250-row failure; exchange messages 0152-0157).
//
// Cause. At nanometre gaps between nearly parallel faces, Bullet's convex query returns normals
// tilted from the box face normal (runtime trace: 8.3e-8 to 2.7e-3 rad, exchange 0152; cold
// queries, 0142). The persistent manifold keeps that normal while it refreshes both witnesses from
// their local points, so once the material point A has slid across the face (0.4 to 2.1 mm
// observed) the stored distance (A - B) . n contains drift * tilt (up to 1.15 um) instead of A's
// clearance (about -10 pm). Rows on one face then carry contradictory targets, and a false positive
// gap also clears the point's friction.
//
// Rule. For a manifold point between a material carrier and a static box with zero collision margin
// (the terrain boxes Core installs; a margin rounds the box, so its witnesses are not on the faces,
// exchange 0154), not predicted:
//   1. The box witness B, in box coordinates b, lies on exactly one face: |b_k| equals half_k
//   within the
//      rounding of storing and transforming B, and the other two coordinates are strictly inside.
//      Or B lies on an edge that is a straight seam of one flat face of the terrain union: both
//      boxes axis-aligned, and, comparing each box's own installed world boundaries (centre +/-
//      half extent, exchange 0175), a zero-margin neighbour has its face in exactly the same plane,
//      starts exactly where this box ends across the edge, and contains B strictly along the edge.
//      The face is the edge face whose axis carries the larger stored-normal component. T-shaped
//      seam ends, boxes that meet only at a corner, steps and real gaps (however small) keep
//      Bullet's geometry.
//   2. The stored normal points out of that face (towards the material).
//   3. The material witness A projects strictly inside that face rectangle; at a seam also strictly
//      inside the neighbour's coplanar face rectangle, or onto the seam line strictly inside both
//      boxes along it (the interior of the union face).
//   4. The face is exposed at B and at A's projection: no static box touched by the same body in
//   this
//      pass covers it there (decision D8-B, the same exact test, so partial coverage is respected).
//      The projection is tested on the box whose face rectangle holds it, against the other boxes
//      only (a box never covers its own face, exchange 0176).
// Then the point's effective normal is the face's outward normal and its effective distance
// (A - B) . n_face, which is A's signed distance from the face plane because B lies on it. A, B and
// both local points are never changed: they are the point's identity for Bullet's drift-based
// retirement (with the face normal the refresh still measures B's in-plane drift against A, so a
// slid point retires as before), for seeding the private trial, and for matching solved impulses.
// Edges, vertices, ambiguous ownership, projections past the face and covered faces keep Bullet's
// geometry; predicted points keep their own entry geometry.
//
// Where it is written: only into the private trial's points, after the material end
// normalization (which needs the generated A, B, normal and distance, exchange 0149) and before
// friction clearing, prediction, internal-face removal and row assembly. The public cache receives
// the solved normal with the solved impulses only when a trial is installed
// (restoreSolvedImpulses); before a takeover is decided, public points are only read
// (effectiveDistance). Units: metres. A second application changes nothing.
namespace articulation {
namespace box_face {
// The material carrier and the zero-margin static box of a manifold covered by the rule, or false.
// `boxSecond` is true when the box is body 1.
inline bool materialBoxPair(const btPersistentManifold& manifold,
                            const btCollisionObject*& material,
                            const btCollisionObject*& box,
                            bool& boxSecond) {
    using internal_face::staticBox;
    const auto* first = manifold.getBody0();
    const auto* second = manifold.getBody1();
    if (staticBox(second) && !staticBox(first)) {
        boxSecond = true;
    } else if (staticBox(first) && !staticBox(second)) {
        boxSecond = false;
    } else {
        return false;
    }
    material = boxSecond ? first : second;
    box = boxSecond ? second : first;
    if (staticBox(box)->getMargin() != 0) {
        return false;
    }
    const auto* carrier = btMultiBodyLinkCollider::upcast(material);
    return carrier &&
           dynamic_cast<const material_surface::MaterialHullOwner*>(carrier->getCollisionShape());
}

// Static boxes other than `box` that `material` touches in this pass (the D8-B neighbour set).
inline void touchedBoxes(btPersistentManifold* const* manifolds,
                         int manifoldCount,
                         const btCollisionObject* material,
                         const btCollisionObject* box,
                         std::vector<const btCollisionObject*>& neighbours) {
    neighbours.clear();
    for (int index = 0; index < manifoldCount; ++index) {
        const auto* first = manifolds[index]->getBody0();
        const auto* second = manifolds[index]->getBody1();
        const auto* touched = first == material ? second : second == material ? first : nullptr;
        if (touched && touched != box && internal_face::staticBox(touched)) {
            neighbours.push_back(touched);
        }
    }
}

// Axis-aligned boxes and their installed world boundaries (centre -/+ half extent), compared
// exactly as D8-B does: terrain boundaries are dyadic, so equal boundaries are equal numbers and a
// real gap, even 2^-50 m, is a nonzero difference. Differences of centres would round such a gap
// away.
inline bool axisAligned(const btCollisionObject& box) {
    return box.getWorldTransform().getBasis() == btMatrix3x3::getIdentity();
}

inline btScalar lowerBound(const btCollisionObject& box, int axis) {
    const auto half = internal_face::staticBox(&box)->getHalfExtentsWithMargin();
    return box.getWorldTransform().getOrigin()[axis] - half[axis];
}

inline btScalar upperBound(const btCollisionObject& box, int axis) {
    const auto half = internal_face::staticBox(&box)->getHalfExtentsWithMargin();
    return box.getWorldTransform().getOrigin()[axis] + half[axis];
}

inline btScalar bound(const btCollisionObject& box, int axis, btScalar side) {
    return side > 0 ? upperBound(box, axis) : lowerBound(box, axis);
}

// The face of `box` that `boxWitness` lies on, as an axis and outward sign, or false when the
// witness is not on exactly one face (vertex, interior, outside, or an edge that is not a seam).
// `seam` is the neighbour that continues the face when B lies on a seam edge, otherwise null;
// `seamAxis` is then the axis the seam crosses. `towardMaterial` is the stored normal oriented from
// the box to the material; it chooses the face at a seam edge.
inline bool ownedFace(const btCollisionObject& box,
                      const btVector3& boxWitness,
                      const btVector3& towardMaterial,
                      const std::vector<const btCollisionObject*>& neighbours,
                      int& axis,
                      btScalar& side,
                      const btCollisionObject*& seam,
                      int& seamAxis) {
    constexpr auto epsilon = std::numeric_limits<btScalar>::epsilon();
    const auto& transform = box.getWorldTransform();
    const auto half = internal_face::staticBox(&box)->getHalfExtentsWithMargin();
    const auto local = transform.invXform(boxWitness);
    // B was stored as transform(localB) and is read back through invXform: each step rounds at most
    // a few epsilon of the magnitudes involved (world point, box origin, half extent).
    const auto magnitude = boxWitness.absolute().dot(btVector3(1, 1, 1)) +
                           transform.getOrigin().absolute().dot(btVector3(1, 1, 1));
    int onPlane[3];
    int planes = 0;
    for (int candidate = 0; candidate < 3; ++candidate) {
        const auto allowance = 4 * epsilon * (magnitude + half[candidate]);
        const auto fromPlane = btFabs(btFabs(local[candidate]) - half[candidate]);
        if (fromPlane <= allowance) {
            onPlane[planes] = candidate;
            ++planes;
        } else if (!(btFabs(local[candidate]) < half[candidate])) {
            return false;
        }
    }
    seam = nullptr;
    seamAxis = -1;
    if (planes == 1) {
        axis = onPlane[0];
        side = local[axis] > 0 ? 1 : -1;
        return true;
    }
    if (planes != 2 || !axisAligned(box)) {
        return false;
    }
    // An edge: the face axis k carries the larger stored-normal component, the edge crosses axis j
    // and runs along axis m.
    const auto localNormal = transform.getBasis().transpose() * towardMaterial;
    const int k = btFabs(localNormal[onPlane[0]]) >= btFabs(localNormal[onPlane[1]]) ? onPlane[0]
                                                                                     : onPlane[1];
    const int j = k == onPlane[0] ? onPlane[1] : onPlane[0];
    const int m = 3 - k - j;
    const btScalar sideK = local[k] > 0 ? 1 : -1;
    const btScalar sideJ = local[j] > 0 ? 1 : -1;
    for (const auto* neighbour : neighbours) {
        const auto* shape = internal_face::staticBox(neighbour);
        if (!shape || shape->getMargin() != 0 || !axisAligned(*neighbour)) {
            continue;
        }
        const bool coplanar = bound(*neighbour, k, sideK) == bound(box, k, sideK);
        const bool abutting = bound(*neighbour, j, -sideJ) == bound(box, j, sideJ);
        const bool alongEdge =
            lowerBound(*neighbour, m) < boxWitness[m] && boxWitness[m] < upperBound(*neighbour, m);
        if (coplanar && abutting && alongEdge) {
            axis = k;
            side = sideK;
            seam = neighbour;
            seamAxis = j;
            return true;
        }
    }
    return false;
}

// True when `point` lies strictly inside the face rectangle of `box` across `axis`. An axis-aligned
// box is compared with its own world boundaries: converting to box coordinates first can round a
// point one ulp inside the boundary onto it. A rotated box is compared in its own frame.
inline bool insideFace(const btCollisionObject& box, const btVector3& point, int axis) {
    if (axisAligned(box)) {
        for (int other = 0; other < 3; ++other) {
            if (other != axis &&
                !(lowerBound(box, other) < point[other] && point[other] < upperBound(box, other))) {
                return false;
            }
        }
        return true;
    }
    const auto half = internal_face::staticBox(&box)->getHalfExtentsWithMargin();
    const auto local = box.getWorldTransform().invXform(point);
    for (int other = 0; other < 3; ++other) {
        if (other != axis && !(btFabs(local[other]) < half[other])) {
            return false;
        }
    }
    return true;
}

// True when `point` lies on the seam line between axis-aligned `box` and `seam` (exactly on the
// shared boundary across `seamAxis`) and strictly inside both boxes along the seam: an interior
// point of the union face, though in neither rectangle's interior.
inline bool onSeamLine(const btCollisionObject& box,
                       const btCollisionObject& seam,
                       const btVector3& point,
                       int axis,
                       int seamAxis) {
    const int along = 3 - axis - seamAxis;
    // The boundary the two boxes share across the seam.
    const auto shared = lowerBound(seam, seamAxis) == upperBound(box, seamAxis)
                            ? upperBound(box, seamAxis)
                            : lowerBound(box, seamAxis);
    const bool atSeam = point[seamAxis] == shared;
    const auto low = btMax(lowerBound(box, along), lowerBound(seam, along));
    const auto high = btMin(upperBound(box, along), upperBound(seam, along));
    return atSeam && low < point[along] && point[along] < high;
}

// The exact face normal (towards the material) and distance of one contact, or false when the rule
// above does not apply. `material` is A, `boxWitness` B, `towardMaterial` the stored normal
// oriented from the box to A.
inline bool faceGeometry(const btCollisionObject& box,
                         const btVector3& material,
                         const btVector3& boxWitness,
                         const btVector3& towardMaterial,
                         const std::vector<const btCollisionObject*>& neighbours,
                         btVector3& faceNormal,
                         btScalar& distance) {
    int axis;
    btScalar side;
    const btCollisionObject* seam;
    int seamAxis;
    if (!ownedFace(box, boxWitness, towardMaterial, neighbours, axis, side, seam, seamAxis)) {
        return false;
    }
    const auto& transform = box.getWorldTransform();
    const auto localNormal = transform.getBasis().transpose() * towardMaterial;
    if (!(side * localNormal[axis] > 0)) {
        return false;
    }
    // A's projection onto the face plane (for an axis-aligned box directly in world coordinates, so
    // that A's other coordinates are kept exactly), and the box whose face holds it.
    btVector3 projection = material;
    if (axisAligned(box)) {
        projection[axis] = bound(box, axis, side);
    } else {
        auto local = transform.invXform(material);
        const auto half = internal_face::staticBox(&box)->getHalfExtentsWithMargin();
        local[axis] = side * half[axis];
        projection = transform(local);
    }
    const btCollisionObject* holder = nullptr;
    if (insideFace(box, projection, axis) ||
        (seam && onSeamLine(box, *seam, projection, axis, seamAxis))) {
        holder = &box;
    } else if (seam && insideFace(*seam, projection, axis)) {
        holder = seam;
    } else {
        return false;
    }
    btVector3 localAxis(0, 0, 0);
    localAxis[axis] = side;
    faceNormal = transform.getBasis() * localAxis;
    // Exposure: coveredFace tests rays from a face of the given box against the other boxes only.
    std::vector<const btCollisionObject*> others;
    if (holder == &box) {
        others = neighbours;
    } else {
        for (const auto* neighbour : neighbours) {
            if (neighbour != holder) {
                others.push_back(neighbour);
            }
        }
        others.push_back(&box);
    }
    if (internal_face::coveredFace(box, boxWitness, faceNormal, neighbours) ||
        internal_face::coveredFace(*holder, projection, faceNormal, others)) {
        return false;
    }
    distance = (material - boxWitness).dot(faceNormal);
    return true;
}

// The effective geometry of `contact` in `manifold` as stored by Bullet (normal on body 1,
// distance), or false when the rule does not apply. Read only.
inline bool pointGeometry(const btPersistentManifold& manifold,
                          const btManifoldPoint& contact,
                          const std::vector<const btCollisionObject*>& neighbours,
                          const btCollisionObject& box,
                          bool boxSecond,
                          btVector3& normalOnB,
                          btScalar& distance) {
    if (contact.m_contactPointFlags & BT_CONTACT_FLAG_PREDICTIVE) {
        return false;
    }
    const auto& a = boxSecond ? contact.getPositionWorldOnA() : contact.getPositionWorldOnB();
    const auto& b = boxSecond ? contact.getPositionWorldOnB() : contact.getPositionWorldOnA();
    // m_normalWorldOnB points from body 1 towards body 0.
    const auto towardMaterial = boxSecond ? contact.m_normalWorldOnB : -contact.m_normalWorldOnB;
    btVector3 faceNormal;
    if (!faceGeometry(box, a, b, towardMaterial, neighbours, faceNormal, distance)) {
        return false;
    }
    normalOnB = boxSecond ? faceNormal : -faceNormal;
    return true;
}
} // namespace box_face

// Writes the effective normal and distance into the points of one private detection pass; returns
// the number of points whose normal changed. A changed normal also drops a cached friction basis
// (BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED), which was built for the old normal.
inline int useExactBoxFaceNormals(btPersistentManifold* const* manifolds, int manifoldCount) {
    int changed = 0;
    std::vector<const btCollisionObject*> neighbours;
    for (int index = 0; index < manifoldCount; ++index) {
        auto* manifold = manifolds[index];
        const btCollisionObject* material;
        const btCollisionObject* box;
        bool boxSecond;
        if (!box_face::materialBoxPair(*manifold, material, box, boxSecond)) {
            continue;
        }
        box_face::touchedBoxes(manifolds, manifoldCount, material, box, neighbours);
        for (int point = 0; point < manifold->getNumContacts(); ++point) {
            auto& contact = manifold->getContactPoint(point);
            btVector3 normalOnB;
            btScalar distance;
            if (!box_face::pointGeometry(
                    *manifold, contact, neighbours, *box, boxSecond, normalOnB, distance)) {
                continue;
            }
            contact.m_distance1 = distance;
            if (normalOnB != contact.m_normalWorldOnB) {
                contact.m_normalWorldOnB = normalOnB;
                contact.m_contactPointFlags &= ~BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED;
                ++changed;
            }
        }
    }
    return changed;
}

// The effective distance of point `point` of `manifold`, one of `manifolds`: the face distance when
// the rule applies, otherwise Bullet's stored distance. Read only; for decisions made on the public
// cache before a takeover.
inline btScalar effectiveDistance(btPersistentManifold* const* manifolds,
                                  int manifoldCount,
                                  const btPersistentManifold& manifold,
                                  int point) {
    const auto& contact = manifold.getContactPoint(point);
    const btCollisionObject* material;
    const btCollisionObject* box;
    bool boxSecond;
    if (!box_face::materialBoxPair(manifold, material, box, boxSecond)) {
        return contact.getDistance();
    }
    std::vector<const btCollisionObject*> neighbours;
    box_face::touchedBoxes(manifolds, manifoldCount, material, box, neighbours);
    btVector3 normalOnB;
    btScalar distance;
    if (!box_face::pointGeometry(
            manifold, contact, neighbours, *box, boxSecond, normalOnB, distance)) {
        return contact.getDistance();
    }
    return distance;
}
} // namespace articulation
