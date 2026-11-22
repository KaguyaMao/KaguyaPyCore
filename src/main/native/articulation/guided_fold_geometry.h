#pragma once

#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "BulletDynamics/Dynamics/btRigidBody.h"
#include "material_contact_collider.h"
#include "material_face_patch.h"
#include "swept_prismatic_limit.h"

namespace material_surface {
// Angular roundoff allowance for dot products of normalized double axes.
inline constexpr btScalar guidedDirectionTolerance = 64 * std::numeric_limits<btScalar>::epsilon();

struct GuidedFoldGeometry {
    btVector3 axis;
    btVector3 normal;
    btVector3 origin;
    btVector3 start;
    btVector3 end;
    btTransform supportPose;
    btScalar supportSpeed;
    btScalar lowEdge;
    btScalar highEdge;
    std::optional<SupportEdge> supportEdge;

    btScalar coordinate(const btVector3& point) const {
        return axis.dot(point - origin);
    }

    bool acceptsGravity(const btVector3& gravity, bool permitAxial = false) const {
        const auto alongNormal = gravity.dot(normal);
        const auto tangential = gravity - alongNormal * normal;
        const auto unsupported = permitAxial ? tangential - gravity.dot(axis) * axis : tangential;
        return alongNormal < 0 && unsupported.length() <= -alongNormal * guidedDirectionTolerance;
    }

    double axialAcceleration(const btVector3& gravity) const {
        const auto projection = gravity.dot(axis);
        return btFabs(projection) > gravity.length() * guidedDirectionTolerance ? projection : 0.;
    }

    bool startsSupported(const btMultiBody& tree, const btVector3& gravity, btScalar dt) const {
        // Cancellation of one step of normal gravity leaves a velocity error
        // on this scale. The preparation still accounts for its momentum.
        const auto roundoff = guidedDirectionTolerance * btFabs(gravity.dot(normal)) * dt;
        return btFabs(tree.getJointVel(0)) <= roundoff;
    }

    btTransform supportAt(btScalar seconds) const {
        auto pose = supportPose;
        pose.getOrigin() += (seconds * supportSpeed) * axis;
        return pose;
    }
};

inline std::optional<GuidedFoldGeometry> guidedFoldGeometry(
        const btMultiBodyLinkCollider& left, const btMultiBodyLinkCollider& right,
        const SweptPrismaticLimit& limit, const btRigidBody& support, btScalar dt, bool admitStaticEdges = false) {
    const auto* box = dynamic_cast<const btBoxShape*>(support.getCollisionShape());
    if (!box || box->getMargin() != 0 || !support.isStaticOrKinematicObject()) {
        return std::nullopt;
    }

    const auto& tree = *left.m_multiBody;
    const int joint = limit.getLinkA();
    auto axis = tree.localDirToWorld(joint, tree.getLink(joint).getAxisBottom(0));
    auto normal = tree.localDirToWorld(0, tree.getLink(0).getAxisBottom(0));
    if (!(axis.length2() > 0) || !(normal.length2() > 0)) {
        return std::nullopt;
    }
    axis.normalize();
    normal.normalize();
    if (btFabs(axis.dot(normal)) > guidedDirectionTolerance) {
        return std::nullopt;
    }

    const auto leftEnds = ContactCollider::installedMap(left).endpoints(tree);
    const auto rightEnds = ContactCollider::installedMap(right).endpoints(tree);
    const auto lower = limit.getLowerBound();
    const auto upper = limit.getUpperBound();
    // Use the prismatic coordinate's origin. Calculate differences locally
    // so a translation of the assembly does not change the travel bounds.
    const auto origin = leftEnds.first - lower * axis;
    constexpr btScalar lengthTolerance = 1e-12; // metres, geometric closure
    if (leftEnds.second.distance(rightEnds.first) > lengthTolerance ||
        (leftEnds.second - leftEnds.first).distance((tree.getJointPos(joint) - lower) * axis) >
                lengthTolerance ||
        (rightEnds.second - leftEnds.first).distance((upper - lower) * axis) > lengthTolerance) {
        return std::nullopt;
    }

    // Bullet uses the current collision transform for static terrain. Only a
    // kinematic support has an authored target for the upcoming interval.
    auto pose = support.getWorldTransform();
    auto target = pose;
    if (support.isKinematicObject()) {
        if (!support.getMotionState()) {
            return std::nullopt;
        }
        pose = support.getInterpolationWorldTransform();
        support.getMotionState()->getWorldTransform(target);
    } else if (!support.getLinearVelocity().isZero() || !support.getAngularVelocity().isZero()) {
        return std::nullopt;
    }
    const auto translation = target.getOrigin() - pose.getOrigin();
    const auto distance = translation.dot(axis);
    const bool fixedOrientation = pose.getBasis() == target.getBasis();
    if ((translation - distance * axis).length() > lengthTolerance || !fixedOrientation) {
        return std::nullopt;
    }

    // The strip integral uses axial event bounds. An aligned box supplies
    // a face or, when rotated about the guide axis, one actual top edge.
    const auto boxAxis = pose.getBasis().transpose() * axis;
    const auto boxNormal = pose.getBasis().transpose() * normal;
    const auto aligned = [](const btVector3& direction) {
        const auto absolute = direction.absolute();
        return absolute[absolute.maxAxis()] >= 1 - guidedDirectionTolerance &&
               absolute.x() + absolute.y() + absolute.z() <= 1 + guidedDirectionTolerance;
    };
    if (!aligned(boxAxis)) {
        return std::nullopt;
    }
    std::optional<SupportEdge> edge;
    if (!aligned(boxNormal)) {
        if (!admitStaticEdges || !support.isStaticObject() || support.isKinematicObject()) {
            return std::nullopt;
        }
        edge = materialSupportEdge(support, normal);
        if (!edge) {
            return std::nullopt;
        }
    }
    const auto center = axis.dot(pose.getOrigin() - origin);
    const auto axialHalfExtent = boxAxis.absolute().dot(box->getHalfExtentsWithMargin());
    return GuidedFoldGeometry{axis, normal, origin, leftEnds.first, rightEnds.second, pose, distance / dt,
                              center - axialHalfExtent, center + axialHalfExtent, edge};
}

// The extremal rectangle or axial edge in the guide frame, in metres.
// Each region retains its original Bullet collider.
struct GuidedSupportRegion {
    const btRigidBody& body;
    double minAxial;
    double maxAxial;
    double minLateral;
    double maxLateral;
    double height;
    std::optional<SupportEdge> edge;

    bool overlaps(const GuidedSupportRegion& other) const {
        constexpr double roundoff = 1e-12;
        if (std::min(maxAxial, other.maxAxial) - std::max(minAxial, other.minAxial) <= roundoff) {
            return false;
        }
        if (edge && other.edge) {
            return std::abs(minLateral - other.minLateral) <= roundoff;
        }
        return std::min(maxLateral, other.maxLateral) - std::max(minLateral, other.minLateral) > roundoff;
    }

    static GuidedSupportRegion measure(const btRigidBody& support, const GuidedFoldGeometry& geometry) {
        const auto width = geometry.axis.cross(geometry.normal);
        if (const auto& edge = geometry.supportEdge) {
            const auto start = (*edge)[0] - geometry.origin;
            const auto end = (*edge)[1] - geometry.origin;
            const auto center = (start + end) / 2;
            const auto lateral = width.dot(center);
            const auto axialA = geometry.axis.dot(start);
            const auto axialB = geometry.axis.dot(end);
            return {support, btMin(axialA, axialB), btMax(axialA, axialB), lateral, lateral,
                    geometry.normal.dot(center), edge};
        }
        const auto& pose = support.getWorldTransform();
        const auto basis = pose.getBasis().transpose();
        const auto radius = static_cast<const btBoxShape&>(*support.getCollisionShape()).getHalfExtentsWithMargin();
        const auto center = pose.getOrigin() - geometry.origin;
        const auto lateral = width.dot(center);
        const auto halfWidth = (basis * width).absolute().dot(radius);
        const auto top = geometry.normal.dot(center) + (basis * geometry.normal).absolute().dot(radius);
        return {support, geometry.lowEdge, geometry.highEdge, lateral - halfWidth, lateral + halfWidth,
                top, std::nullopt};
    }
};

} // namespace material_surface
