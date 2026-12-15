#pragma once

#include "fold_pair_step.h"
#include "guided_fold_transaction.h"

namespace material_surface {
// The supported guide has two reciprocal material spans, a swept prismatic
// stop and prescribed terrain. Express support and gravity in the guide frame.
inline std::optional<GuidedFoldTransaction::Binding> guidedFoldBinding(btMultiBodyDynamicsWorld& world, double dt) {
    if (world.getNumConstraints() != 0 || !(dt > 0)) {
        return std::nullopt;
    }
    SweptPrismaticLimit* limit = nullptr;
    for (int i = 0; i < world.getNumMultiBodyConstraints(); ++i) {
        if (auto* candidate = dynamic_cast<SweptPrismaticLimit*>(world.getMultiBodyConstraint(i))) {
            if (limit) {
                return std::nullopt;
            }
            limit = candidate;
        }
    }
    if (!limit) {
        return std::nullopt;
    }
    auto& tree = *limit->getMultiBodyA();
    if (tree.getNumLinks() != 2 || limit->getLinkA() != 1 ||
        !tree.hasFixedBase() || tree.isUsingRK4Integration() || tree.getLinearDamping() || tree.getAngularDamping()) {
        return std::nullopt;
    }
    auto* left = tree.getLinkCollider(0);
    auto* right = tree.getLinkCollider(1);
    const auto* a = ContactCollider::lookup(tree, 0);
    const auto* b = ContactCollider::lookup(tree, 1);
    if (!a || !b || a->neighborLink() != 1 || b->neighborLink() != 0 ||
        a->hasInterpolatedCrease() || b->hasInterpolatedCrease() || a->contactMotion() || b->contactMotion()) {
        // The guided transaction moves a link-owned fold; an interpolated crease has none.
        return std::nullopt;
    }
    auto* first = dynamic_cast<MaterialHullOwner*>(left->getCollisionShape());
    auto* second = dynamic_cast<MaterialHullOwner*>(right->getCollisionShape());
    if (!first || !second) {
        return std::nullopt;
    }
    for (int i = 0; i < tree.getNumLinks(); ++i) {
        if (tree.getLink(i).m_jointType != btMultibodyLink::ePrismatic || tree.getJointTorque(i) ||
            !tree.getLinkForce(i).isZero() || !tree.getLinkTorque(i).isZero()) {
            return std::nullopt;
        }
    }
    const bool floatingWheels = world.getNumMultibodies() == 2 &&
            (!world.getMultiBody(0)->hasFixedBase() || !world.getMultiBody(1)->hasFixedBase());
    for (int i = 0; i < world.getNumCollisionObjects(); ++i) {
        auto* support = btRigidBody::upcast(world.getCollisionObjectArray()[i]);
        if (!support) {
            continue;
        }
        const bool permitAxial = floatingWheels && support->isStaticObject() && !support->isKinematicObject();
        auto geometry = guidedFoldGeometry(*left, *right, *limit, *support, dt, permitAxial);
        if (!geometry || !geometry->acceptsGravity(world.getGravity(), permitAxial) ||
            !geometry->startsSupported(tree, world.getGravity(), dt)) {
            continue;
        }
        btCollisionObject initialSupport;
        initialSupport.setWorldTransform(geometry->supportPose);
        initialSupport.setCollisionShape(support->getCollisionShape());
        const auto& normal = geometry->normal;
        const auto touchesSupport = [&](const btCollisionObject& plate) {
            if (geometry->supportEdge) {
                return materialEdgePatch(plate, *geometry->supportEdge, normal).has_value();
            }
            return materialFacePatch(plate, initialSupport, normal).has_value();
        };
        const double rate = tree.getJointVel(1);
        if (geometry->supportSpeed == 0) {
            // The footprint of the shrinking span is nested throughout a
            // monotone approach. If it starts unloaded, it cannot transfer
            // any normal or friction impulse to the expanding span.
            const bool restingFloating = rate == 0 && limit->hasRegionHistory() && floatingWheels &&
                    (tree.getJointPos(1) == limit->getLowerBound() || tree.getJointPos(1) == limit->getUpperBound()) &&
                    (touchesSupport(*left) || touchesSupport(*right));
            if (!restingFloating && (rate == 0 || !touchesSupport(rate > 0 ? *right : *left))) {
                continue;
            }
        } else if (!touchesSupport(*left) && !touchesSupport(*right)) {
            continue;
        }
        const double stop = rate > 0 ? limit->getUpperBound() : limit->getLowerBound();
        if (std::abs(rate) > std::abs(geometry->supportSpeed)) {
            const double outward = rate > 0 ? 1 : -1;
            const auto acceleration = permitAxial ? geometry->axialAcceleration(world.getGravity()) : 0.;
            const auto freeTravel = std::abs(rate) * dt + .5 * std::max(0., outward * acceleration) * dt * dt;
            if (acceleration == 0 ? (stop - tree.getJointPos(1)) / rate > dt :
                                    (stop - tree.getJointPos(1)) * outward > freeTravel) {
                continue;
            }
        }
        return GuidedFoldTransaction::Binding{
            tree, *left, *right, first->spanHull(), second->spanHull(), *support, *limit, std::move(geometry)};
    }
    return std::nullopt;
}

template<class OrdinaryStep>
int stepMaterialWorld(btMultiBodyDynamicsWorld& world, double dt, OrdinaryStep ordinary) {
    if (auto binding = guidedFoldBinding(world, dt)) {
        GuidedFoldTransaction transaction(world, *binding);
        if (transaction.tryAdvance(dt)) {
            return 1;
        }
    }
    if (FoldPairStep::tryAdvance(world, dt)) {
        return 1;
    }
    return ordinary();
}
} // namespace material_surface
