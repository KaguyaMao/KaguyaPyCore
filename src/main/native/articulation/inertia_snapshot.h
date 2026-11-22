// Private articulated-inertia evaluation. Never admitted to a world or stepped.
#pragma once

#include "BulletDynamics/Featherstone/btMultiBody.h"

#include <memory>
#include <stdexcept>

namespace articulation {

inline std::unique_ptr<btMultiBody> inertiaSnapshot(const btMultiBody& source) {
    auto trial = std::make_unique<btMultiBody>(source.getNumLinks(),
                                               source.getBaseMass(),
                                               source.getBaseInertia(),
                                               source.hasFixedBase(),
                                               false);
    // Establish DOF/position counts using the public setup methods. Link values
    // are then copied exactly, including nonstandard but valid planar bases.
    for (int index = 0; index < source.getNumLinks(); ++index) {
        const auto& link = source.getLink(index);
        const bool disableParentCollision =
            (link.m_flags & BT_MULTIBODYLINKFLAGS_DISABLE_PARENT_COLLISION) != 0;
        switch (link.m_jointType) {
        case btMultibodyLink::eFixed:
            trial->setupFixed(index,
                              link.m_mass,
                              link.m_inertiaLocal,
                              link.m_parent,
                              link.m_zeroRotParentToThis,
                              link.m_eVector,
                              link.m_dVector);
            break;
        case btMultibodyLink::ePrismatic:
            trial->setupPrismatic(index,
                                  link.m_mass,
                                  link.m_inertiaLocal,
                                  link.m_parent,
                                  link.m_zeroRotParentToThis,
                                  link.getAxisBottom(0),
                                  link.m_eVector,
                                  link.m_dVector,
                                  disableParentCollision);
            break;
        case btMultibodyLink::eRevolute:
            trial->setupRevolute(index,
                                 link.m_mass,
                                 link.m_inertiaLocal,
                                 link.m_parent,
                                 link.m_zeroRotParentToThis,
                                 link.getAxisTop(0),
                                 link.m_eVector,
                                 link.m_dVector,
                                 disableParentCollision);
            break;
        case btMultibodyLink::eSpherical:
            trial->setupSpherical(index,
                                  link.m_mass,
                                  link.m_inertiaLocal,
                                  link.m_parent,
                                  link.m_zeroRotParentToThis,
                                  link.m_eVector,
                                  link.m_dVector,
                                  disableParentCollision);
            break;
        case btMultibodyLink::ePlanar:
            // A safe temporary basis avoids the pinned reverse-axis defect.
            // The exact original basis replaces it before any evaluation.
            trial->setupPlanar(index,
                               link.m_mass,
                               link.m_inertiaLocal,
                               link.m_parent,
                               link.m_zeroRotParentToThis,
                               btVector3(1, 0, 0),
                               link.m_eVector,
                               disableParentCollision);
            break;
        default:
            throw std::invalid_argument("Inertia query requires fully configured links");
        }
    }
    trial->finalizeMultiDof();
    trial->setWorldToBaseRot(source.getWorldToBaseRot());
    trial->setBasePos(source.getBasePos());
    trial->setBaseVel(source.getBaseVel());
    trial->setBaseOmega(source.getBaseOmega());
    trial->setBaseCollider(const_cast<btMultiBodyLinkCollider*>(source.getBaseCollider()));
    for (int index = 0; index < source.getNumLinks(); ++index) {
        trial->getLink(index) = source.getLink(index);
        // Borrowed colliders are read only for their static/kinematic flags;
        // btMultiBody does not own them. No writer receives a borrowed feedback.
        trial->getLink(index).m_jointFeedback = nullptr;
        if (source.getLink(index).m_dofCount > 0) {
            trial->setJointVelMultiDof(index, source.getJointVelMultiDof(index));
        }
    }
    return trial;
}

// A world trial owns its collider instances and integrates the same external
// loads and damping as the admitted tree.
inline std::unique_ptr<btMultiBody> dynamicsSnapshot(const btMultiBody& source) {
    auto trial = inertiaSnapshot(source);
    trial->setBaseCollider(nullptr);
    for (int link = 0; link < trial->getNumLinks(); ++link) {
        trial->getLink(link).m_collider = nullptr;
    }
    trial->addBaseForce(source.getBaseForce());
    trial->addBaseTorque(source.getBaseTorque());
    trial->setLinearDamping(source.getLinearDamping());
    trial->setAngularDamping(source.getAngularDamping());
    trial->setUseGyroTerm(source.getUseGyroTerm());
    trial->setHasSelfCollision(source.hasSelfCollision());
    trial->setMaxCoordinateVelocity(source.getMaxCoordinateVelocity());
    trial->setMaxAppliedImpulse(source.getMaxAppliedImpulse());
    trial->useRK4Integration(source.isUsingRK4Integration());
    trial->useGlobalVelocities(source.isUsingGlobalVelocities());
    return trial;
}

} // namespace articulation
