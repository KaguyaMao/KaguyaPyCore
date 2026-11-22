// Generic SI implicit spring in one actual reduced coordinate. Vehicle policy
// computes force, tangent stiffness and directional damping before this call.
#pragma once
#include <optional>
#include "BulletDynamics/Featherstone/btMultiBodyJointMotor.h"
#include "../../../main/native/articulation/tree_island.h"
#include "../../../main/native/articulation/bounded_spring.h"

class ImplicitSpring final : public btMultiBodyJointMotor {
public:
    btScalar force=0,stiffness=0,damping=0,maxForce=0;
    std::optional<btScalar> restPosition;
    ImplicitSpring(btMultiBody* body,int link)
        : btMultiBodyJointMotor(body,link,0,0) {}

    btScalar storedEnergy() const {
        if (!restPosition || !(stiffness > 0) || !(maxForce > 0)) {
            throw std::logic_error("Stored energy requires a spring with an authored equilibrium");
        }
        const auto displacement = m_bodyA->getJointPos(m_linkA) - *restPosition;
        return articulation::boundedSpringEnergy(displacement, stiffness, maxForce);
    }
    int getIslandIdA() const override {
        return articulation::treeIsland(btMultiBodyJointMotor::getIslandIdA(), m_bodyA);
    }
    int getIslandIdB() const override {
        return articulation::treeIsland(btMultiBodyJointMotor::getIslandIdB(), m_bodyB);
    }
    void createConstraintRows(btMultiBodyConstraintArray& rows,btMultiBodyJacobianData& data,
        const btContactSolverInfo& info) override {
        if(m_numDofsFinalized!=m_jacSizeBoth) finalizeMultiDof();
        const auto dt=info.m_timeStep;
        const auto denominator=damping+dt*stiffness;
        if (restPosition) force = stiffness * (m_bodyA->getJointPos(m_linkA) - *restPosition);
        if(!(denominator>0) || !(maxForce>0)) return;
        auto& row=rows.expandNonInitializing();
        const btVector3 zero(0,0,0);
        fillMultiBodyConstraint(row,data,jacobianA(0),jacobianB(0),zero,zero,zero,zero,0,info,
            -maxForce*dt,maxForce*dt,false,1,false,-force/denominator);
        row.m_orgConstraint=this;row.m_orgDofIndex=0;
        // Bullet's row stores compliance scaled by the unconstrained diagonal.
        // The common solver recovers it in velocity/impulse units.
        const auto compliance=btScalar(1)/(dt*denominator);
        const auto inverse=btScalar(1)/(btScalar(1)/row.m_jacDiagABInv+compliance);
        row.m_rhs*=inverse/row.m_jacDiagABInv;
        row.m_jacDiagABInv=inverse;
        row.m_cfm=compliance*inverse;
    }
};
