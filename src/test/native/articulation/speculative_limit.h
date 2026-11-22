// Generic prismatic/revolute travel limits generated before boundary crossing.
#pragma once
#include "BulletDynamics/Featherstone/btMultiBodyJointLimitConstraint.h"

class SpeculativeLimit final : public btMultiBodyJointLimitConstraint {
public:
    SpeculativeLimit(btMultiBody* body,int link,btScalar lower,btScalar upper)
        : btMultiBodyJointLimitConstraint(body,link,lower,upper) {
        setMaxAppliedImpulse(SIMD_INFINITY);
    }
    void createConstraintRows(btMultiBodyConstraintArray& rows,btMultiBodyJacobianData& data,
        const btContactSolverInfo& info) override {
        if(m_numDofsFinalized!=m_jacSizeBoth) finalizeMultiDof();
        const auto position=m_bodyA->getJointPos(m_linkA);
        for(int side=0;side<2;++side) {
            auto& row=rows.expandNonInitializing();
            row.m_orgConstraint=this;row.m_orgDofIndex=side;
            row.m_multiBodyA=m_bodyA;row.m_multiBodyB=m_bodyB;
            const auto gap=side==0 ? position-getLowerBound() : getUpperBound()-position;
            // Positive gap permits approach only as far as this exact stop;
            // existing penetration retains Bullet's authored ERP correction.
            const auto target=gap>=0 ? -gap/info.m_timeStep : -gap*info.m_erp/info.m_timeStep;
            const btVector3 zero(0,0,0);
            const auto rate=fillMultiBodyConstraint(row,data,jacobianA(side),jacobianB(side),
                zero,zero,zero,zero,0,info,0,m_maxAppliedImpulse);
            row.m_rhs=(target-rate)*row.m_jacDiagABInv;
            row.m_rhsPenetration=0;
        }
    }
};
