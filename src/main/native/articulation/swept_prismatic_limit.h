#pragma once

#include "BulletDynamics/Featherstone/btMultiBody.h"
#include "BulletDynamics/Featherstone/btMultiBodyJointLimitConstraint.h"
#include "BulletDynamics/ConstraintSolver/btContactSolverInfo.h"
#include <stdexcept>

// Prismatic stop with linear free travel or a simultaneous end-of-interval
// velocity bound when other contact rows can change the approach velocity.
class SweptPrismaticLimit final : public btMultiBodyJointLimitConstraint {
public:
    SweptPrismaticLimit(btMultiBody* body, int link, btScalar lower, btScalar upper)
        : btMultiBodyJointLimitConstraint(body, link, lower, upper) {
        if (body->getLink(link).m_jointType != btMultibodyLink::ePrismatic || !(lower < upper)) {
            throw std::invalid_argument("Swept limit requires an ordered prismatic travel interval");
        }
    }

    struct StepState {
        btScalar arrivalSeconds;
        bool regionHistory;
    };

    StepState stepState() const { return {arrivalSeconds, regionHistory}; }

    void installStepState(StepState state) {
        arrivalSeconds = state.arrivalSeconds;
        regionHistory = state.regionHistory;
        impactSide = -1;
    }

    btScalar arrivalTime() const { return arrivalSeconds; }

    void recordMaterialArrival(btScalar seconds) {
        arrivalSeconds = seconds;
        regionHistory = true;
    }
    bool hasRegionHistory() const { return regionHistory; }

    void useCoupledInterval(bool enabled) { coupledInterval = enabled; }

    void createConstraintRows(btMultiBodyConstraintArray& rows, btMultiBodyJacobianData& data,
                              const btContactSolverInfo& info) override {
        arrivalSeconds = 0;
        regionHistory = false;
        impactSide = -1;
        if (coupledInterval) {
            createIntervalRows(rows, data, info);
            return;
        }
        btMultiBodyJointLimitConstraint::createConstraintRows(rows, data, info);
        const btScalar velocity = m_bodyA->getJointVel(m_linkA);
        const int side = velocity > 0 ? 1 : 0;
        const btScalar gap = getPosition(side);
        if (!(gap > 0 && gap < btFabs(velocity) * info.m_timeStep)) {
            return;
        }
        arrivalSeconds = gap / btFabs(velocity);
        impactSide = side;
        auto& row = rows.expandNonInitializing();
        row.m_orgConstraint = this;
        row.m_orgDofIndex = side;
        const btVector3 zero(0, 0, 0);
        fillMultiBodyConstraint(row, data, jacobianA(side), jacobianB(side), zero, zero,
                                zero, zero, 0, info, 0, m_maxAppliedImpulse);
        const auto& joint = m_bodyA->getLink(m_linkA);
        const auto axis = joint.m_cachedWorldTransform.getBasis() * joint.m_axes[0].m_bottomVec;
        row.m_contactNormal1 = side ? -axis : axis;
        row.m_contactNormal2 = -row.m_contactNormal1;
        row.m_relpos1CrossNormal.setZero();
        row.m_relpos2CrossNormal.setZero();
    }

    void transportImpact(btMultiBodySolverConstraint& row, btMultiBodyJacobianData& data,
                         btScalar stepSeconds) const {
        if (row.m_orgDofIndex != impactSide || row.m_appliedImpulse == 0) {
            return;
        }
        // Integral of velocity = dt*v_after - t_hit*delta_v. Bullet adds
        // split velocity only during transport and keeps v_after as momentum.
        const btScalar scale = -row.m_appliedImpulse * (arrivalSeconds / stepSeconds);
        const auto& response = data.m_deltaVelocitiesUnitImpulse;
        m_bodyA->applyDeltaSplitVeeMultiDof(&response[row.m_jacAindex], scale);
        m_bodyB->applyDeltaSplitVeeMultiDof(&response[row.m_jacBindex], scale);
    }

private:
    void createIntervalRows(btMultiBodyConstraintArray& rows, btMultiBodyJacobianData& data,
                            const btContactSolverInfo& info) {
        if (m_numDofsFinalized != m_jacSizeBoth) {
            finalizeMultiDof();
        }
        const auto position = m_bodyA->getJointPos(m_linkA);
        const auto& joint = m_bodyA->getLink(m_linkA);
        const auto axis = joint.m_cachedWorldTransform.getBasis() * joint.m_axes[0].m_bottomVec;
        const btVector3 zero(0, 0, 0);
        for (int side = 0; side < 2; ++side) {
            const auto gap = side == 0 ? position - getLowerBound() : getUpperBound() - position;
            setPosition(side, gap);
            // At a positive gap, admit any inward velocity whose integrated
            // displacement stays inside the interval. Existing penetration
            // uses the world's authored ERP.
            const auto target = gap >= 0 ? -gap / info.m_timeStep : -gap * info.m_erp / info.m_timeStep;
            auto& row = rows.expandNonInitializing();
            row.m_orgConstraint = this;
            row.m_orgDofIndex = side;
            const auto rate = fillMultiBodyConstraint(row, data, jacobianA(side), jacobianB(side),
                    zero, zero, zero, zero, 0, info, 0, m_maxAppliedImpulse);
            row.m_contactNormal1 = side == 0 ? axis : -axis;
            row.m_contactNormal2 = -row.m_contactNormal1;
            row.m_relpos1CrossNormal.setZero();
            row.m_relpos2CrossNormal.setZero();
            row.m_rhs = (target - rate) * row.m_jacDiagABInv;
            row.m_rhsPenetration = 0;
        }
    }

    bool coupledInterval = false;
    bool regionHistory = false;
    int impactSide = -1;
    btScalar arrivalSeconds = 0;
};
