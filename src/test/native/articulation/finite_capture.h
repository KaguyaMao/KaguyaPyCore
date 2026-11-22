// Test-only generic three-axis Kelvin-Voigt capture in the common world solve.
// No endpoint repositioning: forces use original world attachment errors.
#pragma once
#include <cmath>
#include <stdexcept>
#include "BulletDynamics/Featherstone/btMultiBodyPoint2Point.h"
#include "BulletDynamics/Dynamics/btRigidBody.h"
#include "../../../main/native/articulation/tree_island.h"
#include "../../../main/native/articulation/tangent_anchor.h"
#include <optional>

class FiniteCapture final : public btMultiBodyPoint2Point {
    int resolvedRigidIndex = -1;
    std::optional<articulation::TangentAnchor> tangent;
    std::optional<articulation::TangentAnchor::State> tangentState;
public:
    btScalar stiffness=1152000000.,damping=19200000.;
    bool compliant=true;
    using btMultiBodyPoint2Point::btMultiBodyPoint2Point;
    int getIslandIdA() const override {
        return articulation::treeIsland(btMultiBodyPoint2Point::getIslandIdA(), m_bodyA);
    }
    int getIslandIdB() const override {
        return articulation::treeIsland(btMultiBodyPoint2Point::getIslandIdB(), m_bodyB);
    }
    const btVector3& pivotA() const {return m_pivotInA;}
    btRigidBody* rigidB() const {return m_rigidBodyB;}
    void setRigidSolverIndex(int index) { resolvedRigidIndex = index; }
    void setTangentAnchor(const articulation::TangentAnchor& anchor) {
        tangentState = anchor.evaluate(*m_bodyB);
        tangent = anchor;
    }
    const std::optional<articulation::TangentAnchor>& tangentAnchor() const { return tangent; }
    void preflightTangent() const {
        if (tangent) tangent->evaluate(*m_bodyB);
    }
    bool recordTangentForce(const btVector3& force) {
        if (!tangentState) return false;
        tangentState->transpose(*tangent, force, [&](int link, const auto&, const auto& load, const auto& torque) {
            if (link < 0) {
                m_bodyB->addBaseConstraintForce(load);
                m_bodyB->addBaseConstraintTorque(torque);
            } else {
                m_bodyB->addLinkConstraintForce(link, load);
                m_bodyB->addLinkConstraintTorque(link, torque);
            }
        });
        return true;
    }

    btVector3 separation() const {
        const auto a=m_bodyA->localPosToWorld(m_linkA,m_pivotInA);
        if (tangent) return a - tangent->evaluate(*m_bodyB).position();
        const auto b=m_bodyB ? m_bodyB->localPosToWorld(m_linkB,m_pivotInB)
            : m_rigidBodyB->getWorldTransform()*m_pivotInB;
        return a-b;
    }
    double potential() const {return compliant ? .5*double(stiffness)*separation().length2() : 0.;}

    void createConstraintRows(btMultiBodyConstraintArray& rows,btMultiBodyJacobianData& data,
        const btContactSolverInfo& info) override {
        if(!compliant) {btMultiBodyPoint2Point::createConstraintRows(rows,data,info);return;}
        if(!(stiffness>0) || !(damping>=0) || !(info.m_timeStep>0) ||
            !std::isfinite(double(stiffness)) || !std::isfinite(double(damping)) || !std::isfinite(double(info.m_timeStep)))
            throw std::invalid_argument("finite capture requires positive stiffness/dt and nonnegative damping");
        auto captureInfo=info;
        const auto denominator=damping+info.m_timeStep*stiffness;
        captureInfo.m_erp=0;
        const auto compliance=btScalar(1)/(info.m_timeStep*denominator);
        const auto a=m_bodyA->localPosToWorld(m_linkA,m_pivotInA);
        if (tangent) tangentState = tangent->evaluate(*m_bodyB);
        const auto b=tangentState ? tangentState->position() : m_bodyB ? m_bodyB->localPosToWorld(m_linkB,m_pivotInB)
            : m_rigidBodyB->getWorldTransform()*m_pivotInB;
        int rigidIndex = data.m_fixedBodyId;
        if (m_rigidBodyB) {
            rigidIndex = resolvedRigidIndex;
            resolvedRigidIndex = -1;
            if (rigidIndex < 0) {
                rigidIndex = m_rigidBodyB->isStaticObject() && !m_rigidBodyB->isKinematicObject()
                    ? data.m_fixedBodyId : m_rigidBodyB->getCompanionId();
            }
            if (rigidIndex < 0 || rigidIndex >= data.m_solverBodyPool->size()) {
                throw std::logic_error("Capture anchor is missing from the current solver island");
            }
        }
        for(int i=0;i<3;++i) {
            auto& row=rows.expandNonInitializing();
            row.m_orgConstraint=this;row.m_orgDofIndex=i;
            row.m_solverBodyIdA=data.m_fixedBodyId;
            row.m_solverBodyIdB=rigidIndex;
            btVector3 direction(0,0,0);direction[i]=-1;
            // fill returns actual relative speed even if the kinetic row is
            // zero rank. Compliance supplies a finite constitutive response.
            const auto target=-(a-b).dot(direction)*stiffness/denominator;
            std::vector<btScalar> anchorRow;
            if (tangent) anchorRow = tangent->row(*m_bodyB, *tangentState, -direction, data);
            auto speed=fillMultiBodyConstraint(row,data,nullptr,anchorRow.empty() ? nullptr : anchorRow.data(),btVector3(0,0,0),direction,a,b,0,captureInfo,
                -m_maxAppliedImpulse,m_maxAppliedImpulse,false,1,false,target);
            if (m_rigidBodyB) {
                // The tree already includes this step's applied loads. The
                // rigid solver body carries its free velocity in two pieces.
                const auto& rigid = data.m_solverBodyPool->at(rigidIndex);
                speed = row.m_contactNormal2.dot(rigid.m_linearVelocity + rigid.m_externalForceImpulse)
                      + row.m_relpos2CrossNormal.dot(rigid.m_angularVelocity + rigid.m_externalTorqueImpulse);
                for (int dof = 0; dof < 6 + m_bodyA->getNumDofs(); ++dof) {
                    speed += data.m_jacobians[row.m_jacAindex + dof] * m_bodyA->getVelocityVector()[dof];
                }
            }
            const auto original = row.m_jacDiagABInv;
            btScalar kinetic = original > 0 ? btScalar(1) / original : btScalar(0);
            if (m_bodyA == m_bodyB) {
                // The two signed endpoint impulses act on the same generalized
                // velocities. The kinetic diagonal is (Ja+Jb) M^-1 (Ja+Jb)^T.
                kinetic = 0;
                for (int dof = 0; dof < 6 + m_bodyA->getNumDofs(); ++dof) {
                    const int aIndex = row.m_jacAindex + dof;
                    const int bIndex = row.m_jacBindex + dof;
                    const auto jacobian = data.m_jacobians[aIndex] + data.m_jacobians[bIndex];
                    const auto response = data.m_deltaVelocitiesUnitImpulse[aIndex]
                                        + data.m_deltaVelocitiesUnitImpulse[bIndex];
                    kinetic += jacobian * response;
                }
            }
            row.m_jacDiagABInv=btScalar(1)/(kinetic+compliance);
            row.m_rhs=(target-speed)*row.m_jacDiagABInv;
            row.m_cfm=compliance*row.m_jacDiagABInv;
        }
    }
};
