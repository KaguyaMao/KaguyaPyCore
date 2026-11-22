// Test-only generalized material-point capture. A collider/contact adapter is
// intentionally not implied: this checks common-world owner reactions first.
#pragma once
#include "material_surface_map.h"
#include "BulletDynamics/Featherstone/btMultiBodyPoint2Point.h"

class MaterialPointConstraint final : public btMultiBodyPoint2Point {
    material_surface::OwnerPoint endpointA,endpointB;
    int directorLink;
    btVector3 directorLocal;
    btScalar fraction,height,width;
public:
    MaterialPointConstraint(btMultiBody* tree,material_surface::OwnerPoint a,material_surface::OwnerPoint b,
        int axisLink,const btVector3& axis,btScalar s,btScalar h,btScalar w,btRigidBody* body,const btVector3& bodyPoint)
        : btMultiBodyPoint2Point(tree,a.link,body,btVector3(0,0,0),bodyPoint),endpointA(a),endpointB(b),
          directorLink(axisLink),directorLocal(axis),fraction(s),height(h),width(w) {}

    void createConstraintRows(btMultiBodyConstraintArray& rows,btMultiBodyJacobianData& data,
        const btContactSolverInfo& info) override {
        const btVector3 zero(0,0,0);
        const auto p=material_surface::map(m_bodyA->localPosToWorld(endpointA.link,endpointA.local),
            m_bodyA->localPosToWorld(endpointB.link,endpointB.local),m_bodyA->localDirToWorld(directorLink,directorLocal),
            fraction,height,width,zero).point;
        const auto q=m_rigidBodyB->getWorldTransform()*m_pivotInB;
        for(int axis=0;axis<3;++axis) {
            btVector3 direction(0,0,0);direction[axis]=-1;
            auto jac=material_surface::row(*m_bodyA,endpointA,endpointB,directorLink,directorLocal,
                fraction,height,width,direction,data.scratch_r,data.scratch_v,data.scratch_m);
            auto& row=rows.expandNonInitializing();row.m_orgConstraint=this;row.m_orgDofIndex=axis;
            row.m_solverBodyIdA=data.m_fixedBodyId;row.m_solverBodyIdB=m_rigidBodyB->getCompanionId();
            fillMultiBodyConstraint(row,data,jac.data(),nullptr,zero,direction,p,q,(p-q).dot(direction),info,
                -m_maxAppliedImpulse,m_maxAppliedImpulse);
        }
    }
};
