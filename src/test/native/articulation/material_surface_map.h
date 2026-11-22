// Generic endpoint-defined straight material surface; test-only multibody map.
// It does not resize/install a collider or choose vehicle tangents/corners.
#pragma once
#include <cmath>
#include "BulletDynamics/Featherstone/btMultiBody.h"
#include <stdexcept>
#include <vector>

namespace material_surface {
struct Sample {
    btVector3 point,forceA,forceB,axisTorque;
};

inline void requireFinite(const btVector3& value) {
    for(int i=0;i<3;++i) if(!std::isfinite(double(value[i])))
        throw std::invalid_argument("material surface input is nonfinite");
}

inline void validate(const btVector3& a,const btVector3& b,const btVector3& axis,
    btScalar s,btScalar h,btScalar w,const btVector3& impulse) {
    for(const auto* value:{&a,&b,&axis,&impulse}) requireFinite(*value);
    if(!std::isfinite(double(s)) || !std::isfinite(double(h)) || !std::isfinite(double(w)) ||
        s<0 || s>1 || btFabs(axis.length2()-1)>1e-12)
        throw std::invalid_argument("material fraction/director/offset is invalid");
}

// s is a material fraction, h a signed normal offset and w a lateral offset.
// axis is a unit director carried by an actual owner, independently of wheel spin.
inline Sample map(const btVector3& a,const btVector3& b,const btVector3& axis,
    btScalar s,btScalar h,btScalar w,const btVector3& impulse) {
    validate(a,b,axis,s,h,w,impulse);
    const auto d=b-a,cross=axis.cross(d);
    const btScalar scale=cross.length();
    if(!(scale>0) || !std::isfinite(double(scale)))
        throw std::invalid_argument("collapsed material surface needs an explicit finite director/empty collision policy");
    const auto normal=cross/scale;
    const auto projected=(impulse-normal*normal.dot(impulse))/scale;
    const auto directionReaction=h*projected.cross(axis);
    const auto axisReaction=w*impulse+h*d.cross(projected);
    return {(1-s)*a+s*b+h*normal+w*axis,
        (1-s)*impulse-directionReaction,s*impulse+directionReaction,axis.cross(axisReaction)};
}

// A collapsed material segment has no convex collider. Its finite material
// frame is explicit state supplied by the owner, never normalized from zero.
// This map is for material/inertia diagnostics; it creates no contact surface.
inline Sample collapsed(const btVector3& a,const btVector3& b,const btVector3& axis,
    const btVector3& normal,btScalar s,btScalar h,btScalar w,const btVector3& impulse) {
    validate(a,b,axis,s,h,w,impulse);requireFinite(normal);
    if((b-a).length2()!=0 || btFabs(normal.length2()-1)>1e-12 || btFabs(normal.dot(axis))>1e-12)
        throw std::invalid_argument("collapsed material state requires coincident endpoints and a finite orthonormal frame");
    return {(1-s)*a+s*b+h*normal+w*axis,(1-s)*impulse,s*impulse,
        h*normal.cross(impulse)+w*axis.cross(impulse)};
}

struct OwnerPoint {int link;btVector3 local;};

inline void directorRow(btMultiBody& tree, int link, const btVector3& torque, btScalar* destination,
                        btAlignedObjectArray<btScalar>& scalars, btAlignedObjectArray<btVector3>& vectors,
                        btAlignedObjectArray<btMatrix3x3>& matrices) {
    const btVector3 zero(0, 0, 0);
    tree.fillConstraintJacobianMultiDof(link, tree.localPosToWorld(link, zero), torque, zero,
                                        destination, scalars, vectors, matrices);
    for (int ancestor = link; ancestor >= 0; ancestor = tree.getParent(ancestor)) {
        const auto& joint = tree.getLink(ancestor);
        if (joint.m_jointType == btMultibodyLink::ePlanar) {
            const auto worldAxis = tree.localDirToWorld(ancestor, joint.getAxisTop(0));
            destination[6 + joint.m_dofOffset] = worldAxis.dot(torque);
        }
    }
}

inline std::vector<btScalar> row(btMultiBody& tree,const OwnerPoint& a,const OwnerPoint& b,
    int axisLink,const btVector3& axisLocal,btScalar s,btScalar h,btScalar w,const btVector3& direction,
    btAlignedObjectArray<btScalar>& scratchR,btAlignedObjectArray<btVector3>& scratchV,
    btAlignedObjectArray<btMatrix3x3>& scratchM) {
    for(int link:{a.link,b.link,axisLink}) if(link<-1 || link>=tree.getNumLinks())
        throw std::invalid_argument("material owner link is outside the current tree");
    requireFinite(a.local);requireFinite(b.local);
    const auto pa=tree.localPosToWorld(a.link,a.local),pb=tree.localPosToWorld(b.link,b.local);
    const auto axis=tree.localDirToWorld(axisLink,axisLocal);
    const auto sample=map(pa,pb,axis,s,h,w,direction);
    const int count=tree.getNumDofs()+6;
    std::vector<btScalar> result(count,0),temporary(count,0);
    const btVector3 zero(0,0,0);
    auto add=[&](int link,const btVector3& point,const btVector3& torque,const btVector3& force) {
        tree.fillConstraintJacobianMultiDof(link,point,torque,force,temporary.data(),scratchR,scratchV,scratchM);
        for(int i=0;i<count;++i) result[i]+=temporary[i];
    };
    add(a.link,pa,zero,sample.forceA);
    add(b.link,pb,zero,sample.forceB);
    // A pure director moment does virtual work tau·omega. On each planar
    // ancestor the rotational column is its world hinge axis, independent of
    // the application point. Set that entry explicitly so both the pinned
    // library and the native planar candidate contribute it exactly once.
    directorRow(tree, axisLink, sample.axisTorque, temporary.data(), scratchR, scratchV, scratchM);
    for (int dof = 0; dof < count; ++dof) result[dof] += temporary[dof];
    return result;
}
}
