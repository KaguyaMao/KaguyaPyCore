// Isolated exact planar adapter: all planar joint DOFs are free, so world COM
// planar coordinates are an invertible coordinate change, not rigid captures.
// Only the common candidate solve advances states. Stock ABA/solve/integration
// are not run and then corrected. Production worlds never select this adapter.
#pragma once
#include "implicit_planar.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "btBulletDynamicsCommon.h"
#include "finite_capture.h"

class ImplicitBulletWorld : public btMultiBodyDynamicsWorld {
    btMultiBody& tree;
    btMultiBody& other;
    btRigidBody& plate;
    btRigidBody& ground;
    implicit_planar::World candidate;
    bool pending=false;
    std::vector<FiniteCapture*> installedCaptures;
    std::vector<std::array<double,2>> reactions;
    static double angle(const btTransform& pose) {const auto y=pose.getBasis().getColumn(1);return std::atan2(double(y.z()),double(y.y()));}
    static implicit_planar::Body readBody(const btTransform& pose,const btVector3& v,const btVector3& w,double mass,double inertia) {
        const auto axis=pose.getBasis().getColumn(0);
        if(axis.distance(btVector3(1,0,0))>1e-12 || std::abs(double(pose.getOrigin().x()))>1e-12 || std::abs(double(v.x()))>1e-12 || std::abs(double(w.y()))+std::abs(double(w.z()))>1e-12)
            throw std::invalid_argument("implicit planar adapter rejects nonplanar state");
        return {mass,inertia,{double(pose.getOrigin().y()),double(pose.getOrigin().z()),angle(pose)},
            {double(v.y()),double(v.z()),double(w.x())}};
    }
    static btTransform pose(const implicit_planar::Body& b) {
        return btTransform(btQuaternion(btVector3(1,0,0),b.q[2]),btVector3(0,b.q[0],b.q[1]));
    }
    static btVector3 velocity(const implicit_planar::Body& b) {return btVector3(0,b.v[0],b.v[1]);}
    static void baseState(btMultiBody& body,const implicit_planar::Body& b) {
        body.setBaseWorldTransform(pose(b));body.setBaseVel(velocity(b));body.setBaseOmega(btVector3(b.v[2],0,0));
    }
    void read() {
        if(tree.getNumLinks()!=2||other.getNumLinks()!=0||tree.hasFixedBase()||other.hasFixedBase())
            throw std::invalid_argument("implicit planar adapter requires two free-base trees and two full planar links");
        for(int l=0;l<2;++l){const auto& link=tree.getLink(l);
            if(link.m_jointType!=btMultibodyLink::ePlanar||link.m_parent!=-1||std::abs(double(link.getAxisTop(0).x()))!=1||
                link.m_zeroRotParentToThis!=btQuaternion::getIdentity())throw std::invalid_argument("implicit planar adapter cannot replace constrained/reoriented coordinates");
            for(int d=0;d<3;++d)if(tree.getJointTorqueMultiDof(l)[d]!=0)throw std::invalid_argument("implicit planar adapter cannot drop joint torque");}
        btAlignedObjectArray<btQuaternion> rotations;btAlignedObjectArray<btVector3> origins;
        tree.forwardKinematics(rotations,origins);other.forwardKinematics(rotations,origins);
        btVector3 omega[3],v[3];tree.compTreeLinkVelocities(omega,v);
        candidate.bodies.clear();
        candidate.bodies.push_back(readBody(tree.getBaseWorldTransform(),tree.getBaseVel(),tree.getBaseOmega(),tree.getBaseMass(),tree.getBaseInertia().x()));
        for(int link=0;link<2;++link) {
            btTransform t(tree.localFrameToWorld(link,btMatrix3x3::getIdentity()),tree.localPosToWorld(link,btVector3(0,0,0)));
            candidate.bodies.push_back(readBody(t,tree.localDirToWorld(link,v[link+1]),tree.localDirToWorld(link,omega[link+1]),tree.getLinkMass(link),tree.getLinkInertia(link).x()));
        }
        candidate.bodies.push_back(readBody(other.getBaseWorldTransform(),other.getBaseVel(),other.getBaseOmega(),other.getBaseMass(),other.getBaseInertia().x()));
        if(!(plate.getInvMass()>0)||!(plate.getInvInertiaDiagLocal().x()>0))throw std::invalid_argument("implicit planar adapter requires finite dynamic rigid material");
        candidate.bodies.push_back(readBody(plate.getWorldTransform(),plate.getLinearVelocity(),plate.getAngularVelocity(),1/plate.getInvMass(),1/plate.getInvInertiaDiagLocal().x()));
        for(const auto* body:{&tree,&other}) {
            if(body->getBaseForce().length2()!=0||body->getBaseTorque().length2()!=0)throw std::invalid_argument("implicit planar adapter cannot drop applied multibody forces");
            for(int l=0;l<body->getNumLinks();++l)if(body->getLinkForce(l).length2()!=0||body->getLinkTorque(l).length2()!=0)
                throw std::invalid_argument("implicit planar adapter cannot drop applied link forces");
        }
        if(tree.getLinearDamping()!=0||tree.getAngularDamping()!=0||other.getLinearDamping()!=0||other.getAngularDamping()!=0||
            plate.getLinearDamping()!=0||plate.getAngularDamping()!=0||plate.getFriction()!=0||ground.getFriction()!=0)
            throw std::invalid_argument("implicit planar adapter currently requires zero friction/damping");
        if(plate.getTotalForce().length2()!=0||plate.getTotalTorque().length2()!=0)
            throw std::invalid_argument("implicit planar adapter cannot drop applied rigid-body forces");
    }
protected:
    // One trial/accept boundary shared by explicit experimental integrators.
    // The default historical candidate retains its exact equations and order.
    virtual void advanceTrial(implicit_planar::World& trial, double dt) {
        trial.step(dt);
    }

    virtual void acceptTrial() noexcept {}

public:
    double maxReadbackError=0;
    ImplicitBulletWorld(btDispatcher* dispatcher,btBroadphaseInterface* broadphase,btMultiBodyConstraintSolver* solver,
        btCollisionConfiguration* config,btMultiBody& tree,btMultiBody& other,btRigidBody& plate,btRigidBody& ground,bool loaded)
        :btMultiBodyDynamicsWorld(dispatcher,broadphase,solver,config),tree(tree),other(other),plate(plate),ground(ground) {
        candidate.support=loaded;candidate.gravity=loaded ? -9.81 : 0;
#ifdef IMPLICIT_ACTIVE_CONTACT
        candidate.activeContactDerivative = true;
#endif
#ifdef IMPLICIT_MOMENTUM
        candidate.momentum=true;
#endif
#ifdef IMPLICIT_DISSIPATIVE
        candidate.radialDissipation=true;
#endif
#ifdef IMPLICIT_END_DAMPING
        candidate.endpointDamping=true;
#endif
        candidate.captures.clear();
    }
    const implicit_planar::World& diagnostics() const {return candidate;}
    // Gravity and inertia are assembled once by the common nonlinear solve.
    // Do not also accumulate stock gravity/damping before that solve.
    void applyGravity() override {}
    void predictUnconstraintMotion(btScalar) override {}
    void addCapture(FiniteCapture& capture) {
        auto owner=[&](btMultiBody* body,int link,btRigidBody* rigid) {
            if(rigid==&plate)return 4;
            if(body==&tree&&link>=-1&&link<2)return link+1;
            if(body==&other&&link==-1)return 3;
            throw std::invalid_argument("implicit planar capture references unsupported owner");
        };
        const auto a=capture.pivotA(),b=capture.getPivotInB();
        if(!capture.compliant||capture.stiffness!=candidate.stiffness||capture.damping!=candidate.damping||a.x()!=0||b.x()!=0)
            throw std::invalid_argument("implicit planar capture configuration differs from supported finite law");
        capture.finalizeMultiDof();
        candidate.captures.push_back({owner(capture.getMultiBodyA(),capture.getLinkA(),nullptr),owner(capture.getMultiBodyB(),capture.getLinkB(),capture.rigidB()),
            {double(a.y()),double(a.z())},{double(b.y()),double(b.z())}});
        installedCaptures.push_back(&capture);addMultiBodyConstraint(&capture);
    }
    void solveConstraints(btContactSolverInfo& info) override {
        if(pending || info.m_numIterations!=20)throw std::logic_error("implicit planar step sequencing/iteration contract");
        if(getNumConstraints()!=0||getNumMultiBodyConstraints()!=int(installedCaptures.size()))throw std::invalid_argument("implicit planar cannot drop unregistered world constraints");
        if(getNumMultibodies()!=2||getNumCollisionObjects()!=(candidate.support ? 6 : 5))throw std::invalid_argument("implicit planar cannot drop additional world participants");
        read();
        if(getGravity().distance(btVector3(0,candidate.gravity,0))>1e-12)throw std::invalid_argument("implicit planar adapter gravity changed outside candidate configuration");
        const auto* box=dynamic_cast<const btBoxShape*>(plate.getCollisionShape());
        const auto* floor=dynamic_cast<const btBoxShape*>(ground.getCollisionShape());
        if(!box||!floor||std::abs(angle(ground.getWorldTransform()))>1e-12)throw std::invalid_argument("implicit planar support requires actual aligned box shapes");
        const auto extents=box->getHalfExtentsWithMargin();
        if(std::abs(double(extents.y()-extents.z()))>1e-12)throw std::invalid_argument("implicit planar support requires equal YZ extents");
        candidate.halfExtent=extents.y();candidate.floor=ground.getWorldTransform().getOrigin().y()+floor->getHalfExtentsWithMargin().y();
        if(ground.getInvMass()!=0||ground.getLinearVelocity().length2()!=0||ground.getAngularVelocity().length2()!=0)
            throw std::invalid_argument("implicit planar support requires static floor");
        for(size_t i=0;i<installedCaptures.size();++i){const auto* c=installedCaptures[i];const auto& compiled=candidate.captures[i];
            const auto a=c->pivotA(),b=c->getPivotInB();
            if(!c->compliant||c->stiffness!=candidate.stiffness||c->damping!=candidate.damping||a.x()!=0||b.x()!=0||
                a.y()!=compiled.pa[0]||a.z()!=compiled.pa[1]||b.y()!=compiled.pb[0]||b.z()!=compiled.pb[1])
                throw std::invalid_argument("implicit planar capture changed after registration");}
        // Keep the converged state private until geometry and force bounds also
        // accept it. A rejected step leaves the last accepted candidate intact.
        auto trial=candidate;advanceTrial(trial,info.m_timeStep);
        if(trial.support){const auto bounds=floor->getHalfExtentsWithMargin();const auto groundCenter=ground.getWorldTransform().getOrigin();
            if(bounds.x()<extents.x())throw std::invalid_argument("implicit planar candidate leaves actual floor footprint");
            for(int i=0;i<4;++i){const auto p=implicit_planar::point(trial.bodies[4],trial.corner(i));
                if(std::abs(p.z-groundCenter.z())>bounds.z())throw std::invalid_argument("implicit planar candidate leaves actual floor footprint");}}
        std::vector<std::array<double,2>> trialReactions;
        for(size_t i=0;i<trial.captures.size();++i){const std::array<double,2> impulse={-trial.captureImpulses[i][0],-trial.captureImpulses[i][1]};
            for(double value:impulse)if(std::abs(value)>installedCaptures[i]->getMaxAppliedImpulse())throw std::runtime_error("implicit planar finite capture exceeds authored impulse bound");
            trialReactions.push_back(impulse);
        }
        candidate=std::move(trial);reactions=std::move(trialReactions);
        acceptTrial();
        pending=true;
    }
    void integrateTransforms(btScalar) override {
        if(!pending)throw std::logic_error("implicit planar missing converged step");
        const auto& bodies=candidate.bodies;
        baseState(tree,bodies[0]);baseState(other,bodies[3]);
        // Invert the full planar joint coordinate map at the integrated state.
        // q1 was solved together with momentum; no endpoint correction follows.
        for(int l=0;l<2;++l) {
            const auto& link=tree.getLink(l);const auto& b=bodies[l+1];
            const auto relative=quatRotate(tree.getWorldToBaseRot(),pose(b).getOrigin()-tree.getBasePos())-link.m_eVector;
            const double sign=link.getAxisTop(0).x();
            const double q[3]={(b.q[2]-bodies[0].q[2])/sign,relative.dot(link.getAxisBottom(1)),relative.dot(link.getAxisBottom(2))};
            tree.setJointPosMultiDof(l,q);
            const auto offset=pose(b).getOrigin()-tree.getBasePos();
            const auto localVelocity=quatRotate(pose(b).getRotation().inverse(),velocity(b)-tree.getBaseVel()-tree.getBaseOmega().cross(offset));
            const double rates[3]={(b.v[2]-bodies[0].v[2])/sign,localVelocity.dot(link.getAxisBottom(1)),localVelocity.dot(link.getAxisBottom(2))};
            tree.setJointVelMultiDof(l,rates);
        }
        plate.setWorldTransform(pose(bodies[4]));plate.setLinearVelocity(velocity(bodies[4]));plate.setAngularVelocity(btVector3(bodies[4].v[2],0,0));
        plate.updateInertiaTensor();
        for(size_t i=0;i<installedCaptures.size();++i){installedCaptures[i]->internalSetAppliedImpulse(0,0);
            for(int d=0;d<2;++d)installedCaptures[i]->internalSetAppliedImpulse(d+1,reactions[i][d]);}
        btAlignedObjectArray<btQuaternion> rotations;btAlignedObjectArray<btVector3> origins;
        for(auto* body:{&tree,&other}){body->forwardKinematics(rotations,origins);body->updateCollisionObjectWorldTransforms(rotations,origins);}
        const auto expected=bodies;read();
        for(size_t b=0;b<expected.size();++b)for(int d=0;d<3;++d){
            const auto dq=candidate.bodies[b].q[d]-expected[b].q[d];
            const double positionError=d==2 ? std::abs(std::remainder(dq,2*SIMD_PI)) : std::abs(dq);
            maxReadbackError=std::max({maxReadbackError,positionError,std::abs(candidate.bodies[b].v[d]-expected[b].v[d])});
        }
        pending=false;
    }
};
