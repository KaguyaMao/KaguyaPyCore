// Installed-body validation for the isolated full-step planar candidate.
#ifdef COMMON_CONTACT
#include "common_contact_bullet_world.h"
using ProbeWorld = CommonContactBulletWorld;
#elif defined(DIRECTOR_COLLOCATION)
#include "director_bullet_world.h"
using ProbeWorld = DirectorBulletWorld;
#else
#include "implicit_bullet_world.h"
using ProbeWorld = ImplicitBulletWorld;
#endif
#include "BulletDynamics/Featherstone/btMultiBodyConstraintSolver.h"
#include <string>
#include <cstdio>
static double kinetic(btMultiBody& tree) {
    std::vector<btVector3> w(tree.getNumLinks()+1),v(w.size());tree.compTreeLinkVelocities(w.data(),v.data());double energy=0;
    for(size_t i=0;i<w.size();++i){const auto mass=i ? tree.getLinkMass(i-1) : tree.getBaseMass();
        const auto inertia=i ? tree.getLinkInertia(i-1) : tree.getBaseInertia();energy+=.5*(mass*v[i].length2()+w[i].dot(inertia*w[i]));}
    return energy;
}
static void check(bool value,const char* message){if(!value)throw std::runtime_error(message);}
static void run(bool loaded,bool baseCapture,bool testRejection=false) {
    btDefaultCollisionConfiguration config;btCollisionDispatcher dispatcher(&config);btDbvtBroadphase broadphase;btMultiBodyConstraintSolver solver;
    btMultiBody tree(2,1000,btVector3(200,300,400),false,false),other(0,200,btVector3(20,30,40),false,false);
    for(int l=0;l<2;++l)tree.setupPlanar(l,100,btVector3(10,12,15),-1,btQuaternion::getIdentity(),btVector3(l ? -1 : 1,0,0),btVector3(0,0,l ? .7 : -.7),true);
    tree.finalizeMultiDof();other.finalizeMultiDof();for(auto* body:{&tree,&other}){body->setLinearDamping(0);body->setAngularDamping(0);body->setCanSleep(false);}
    btBoxShape shape(btVector3(.1,.1,.1)),floorShape(btVector3(3,.1,3));btVector3 inertia;shape.calculateLocalInertia(50,inertia);
    btRigidBody plate(50,nullptr,&shape,inertia),floor(0,nullptr,&floorShape);plate.setDamping(0,0);plate.setActivationState(DISABLE_DEACTIVATION);
    plate.setWorldTransform(btTransform::getIdentity());btTransform floorPose=btTransform::getIdentity();floorPose.setOrigin(btVector3(0,-.2,0));floor.setWorldTransform(floorPose);
    ProbeWorld world(&dispatcher,&broadphase,&solver,&config,tree,other,plate,floor,loaded);
    world.setGravity(btVector3(0,loaded ? -9.81 : 0,0));world.getSolverInfo().m_numIterations=20;
    btMultiBodyLinkCollider base(&tree,-1),left(&tree,0),right(&tree,1),otherBase(&other,-1);
    tree.setBaseCollider(&base);tree.getLink(0).m_collider=&left;tree.getLink(1).m_collider=&right;other.setBaseCollider(&otherBase);
    world.addMultiBody(&tree);world.addMultiBody(&other);
    for(auto* col:{&base,&left,&right,&otherBase}){col->setCollisionShape(&shape);world.addCollisionObject(col,1,0);}
    plate.setFriction(0);floor.setFriction(0);world.addRigidBody(&plate,1,loaded ? 2 : 0);if(loaded)world.addRigidBody(&floor,2,1);
    world.forwardKinematics();if(!loaded)plate.setLinearVelocity(btVector3(0,1.5/50,-.7/50));
    const btVector3 origin(0,0,0);
    FiniteCapture closure(&tree,0,&tree,1,btVector3(0,0,.7),btVector3(0,0,-.7));
    FiniteCapture crossTree(&tree,0,&other,-1,btVector3(0,0,.7),origin);
    FiniteCapture mixed(&tree,1,&plate,btVector3(0,0,-.7),origin),baseJoint(&tree,-1,&plate,origin,origin);
    for(auto* c:{&closure,&crossTree,&mixed}){c->setMaxAppliedImpulse(1e6);world.addCapture(*c);}
    if(baseCapture){baseJoint.setMaxAppliedImpulse(1e6);world.addCapture(baseJoint);}
    if(testRejection) {
        const auto beforeBase=tree.getBaseWorldTransform(),beforePlate=plate.getWorldTransform();
        const double oldRate=tree.getJointVel(0);const auto oldPlateVelocity=plate.getLinearVelocity();
        plate.setFriction(.3);bool rejected=false;
        try{world.stepSimulation(btScalar(1)/60,0,btScalar(1)/60);}catch(const std::invalid_argument&){rejected=true;}
        check(rejected&&tree.getBaseWorldTransform()==beforeBase&&plate.getWorldTransform()==beforePlate&&
            tree.getJointVel(0)==oldRate&&plate.getLinearVelocity()==oldPlateVelocity,"implicit adapter friction rejection changed physical state");
        plate.setFriction(0);
        // Force-bound rejection occurs after nonlinear convergence. It must not
        // install the converged-but-inadmissible candidate or its reaction.
        const double oldBound=mixed.getMaxAppliedImpulse();mixed.setMaxAppliedImpulse(1e-20);bool boundRejected=false;
        try{world.stepSimulation(btScalar(1)/60,0,btScalar(1)/60);}catch(const std::runtime_error&){boundRejected=true;}
        check(boundRejected&&tree.getBaseWorldTransform()==beforeBase&&plate.getWorldTransform()==beforePlate&&
            tree.getJointVel(0)==oldRate&&plate.getLinearVelocity()==oldPlateVelocity,"implicit adapter impulse-bound rejection changed physical state");
        mixed.setMaxAppliedImpulse(oldBound);
    }
    auto gap=[&](){const auto a=tree.localPosToWorld(0,btVector3(0,0,.7)),b=tree.localPosToWorld(1,btVector3(0,0,-.7));
        return std::max({double(a.distance(b)),double(a.distance(other.getBasePos())),double(b.distance(plate.getWorldTransform().getOrigin())),baseCapture ? double(tree.getBasePos().distance(plate.getWorldTransform().getOrigin())) : 0.});};
    auto energy=[&](){double e=kinetic(tree)+kinetic(other)+.5*50*plate.getLinearVelocity().length2()+.5*plate.getAngularVelocity().dot(plate.getInvInertiaTensorWorld().inverse()*plate.getAngularVelocity());
        const auto a=tree.localPosToWorld(0,btVector3(0,0,.7)),b=tree.localPosToWorld(1,btVector3(0,0,-.7));
        e+=.5*1152000000.*((a-b).length2()+(a-other.getBasePos()).length2()+(b-plate.getWorldTransform().getOrigin()).length2()+
            (baseCapture ? (tree.getBasePos()-plate.getWorldTransform().getOrigin()).length2() : 0.));
        if(loaded)e+=9.81*(1000*tree.getBasePos().y()+100*tree.localPosToWorld(0,btVector3(0,0,0)).y()+100*tree.localPosToWorld(1,btVector3(0,0,0)).y()+200*other.getBasePos().y()+50*plate.getWorldTransform().getOrigin().y());return e;};
    auto momentum=[&](){implicit_planar::Vec total{};btVector3 w[3],v[3];tree.compTreeLinkVelocities(w,v);
        auto add=[&](double m,double inertia,const btVector3& p,const btVector3& linear,const btVector3& angular){total[0]+=m*linear.y();total[1]+=m*linear.z();total[2]+=inertia*angular.x()+m*(p.y()*linear.z()-p.z()*linear.y());};
        add(tree.getBaseMass(),tree.getBaseInertia().x(),tree.getBasePos(),tree.getBaseVel(),tree.getBaseOmega());
        for(int l=0;l<2;++l)add(tree.getLinkMass(l),tree.getLinkInertia(l).x(),tree.localPosToWorld(l,origin),tree.localDirToWorld(l,v[l+1]),tree.localDirToWorld(l,w[l+1]));
        add(other.getBaseMass(),other.getBaseInertia().x(),other.getBasePos(),other.getBaseVel(),other.getBaseOmega());
        add(50,1/plate.getInvInertiaDiagLocal().x(),plate.getWorldTransform().getOrigin(),plate.getLinearVelocity(),plate.getAngularVelocity());return total;};
    const auto initialMomentum=momentum();double momentumError=0,angularChange=0,angularDefect=0,endpointAngular=0;
    const double initial=energy();double maxGap=0,maxGain=0,maxStepGain=0,maxResidual=0,support=0,penetration=0,energyError=0,reactionError=0,workError=0;int contacts=0;
    for(int step=0;step<60;++step){const double before=energy();world.stepSimulation(btScalar(1)/60,0,btScalar(1)/60);
        maxGap=std::max(maxGap,gap());const double after=energy();maxGain=std::max(maxGain,after-initial);maxStepGain=std::max(maxStepGain,after-before);
        const auto& d=world.diagnostics();maxResidual=std::max(maxResidual,d.residual);support+=d.normalImpulse;energyError=std::max(energyError,std::abs(after-d.energy()));
        workError=std::max(workError,d.workBalanceError);
        angularDefect+=d.angularBalanceError;endpointAngular+=d.endpointAngularImpulse;
        if(!loaded){const auto now=momentum();momentumError=std::max(momentumError,std::hypot(now[0]-initialMomentum[0],now[1]-initialMomentum[1]));angularChange=std::max(angularChange,std::abs(now[2]-initialMomentum[2]));}
        int index=0;for(auto* c:{&closure,&crossTree,&mixed,&baseJoint}){if(c==&baseJoint&&!baseCapture)break;
            for(int axis=0;axis<2;++axis)reactionError=std::max(reactionError,std::abs(double(c->getAppliedImpulse(axis+1))+d.captureImpulses[index][axis]));++index;}
        world.performDiscreteCollisionDetection();
        for(int m=0;m<dispatcher.getNumManifolds();++m){const auto* manifold=dispatcher.getManifoldByIndexInternal(m);
            for(int p=0;p<manifold->getNumContacts();++p){++contacts;penetration=std::max(penetration,-double(manifold->getContactPoint(p).getDistance()));}}
    }
    std::printf("implicit_bullet hz=60 steps=60 iterations=20 loaded=%d baseCapture=%d gapM=%.12g gainJ=%.12g stepGainJ=%.12g residualMps=%.12g supportNs=%.12g installedPenetrationM=%.12g contacts=%d readbackError=%.12g energyAuditErrorJ=%.12g reactionWriteErrorNs=%.12g workBalanceErrorJ=%.12g rejectionChecked=%d\n",
        int(loaded),int(baseCapture),maxGap,maxGain,maxStepGain,maxResidual,support,penetration,contacts,world.maxReadbackError,energyError,reactionError,workError,int(testRejection));
    std::printf("implicit_bullet_momentum midpointCayley=%d linearErrorNs=%.12g angularChangeKgM2ps=%.12g angularBalanceDefect=%.12g endpointAngularImpulse=%.12g\n",
        int(world.diagnostics().momentum),momentumError,angularChange,angularDefect,endpointAngular);
    for(auto* c:{&closure,&crossTree,&mixed})world.removeMultiBodyConstraint(c);if(baseCapture)world.removeMultiBodyConstraint(&baseJoint);
    if(loaded)world.removeRigidBody(&floor);world.removeRigidBody(&plate);for(auto* col:{&base,&left,&right,&otherBase})world.removeCollisionObject(col);world.removeMultiBody(&other);world.removeMultiBody(&tree);
    check(maxGap<.005&&maxGain<=1&&maxStepGain<=1&&maxResidual<=1e-8,"installed implicit planar original physical gate failed");
    check(world.maxReadbackError<1e-10&&energyError<1e-6,"implicit planar Bullet coordinate writeback/audit mismatch");
    check(reactionError<1e-8&&workError<1e-6,"implicit planar capture reaction/writeback work mismatch");
    check(momentumError<=1e-8&&(!world.diagnostics().momentum||std::abs(angularDefect)<=1e-8),"implicit planar installed momentum balance failed");
    check(!loaded||(support>1000&&penetration<.005&&contacts>0),"implicit planar installed collision support absent");
    check(world.getNumCollisionObjects()==0&&world.getNumMultibodies()==0,"implicit planar installed teardown leak");
}
int main(int argc,char** argv){try{static_assert(sizeof(btScalar)==8,"double required");const std::string mode=argc>1?argv[1]:"loaded";
    check(mode=="world"||mode=="loaded"||mode=="supported"||mode=="rejection","unknown implicit Bullet mode");run(mode!="world",mode=="supported",mode=="rejection");return 0;
    }catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return 1;}}
