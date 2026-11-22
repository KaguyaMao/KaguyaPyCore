// Dynamic contract probes for the pinned planar joint. Test-only, double precision.
#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Featherstone/btMultiBody.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btMultiBodyPoint2Point.h"
#include "coupled_normals.h"
#include "predictive_world.h"
#include "finite_capture.h"
#include "material_surface_map.h"
#include "material_point_constraint.h"
#include "BulletCollision/CollisionShapes/btEmptyShape.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

static void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

struct Scratch {
    btAlignedObjectArray<btQuaternion> rotations;
    btAlignedObjectArray<btVector3> origins, vectors;
    btAlignedObjectArray<btScalar> scalars;
    btAlignedObjectArray<btMatrix3x3> matrices;
    void prepare(btMultiBody& tree) {
        tree.forwardKinematics(rotations, origins);
        tree.computeAccelerationsArticulatedBodyAlgorithmMultiDof(0, scalars, vectors, matrices, false, false, false);
    }
};

static void basis(const btVector3& axis) {
    btMultiBody tree(1, 1000, btVector3(200,300,400), false, false);
    tree.setupPlanar(0, 100, btVector3(10,12,15), -1, btQuaternion::getIdentity(), axis, btVector3(.2,-.4,.3), true);
    tree.finalizeMultiDof();
    const auto& link=tree.getLink(0);
    const auto a=link.getAxisTop(0), b=link.getAxisBottom(1), c=link.getAxisBottom(2);
    const double error=std::max({std::abs(double(a.length2()-1)),std::abs(double(b.length2()-1)),
        std::abs(double(c.length2()-1)),std::abs(double(a.dot(b))),std::abs(double(a.dot(c))),std::abs(double(b.dot(c)))});
    std::printf("planar_basis axis=(%.9g,%.9g,%.9g) error=%.12g finite=%d\n",double(axis.x()),double(axis.y()),double(axis.z()),error,
        int(std::isfinite(double(b.length2())) && std::isfinite(double(c.length2()))));
    check(std::isfinite(double(b.length2())) && std::isfinite(double(c.length2())) && error<1e-12,"planar basis degenerates");
}

static void kinematics(const btVector3& axis) {
    btMultiBody tree(1,1000,btVector3(200,300,400),false,false);
    tree.setupPlanar(0,100,btVector3(10,12,15),-1,btQuaternion(btVector3(.2,.4,-.3).normalized(),.23),axis,btVector3(.2,-.4,.3),true);
    tree.finalizeMultiDof(); tree.setLinearDamping(0); tree.setAngularDamping(0);
    const btTransform pose(btQuaternion(btVector3(.2,.3,.4).normalized(),.37),btVector3(.4,2,-.7));
    const double position[3]={.31,.13,-.09}, velocity[3]={.27,-.23,.31};
    tree.setBaseWorldTransform(pose); tree.setJointPosMultiDof(0,position); tree.setJointVelMultiDof(0,velocity);
    tree.setBaseVel(btVector3(.4,-.3,.2)); tree.setBaseOmega(btVector3(.17,-.11,.21));
    Scratch s; s.prepare(tree);
    const int n=tree.getNumDofs()+6;
    const btVector3 localPoint(.12,-.07,.04), force(2,-3,5), torque(-.7,.4,1.3), localDirection(.3,.6,-.2);
    const btVector3 point=tree.localPosToWorld(0,localPoint);
    const btVector3 direction=tree.localDirToWorld(0,localDirection);
    std::vector<btScalar> linear(n), angular(n), wrench(n);
    tree.fillConstraintJacobianMultiDof(0,point,btVector3(0,0,0),force,linear.data(),s.scalars,s.vectors,s.matrices);
    tree.fillConstraintJacobianMultiDof(0,point,torque,btVector3(0,0,0),angular.data(),s.scalars,s.vectors,s.matrices);
    tree.fillConstraintJacobianMultiDof(0,point,torque,force,wrench.data(),s.scalars,s.vectors,s.matrices);
    const std::vector<btScalar> v(tree.getVelocityVector(),tree.getVelocityVector()+n);
    const btScalar epsilon=1e-6;
    tree.stepPositionsMultiDof(epsilon); tree.forwardKinematics(s.rotations,s.origins);
    const auto plus=tree.localPosToWorld(0,localPoint), dplus=tree.localDirToWorld(0,localDirection);
    tree.setBaseWorldTransform(pose); tree.setJointPosMultiDof(0,position);
    tree.stepPositionsMultiDof(-epsilon); tree.forwardKinematics(s.rotations,s.origins);
    const auto minus=tree.localPosToWorld(0,localPoint), dminus=tree.localDirToWorld(0,localDirection);
    tree.setBaseWorldTransform(pose); tree.setJointPosMultiDof(0,position); s.prepare(tree);
    btVector3 omega[2], comVelocity[2]; tree.compTreeLinkVelocities(omega,comVelocity);
    const auto worldOmega=tree.localDirToWorld(0,omega[1]);
    double linearRate=0,angularRate=0,power=0;
    for(int i=0;i<n;++i) { linearRate+=linear[i]*v[i];angularRate+=angular[i]*v[i];power+=wrench[i]*v[i]; }
    const double linearError=linearRate-force.dot((plus-minus)/(2*epsilon));
    const double angularError=angularRate-torque.dot(worldOmega);
    const double directionError=((dplus-dminus)/(2*epsilon)-worldOmega.cross(direction)).length();
    const double powerError=power-force.dot((plus-minus)/(2*epsilon))-torque.dot(worldOmega);
    std::printf("planar_kinematics axis=(%.6g,%.6g,%.6g) linearError=%.12g angularError=%.12g directionError=%.12g virtualWorkErrorW=%.12g\n",
        double(axis.x()),double(axis.y()),double(axis.z()),linearError,angularError,directionError,powerError);
    check(std::abs(linearError)<1e-8 && directionError<1e-9,"planar velocity differs from actual position/orientation derivative");
    check(std::abs(angularError)<1e-10 && std::abs(powerError)<1e-8,"planar angular Jacobian loses torque virtual work");
}

static std::vector<double> solve(std::vector<double> matrix,std::vector<double> rhs,int n) {
    for(int k=0;k<n;++k) {
        int pivot=k;for(int i=k+1;i<n;++i) if(std::abs(matrix[i*n+k])>std::abs(matrix[pivot*n+k])) pivot=i;
        check(std::abs(matrix[pivot*n+k])>1e-10,"independent mass matrix is singular");
        for(int j=k;j<n;++j) std::swap(matrix[k*n+j],matrix[pivot*n+j]);std::swap(rhs[k],rhs[pivot]);
        const auto d=matrix[k*n+k];for(int j=k;j<n;++j) matrix[k*n+j]/=d;rhs[k]/=d;
        for(int i=0;i<n;++i) if(i!=k) {const auto factor=matrix[i*n+k];
            for(int j=k;j<n;++j) matrix[i*n+j]-=factor*matrix[k*n+j];rhs[i]-=factor*rhs[k];}
    }
    return rhs;
}

// Independent finite-difference body motions form M, without calling Bullet's
// constraint Jacobian or ABA. Compare M^-1 J^T with ABA and installed impulses.
static void aggregateResponse() {
    btMultiBody tree(2,1000,btVector3(200,300,400),false,false);
    for(int link=0;link<2;++link) tree.setupPlanar(link,100,btVector3(10,12,15),-1,btQuaternion::getIdentity(),
        btVector3(1,0,0),btVector3(0,-.5,link ? .7 : -.7),true);
    tree.finalizeMultiDof();tree.setLinearDamping(0);tree.setAngularDamping(0);
    const btTransform pose(btQuaternion(btVector3(.2,.3,.4).normalized(),.37),btVector3(.4,2,-.7));
    const double positions[2][3]={{.17,.13,-.09},{-.23,-.04,.12}};
    Scratch s;
    const auto reset=[&]() {tree.setBaseWorldTransform(pose);for(int l=0;l<2;++l) tree.setJointPosMultiDof(l,positions[l]);
        tree.clearVelocities();tree.forwardKinematics(s.rotations,s.origins);};
    reset();
    const int n=tree.getNumDofs()+6;const btScalar epsilon=1e-5;
    std::vector<btVector3> linear(3*n),angular(3*n);
    for(int i=0;i<n;++i) {
        std::vector<btScalar> unit(n,0);unit[i]=1;tree.applyDeltaVeeMultiDof(unit.data(),1);
        btVector3 plus[3],minus[3],dplus[3][3],dminus[3][3];
        tree.stepPositionsMultiDof(epsilon);tree.forwardKinematics(s.rotations,s.origins);
        for(int b=0;b<3;++b) {plus[b]=tree.localPosToWorld(b-1,btVector3(0,0,0));
            for(int a=0;a<3;++a) {btVector3 axis(0,0,0);axis[a]=1;dplus[b][a]=tree.localDirToWorld(b-1,axis);}}
        reset();tree.applyDeltaVeeMultiDof(unit.data(),1);tree.stepPositionsMultiDof(-epsilon);tree.forwardKinematics(s.rotations,s.origins);
        for(int b=0;b<3;++b) {minus[b]=tree.localPosToWorld(b-1,btVector3(0,0,0));
            for(int a=0;a<3;++a) {btVector3 axis(0,0,0);axis[a]=1;dminus[b][a]=tree.localDirToWorld(b-1,axis);}}
        reset();
        for(int b=0;b<3;++b) {linear[b*n+i]=(plus[b]-minus[b])/(2*epsilon);btVector3 w(0,0,0);
            for(int a=0;a<3;++a) {btVector3 axis(0,0,0);axis[a]=1;
                w+=tree.localDirToWorld(b-1,axis).cross((dplus[b][a]-dminus[b][a])/(2*epsilon))*.5;}
            angular[b*n+i]=tree.worldDirToLocal(b-1,w);}
    }
    std::vector<double> mass(n*n,0);
    for(int b=0;b<3;++b) {const auto inertia=b ? tree.getLinkInertia(b-1) : tree.getBaseInertia();const double m=b ? 100 : 1000;
        for(int i=0;i<n;++i) for(int j=0;j<n;++j)
            mass[i*n+j]+=m*linear[b*n+i].dot(linear[b*n+j])+angular[b*n+i].dot(inertia*angular[b*n+j]);}
    s.prepare(tree);
    const btVector3 localA(.04,-.08,.2),localB(-.03,.07,-.1),normal(.2,.7,-.4),torque(.3,-.2,.5);
    const auto a=tree.localPosToWorld(0,localA),b=tree.localPosToWorld(1,localB);
    std::vector<btScalar> ja(n),jb(n),row(n),response(n),ra(n),rb(n);
    tree.fillConstraintJacobianMultiDof(0,a,torque,normal,ja.data(),s.scalars,s.vectors,s.matrices);
    tree.fillConstraintJacobianMultiDof(1,b,-torque,-normal,jb.data(),s.scalars,s.vectors,s.matrices);
    std::vector<double> rhs(n);for(int i=0;i<n;++i) rhs[i]=row[i]=ja[i]+jb[i];
    const auto independent=solve(mass,rhs,n);
    tree.calcAccelerationDeltasMultiDof(row.data(),response.data(),s.scalars,s.vectors);
    tree.calcAccelerationDeltasMultiDof(ja.data(),ra.data(),s.scalars,s.vectors);
    tree.calcAccelerationDeltasMultiDof(jb.data(),rb.data(),s.scalars,s.vectors);
    double responseError=0,effective=0,separate=0,cross=0;
    for(int i=0;i<n;++i) {responseError=std::max(responseError,std::abs(double(response[i])-independent[i]));
        effective+=row[i]*response[i];separate+=ja[i]*ra[i]+jb[i]*rb[i];cross+=ja[i]*rb[i]+jb[i]*ra[i];}
    check(responseError<1e-10,"aggregate ABA response differs from independently reconstructed mass");
    check(std::abs(effective-separate-cross)<1e-12 && std::abs(cross)>1e-5,"same-tree response did not exercise cross terms");
    const double impulse=2.7;
    tree.applyDeltaVeeMultiDof(response.data(),impulse);
    std::vector<btScalar> installed(tree.getVelocityVector(),tree.getVelocityVector()+n);
    double installedError=0,energy=0;
    for(int i=0;i<n;++i) {installedError=std::max(installedError,std::abs(double(installed[i])-impulse*independent[i]));
        for(int j=0;j<n;++j) energy+=.5*installed[i]*mass[i*n+j]*installed[j];}
    const double energyError=energy-.5*impulse*impulse*effective;
    std::printf("planar_aggregate dofs=%d inverseMass=%.12g separate=%.12g cross=%.12g responseError=%.12g installedError=%.12g energyErrorJ=%.12g\n",
        n,effective,separate,cross,responseError,installedError,energyError);
    check(installedError<1e-8 && std::abs(energyError)<1e-8,"aggregate installed impulse loses independent energy/response");
    // Opposite loads at the identical material point are a zero-rank row, not
    // two independent self-responses. They must neither move nor energize the tree.
    std::vector<btScalar> zero(n),zeroResponse(n);
    tree.fillConstraintJacobianMultiDof(0,a,-torque,-normal,jb.data(),s.scalars,s.vectors,s.matrices);
    for(int i=0;i<n;++i) zero[i]=ja[i]+jb[i];
    tree.calcAccelerationDeltasMultiDof(zero.data(),zeroResponse.data(),s.scalars,s.vectors);
    for(int i=0;i<n;++i) check(std::abs(double(zeroResponse[i]))<1e-14,"zero-rank aggregate reaction moves tree");
}

static double kinetic(btMultiBody& tree) {
    const int count=tree.getNumLinks()+1;
    std::vector<btVector3> omega(count),linear(count);
    tree.compTreeLinkVelocities(omega.data(),linear.data());
    double value=0;
    for(int b=0;b<count;++b) {
        const auto inertia=b ? tree.getLinkInertia(b-1) : tree.getBaseInertia();
        const auto mass=b ? tree.getLinkMass(b-1) : tree.getBaseMass();
        value+=.5*(mass*linear[b].length2()+omega[b].dot(inertia*omega[b]));
    }
    return value;
}

static void sharedWorld(bool loaded=false,bool baseCapture=false,bool serialPlanar=false,bool compliant=false) {
    btDefaultCollisionConfiguration config;btCollisionDispatcher dispatcher(&config);btDbvtBroadphase broadphase;
    CoupledNormals solver;solver.enabled=true;
    PredictiveWorld world(&dispatcher,&broadphase,&solver,&config);
    world.setMultiBodyConstraintSolver(&solver);world.setGravity(btVector3(0,loaded ? -9.81 : 0,0));
    world.getSolverInfo().m_numIterations=20;world.getSolverInfo().m_solverMode &= ~SOLVER_RANDMIZE_ORDER;
    world.getSolverInfo().m_splitImpulse=false;
    btMultiBody tree(serialPlanar ? 6 : 2,1000,btVector3(200,300,400),false,false);
    const int physical[2]={serialPlanar ? 2 : 0,serialPlanar ? 5 : 1};
    for(int l=0;l<2;++l) {
        const auto offset=btVector3(0,0,l ? .7 : -.7),axis=btVector3(l ? -1 : 1,0,0);
        if(!serialPlanar) tree.setupPlanar(l,100,btVector3(10,12,15),-1,btQuaternion::getIdentity(),axis,offset,true);
        else {
            // Virtual massless coordinate carriers: no collision shapes and no
            // extra physical segments. The massive descendant supplies inertia.
            const int first=3*l;const btVector3 zero(0,0,0);const auto identity=btQuaternion::getIdentity();
            tree.setupPrismatic(first,0,zero,-1,identity,btVector3(0,1,0),offset,zero,true);
            tree.setupPrismatic(first+1,0,zero,first,identity,btVector3(0,0,1),zero,zero,true);
            tree.setupRevolute(first+2,100,btVector3(10,12,15),first+1,identity,axis,zero,zero,true);
        }
    }
    tree.finalizeMultiDof();tree.setLinearDamping(0);tree.setAngularDamping(0);
    btMultiBody other(0,200,btVector3(20,30,40),false,false);
    other.finalizeMultiDof();other.setLinearDamping(0);other.setAngularDamping(0);
    btBoxShape shape(btVector3(.1,.1,.1));
    btMultiBodyLinkCollider base(&tree,-1),left(&tree,physical[0]),right(&tree,physical[1]),otherBase(&other,-1);
    base.setCollisionShape(&shape);left.setCollisionShape(&shape);right.setCollisionShape(&shape);otherBase.setCollisionShape(&shape);
    tree.setBaseCollider(&base);tree.getLink(physical[0]).m_collider=&left;tree.getLink(physical[1]).m_collider=&right;other.setBaseCollider(&otherBase);
    world.addMultiBody(&tree);world.addMultiBody(&other);
    for(auto* collider:{&base,&left,&right,&otherBase}) world.addCollisionObject(collider,1,0);
    world.forwardKinematics();
    btVector3 inertia;shape.calculateLocalInertia(50,inertia);btRigidBody plate(50,nullptr,&shape,inertia);
    plate.setWorldTransform(btTransform::getIdentity());plate.setDamping(0,0);plate.setActivationState(DISABLE_DEACTIVATION);
    world.addRigidBody(&plate,1,loaded ? 2 : 0);
    btBoxShape floorShape(btVector3(3,.1,3));btRigidBody floor(0,nullptr,&floorShape);
    btTransform floorPose=btTransform::getIdentity();floorPose.setOrigin(btVector3(0,-.2,0));floor.setWorldTransform(floorPose);
    plate.setFriction(0);floor.setFriction(0);
    if(loaded) world.addRigidBody(&floor,2,1);
    const btVector3 origin(0,0,0);
    FiniteCapture closure(&tree,physical[0],&tree,physical[1],tree.worldPosToLocal(physical[0],origin),tree.worldPosToLocal(physical[1],origin));
    FiniteCapture crossTree(&tree,physical[0],&other,-1,tree.worldPosToLocal(physical[0],origin),origin);
    FiniteCapture mixed(&tree,physical[1],&plate,tree.worldPosToLocal(physical[1],origin),origin);
    FiniteCapture baseJoint(&tree,-1,&plate,origin,origin);
    for(auto* constraint:{&closure,&crossTree,&mixed,&baseJoint}) constraint->compliant=compliant;
    for(auto* constraint:{&closure,&crossTree,&mixed}) {constraint->setMaxAppliedImpulse(1e6);world.addMultiBodyConstraint(constraint);}
    if(baseCapture) {baseJoint.setMaxAppliedImpulse(1e6);world.addMultiBodyConstraint(&baseJoint);}
    plate.applyCentralImpulse(loaded ? btVector3(0,0,0) : btVector3(.3,1.5,-.7));
    const auto potential=[&]() {
        const double captureEnergy=closure.potential()+crossTree.potential()+mixed.potential()+(baseCapture ? baseJoint.potential() : 0.);
        if(!loaded) return captureEnergy;
        double height=1000*tree.getBasePos().y()+200*other.getBasePos().y()+50*plate.getWorldTransform().getOrigin().y();
        for(int l:physical) height+=100*tree.localPosToWorld(l,btVector3(0,0,0)).y();
        return 9.81*height+captureEnergy;
    };
    world.energyProbe=[&]() {
        const auto k=kinetic(tree)+kinetic(other)+.5*50*plate.getLinearVelocity().length2()+
            .5*plate.getAngularVelocity().dot(plate.getInvInertiaTensorWorld().inverse()*plate.getAngularVelocity());
        return std::array<double,3>{k,potential(),0};
    };
    const double initial=.5*50*plate.getLinearVelocity().length2()+potential();double maxGain=0,maxGap=0,normalImpulse=0,maxPenetration=0;
    double maxStepGain=0;
    double maxSolveKineticGain=0,maxIntegrationGain=0;
    const btScalar dt=btScalar(1)/btScalar(60);
    for(int step=0;step<60;++step) {
        const double before=kinetic(tree)+kinetic(other)+.5*50*plate.getLinearVelocity().length2()+
            .5*plate.getAngularVelocity().dot(plate.getInvInertiaTensorWorld().inverse()*plate.getAngularVelocity())+potential();
        world.stepSimulation(dt,0,dt);
        // Immutable authored pivots, not a world point re-localized after solving.
        const auto p=tree.localPosToWorld(physical[0],btVector3(0,0,.7));
        const auto q=tree.localPosToWorld(physical[1],btVector3(0,0,-.7));
        maxGap=std::max({maxGap,double(p.distance(q)),double(p.distance(other.getBasePos())),double(q.distance(plate.getWorldTransform().getOrigin()))});
        if(loaded && !serialPlanar && (step<3 || step==59)) std::printf("planar_loaded_step step=%d gap=%.12g baseY=%.12g q0=(%.9g,%.9g,%.9g) q1=(%.9g,%.9g,%.9g)\n",step,double(p.distance(q)),double(tree.getBasePos().y()),
            double(tree.getJointPosMultiDof(0)[0]),double(tree.getJointPosMultiDof(0)[1]),double(tree.getJointPosMultiDof(0)[2]),
            double(tree.getJointPosMultiDof(1)[0]),double(tree.getJointPosMultiDof(1)[1]),double(tree.getJointPosMultiDof(1)[2]));
        const double after=kinetic(tree)+kinetic(other)+.5*50*plate.getLinearVelocity().length2()+
            .5*plate.getAngularVelocity().dot(plate.getInvInertiaTensorWorld().inverse()*plate.getAngularVelocity())+potential();
        maxGain=std::max(maxGain,after-initial);maxStepGain=std::max(maxStepGain,after-before);
        const double solveGain=world.afterSolve[0]-world.afterExternal[0];
        const double integrationGain=world.afterIntegration[0]+world.afterIntegration[1]-world.beforeIntegration[0]-world.beforeIntegration[1];
        maxSolveKineticGain=std::max(maxSolveKineticGain,solveGain);
        maxIntegrationGain=std::max(maxIntegrationGain,integrationGain);
        if(loaded && after-before>1) std::printf("planar_energy_step step=%d stepGainJ=%.12g solveKineticJ=%.12g integrationJ=%.12g\n",step,after-before,solveGain,integrationGain);
        for(int m=0;m<dispatcher.getNumManifolds();++m) {
            const auto* manifold=dispatcher.getManifoldByIndexInternal(m);
            for(int p=0;p<manifold->getNumContacts();++p) {const auto& point=manifold->getContactPoint(p);
                normalImpulse+=point.getAppliedImpulse();maxPenetration=std::max(maxPenetration,-double(point.getDistance()));}
        }
    }
    std::printf("planar_shared_world hz=60 iterations=20 loaded=%d baseCapture=%d serialPlanar=%d compliant=%d accepted=%d attempts=%d maxGapM=%.12g maxGainJ=%.12g maxStepGainJ=%.12g installedResidual=%.12g normalImpulseNs=%.12g penetrationM=%.12g\n",
        int(loaded),int(baseCapture),int(serialPlanar),int(compliant),int(solver.successes),int(solver.attempts),maxGap,maxGain,maxStepGain,solver.maxInstalledResidual,normalImpulse,maxPenetration);
    std::printf("planar_phase_energy maxSolveKineticGainJ=%.12g maxIntegrationGainJ=%.12g\n",maxSolveKineticGain,maxIntegrationGain);
    world.energyProbe={};
    // Cleanup even on a rejected physical candidate, then report the failure.
    for(auto* constraint:{&closure,&crossTree,&mixed}) world.removeMultiBodyConstraint(constraint);
    if(baseCapture) world.removeMultiBodyConstraint(&baseJoint);
    world.removeRigidBody(&plate);
    if(loaded) world.removeRigidBody(&floor);
    for(auto* collider:{&base,&left,&right,&otherBase}) world.removeCollisionObject(collider);
    world.removeMultiBody(&tree);world.removeMultiBody(&other);
    check(world.getNumCollisionObjects()==0 && world.getNumMultiBodyConstraints()==0 && world.getNumMultibodies()==0,"shared planar teardown leaks participants");
    check(solver.attempts>0 && solver.attempts==solver.successes,"shared planar rows were not solved by common world solver");
    check(maxGap<.005 && maxGain<=1 && maxStepGain<=1 && solver.maxInstalledResidual<=1e-8,"shared planar world violates original gap/energy/residual gates");
    if(loaded) check(normalImpulse>1000 && maxPenetration<.005,"shared planar world has no real support or exceeds original 5mm penetration gate");
}

static void mixedExternalForce() {
    btDefaultCollisionConfiguration config;btCollisionDispatcher dispatcher(&config);btDbvtBroadphase broadphase;
    CoupledNormals solver;solver.enabled=true;
    btMultiBodyDynamicsWorld world(&dispatcher,&broadphase,&solver,&config);
    world.setMultiBodyConstraintSolver(&solver);world.setGravity(btVector3(0,-9.81,0));
    world.getSolverInfo().m_numIterations=20;world.getSolverInfo().m_splitImpulse=false;
    btMultiBody tree(0,1000,btVector3(200,300,400),false,false);tree.finalizeMultiDof();
    tree.setLinearDamping(0);tree.setAngularDamping(0);
    btBoxShape shape(btVector3(.1,.1,.1)),floorShape(btVector3(3,.1,3));
    btMultiBodyLinkCollider base(&tree,-1);base.setCollisionShape(&shape);tree.setBaseCollider(&base);
    world.addMultiBody(&tree);world.addCollisionObject(&base,1,0);world.forwardKinematics();
    btVector3 inertia;shape.calculateLocalInertia(50,inertia);btRigidBody plate(50,nullptr,&shape,inertia),floor(0,nullptr,&floorShape);
    plate.setWorldTransform(btTransform::getIdentity());plate.setDamping(0,0);plate.setActivationState(DISABLE_DEACTIVATION);
    btTransform floorPose=btTransform::getIdentity();floorPose.setOrigin(btVector3(0,-.2,0));floor.setWorldTransform(floorPose);
    plate.setFriction(0);floor.setFriction(0);world.addRigidBody(&plate,1,2);world.addRigidBody(&floor,2,1);
    const btVector3 zero(0,0,0);btMultiBodyPoint2Point capture(&tree,-1,&plate,zero,zero);capture.setMaxAppliedImpulse(1e6);
    world.addMultiBodyConstraint(&capture);
    const btScalar dt=btScalar(1)/btScalar(60);double maxGap=0,maxSpeed=0,maxGain=0,normalImpulse=0;
    for(int i=0;i<60;++i) {
        world.stepSimulation(dt,0,dt);
        maxGap=std::max(maxGap,double(tree.getBasePos().distance(plate.getWorldTransform().getOrigin())));
        maxSpeed=std::max({maxSpeed,double(tree.getBaseVel().length()),double(plate.getLinearVelocity().length())});
        maxGain=std::max(maxGain,kinetic(tree)+.5*50*plate.getLinearVelocity().length2()+
            9.81*(1000*tree.getBasePos().y()+50*plate.getWorldTransform().getOrigin().y()));
        for(int m=0;m<dispatcher.getNumManifolds();++m) {const auto* manifold=dispatcher.getManifoldByIndexInternal(m);
            for(int p=0;p<manifold->getNumContacts();++p) normalImpulse+=manifold->getContactPoint(p).getAppliedImpulse();}
    }
    std::printf("mixed_external_force hz=60 iterations=20 gapM=%.12g speedMps=%.12g gainJ=%.12g supportNs=%.12g expectedNs=%.12g\n",
        maxGap,maxSpeed,maxGain,normalImpulse,1050*9.81);
    world.removeMultiBodyConstraint(&capture);world.removeRigidBody(&floor);world.removeRigidBody(&plate);
    world.removeCollisionObject(&base);world.removeMultiBody(&tree);
    check(maxGap<1e-8 && maxSpeed<1e-8 && maxGain<=1 && std::abs(normalImpulse-1050*9.81)<1e-6,
        "mixed tree/rigid external force mismatch moves a statically supported capture");
}

static void mixedExternalWrench() {
    btDefaultCollisionConfiguration config;btCollisionDispatcher dispatcher(&config);btDbvtBroadphase broadphase;
    CoupledNormals solver;solver.enabled=true;btMultiBodyDynamicsWorld world(&dispatcher,&broadphase,&solver,&config);
    world.setMultiBodyConstraintSolver(&solver);world.setGravity(btVector3(0,0,0));
    world.getSolverInfo().m_numIterations=20;world.getSolverInfo().m_splitImpulse=false;
    btMultiBody tree(0,1000,btVector3(200,300,400),false,false);tree.finalizeMultiDof();
    tree.setLinearDamping(0);tree.setAngularDamping(0);
    btBoxShape shape(btVector3(.1,.2,.3));btMultiBodyLinkCollider base(&tree,-1);base.setCollisionShape(&shape);tree.setBaseCollider(&base);
    world.addMultiBody(&tree);world.addCollisionObject(&base,1,0);world.forwardKinematics();
    const btVector3 rigidInertia(7,9,11);btRigidBody plate(50,nullptr,&shape,rigidInertia);
    plate.setWorldTransform(btTransform::getIdentity());plate.setDamping(0,0);plate.setActivationState(DISABLE_DEACTIVATION);world.addRigidBody(&plate,1,0);
    const btVector3 pivot(.1,.2,-.3);btMultiBodyPoint2Point capture(&tree,-1,&plate,pivot,pivot);capture.setMaxAppliedImpulse(1e6);world.addMultiBodyConstraint(&capture);
    const btScalar dt=btScalar(1)/btScalar(60);
    const btVector3 fa(2,-3,5),fb(9,13,-7),ta(1,2,3),tb(4,-2,1);
    const auto inverseA=btVector3(1./200,1./300,1./400),inverseB=btVector3(1./7,1./9,1./11);
    const auto va=fa*(dt/1000),vb=fb*(dt/50),wa=ta*inverseA*dt,wb=tb*inverseB*dt;
    const auto incoming=va+wa.cross(pivot)-vb-wb.cross(pivot);
    std::vector<double> matrix(9),rhs(3);
    for(int axis=0;axis<3;++axis) {
        btVector3 impulse(0,0,0);impulse[axis]=1;
        const auto speed=impulse*(1./1000+1./50)+(inverseA*pivot.cross(impulse)).cross(pivot)+(inverseB*pivot.cross(impulse)).cross(pivot);
        for(int row=0;row<3;++row) matrix[row*3+axis]=speed[row];
        rhs[axis]=-incoming[axis];
    }
    const auto solution=solve(matrix,rhs,3);const btVector3 impulse(solution[0],solution[1],solution[2]);
    const auto expectedA=va+impulse/1000,expectedB=vb-impulse/50;
    const auto expectedWA=wa+inverseA*pivot.cross(impulse),expectedWB=wb-inverseB*pivot.cross(impulse);
    tree.addBaseForce(fa);tree.addBaseTorque(ta);plate.applyCentralForce(fb);plate.applyTorque(tb);
    world.stepSimulation(dt,0,dt);
    const double error=std::max({double(tree.getBaseVel().distance(expectedA)),double(plate.getLinearVelocity().distance(expectedB)),
        double(tree.getBaseOmega().distance(expectedWA)),double(plate.getAngularVelocity().distance(expectedWB))});
    std::printf("mixed_external_wrench hz=60 iterations=20 actualVelocityError=%.12g installedResidual=%.12g\n",error,solver.maxInstalledResidual);
    world.removeMultiBodyConstraint(&capture);world.removeRigidBody(&plate);world.removeCollisionObject(&base);world.removeMultiBody(&tree);
    check(error<1e-10 && solver.maxInstalledResidual<=1e-8,"mixed external force/torque differs from independent rigid-body reaction");
}

// Constant body-frame twist has a closed-form SE(2) trajectory. This checks
// finite-step integration independently from the constraint solver and ABA.
static void finiteStepKinematics() {
    double worst=0;
    for(const auto axis:{btVector3(1,0,0),btVector3(-1,0,0),btVector3(.2,-.3,.7).normalized()}) {
        for(const double angularRate:{0.,1e-7,4.,-9.}) {
            btMultiBody tree(1,1000,btVector3(200,300,400),true,false);
            tree.setupPlanar(0,100,btVector3(10,12,15),-1,btQuaternion(btVector3(.2,.4,-.3).normalized(),.23),axis,
                btVector3(.2,-.4,.3),true);
            tree.finalizeMultiDof();
            const btTransform pose(btQuaternion(btVector3(.2,.3,.4).normalized(),.37),btVector3(.4,2,-.7));
            const double q[3]={.31,.13,-.09},v[3]={angularRate,-.23,.31};
            tree.setBaseWorldTransform(pose);tree.setJointPosMultiDof(0,q);tree.setJointVelMultiDof(0,v);
            Scratch s;s.prepare(tree);
            const btScalar dt=btScalar(1)/btScalar(60);
            const auto start=tree.localPosToWorld(0,btVector3(0,0,0));
            const auto normal=tree.localDirToWorld(0,tree.getLink(0).getAxisTop(0));
            const auto velocity=tree.localDirToWorld(0,tree.getLink(0).getAxisBottom(1)*v[1]+tree.getLink(0).getAxisBottom(2)*v[2]);
            const double angle=angularRate*dt;
            const auto expected=std::abs(angle)<1e-6 ? start+dt*(velocity*(1-angle*angle/6)+normal.cross(velocity)*(angle/2-angle*angle*angle/24))
                : start+dt*(velocity*(std::sin(angle)/angle)+normal.cross(velocity)*((1-std::cos(angle))/angle));
            tree.stepPositionsMultiDof(dt);tree.forwardKinematics(s.rotations,s.origins);
            worst=std::max(worst,double(tree.localPosToWorld(0,btVector3(0,0,0)).distance(expected)));
        }
    }
    std::printf("planar_finite_step hz=60 constantTwistErrorM=%.12g\n",worst);
    check(worst<1e-12,"planar finite-step translation differs from analytic constant body twist");
}

// A force-free planar body's COM travels at constant world velocity. Its
// body-frame translational rate rotates oppositely to its angular velocity.
// This oracle does not use Bullet's ABA, constraint rows or mass response.
static void inertialBias() {
    double worstAcceleration=0,worstPower=0;
    for(const auto axis:{btVector3(1,0,0),btVector3(-1,0,0),btVector3(.2,-.3,.7).normalized()}) {
        btMultiBody tree(1,1000,btVector3(200,300,400),true,false);
        tree.setupPlanar(0,100,btVector3(10,10,10),-1,btQuaternion::getIdentity(),axis,btVector3(.2,-.4,.3),true);
        tree.finalizeMultiDof();tree.setLinearDamping(0);tree.setAngularDamping(0);
        const double q[3]={.31,.13,-.09},v[3]={4.,-.7,1.2};
        tree.setJointPosMultiDof(0,q);tree.setJointVelMultiDof(0,v);
        Scratch s;s.prepare(tree);
        const auto& link=tree.getLink(0);
        const auto localVelocity=link.getAxisBottom(1)*v[1]+link.getAxisBottom(2)*v[2];
        const auto expected=-v[0]*axis.cross(localVelocity);
        const double before=kinetic(tree),epsilon=1e-6;
        tree.computeAccelerationsArticulatedBodyAlgorithmMultiDof(epsilon,s.scalars,s.vectors,s.matrices,false,false,false);
        const auto* after=tree.getJointVelMultiDof(0);
        const auto acceleration=link.getAxisBottom(1)*((after[1]-v[1])/epsilon)+link.getAxisBottom(2)*((after[2]-v[2])/epsilon);
        worstAcceleration=std::max({worstAcceleration,double(acceleration.distance(expected)),std::abs(double(after[0]-v[0])/epsilon)});
        // A forward velocity update has an O(h^2) energy remainder; subtract
        // that known quadratic term before checking the continuous power law.
        const double power=(kinetic(tree)-before)/epsilon-.5*100*expected.length2()*epsilon;
        worstPower=std::max(worstPower,std::abs(power));
    }
    std::printf("planar_inertial_bias accelerationError=%.12g powerErrorW=%.12g\n",worstAcceleration,worstPower);
    check(worstAcceleration<1e-8 && worstPower<1e-7,"planar ABA bias differs from force-free rigid-body dynamics");
}

// Independent closed-form backward-Euler Kelvin-Voigt pair. Both participants
// and all three reaction components live in the actual common world solver.
static void captureConstitutive(bool sameTree) {
    btDefaultCollisionConfiguration config;btCollisionDispatcher dispatcher(&config);btDbvtBroadphase broadphase;
    CoupledNormals solver;solver.enabled=true;
    btMultiBodyDynamicsWorld world(&dispatcher,&broadphase,&solver,&config);
    world.setMultiBodyConstraintSolver(&solver);world.setGravity(btVector3(0,0,0));
    world.getSolverInfo().m_numIterations=20;world.getSolverInfo().m_splitImpulse=false;
    btMultiBody tree(sameTree ? 1 : 0,1000,btVector3(200,300,400),false,false);
    const btVector3 zero(0,0,0),initialError(.0001,-.0002,.0003),va(.03,-.02,.01),vb(-.01,.015,-.025);
    if(sameTree) tree.setupPlanar(0,50,btVector3(7,9,11),-1,btQuaternion::getIdentity(),btVector3(1,0,0),zero,true);
    tree.finalizeMultiDof();tree.setLinearDamping(0);tree.setAngularDamping(0);
    tree.setBaseVel(va);
    btBoxShape shape(btVector3(.1,.1,.1));
    btMultiBodyLinkCollider base(&tree,-1),link(&tree,0);base.setCollisionShape(&shape);tree.setBaseCollider(&base);
    world.addMultiBody(&tree);world.addCollisionObject(&base,1,0);
    btRigidBody body(50,nullptr,&shape,btVector3(7,9,11));body.setDamping(0,0);body.setActivationState(DISABLE_DEACTIVATION);
    btTransform pose=btTransform::getIdentity();pose.setOrigin(-initialError);body.setWorldTransform(pose);body.setLinearVelocity(vb);
    if(sameTree) {
        // Only Y/Z relative translations exist. X is a zero-rank capture row:
        // choose no authored X error/velocity instead of dropping that row.
        const double q[3]={0.,.0003,.0002},v[3]={0.,-.035,-.035};
        tree.setJointPosMultiDof(0,q);tree.setJointVelMultiDof(0,v);
        tree.getLink(0).m_collider=&link;link.setCollisionShape(&shape);world.addCollisionObject(&link,1,0);
    } else world.addRigidBody(&body,1,0);
    world.forwardKinematics();
    FiniteCapture capture=sameTree ? FiniteCapture(&tree,-1,&tree,0,zero,zero) : FiniteCapture(&tree,-1,&body,zero,zero);
    capture.setMaxAppliedImpulse(1e6);world.addMultiBodyConstraint(&capture);
    const double dt=1./60,k=capture.stiffness,c=capture.damping;
    double maxVelocityError=0,maxPositionError=0,maxEnergyGain=0,maxConstitutiveError=0,maxWorkBalanceError=0;
    auto relativeVelocity=[&]() {
        if(!sameTree) return tree.getBaseVel()-body.getLinearVelocity();
        btVector3 omega[2],vel[2];tree.compTreeLinkVelocities(omega,vel);
        return tree.getBaseVel()-tree.localDirToWorld(0,vel[1]);
    };
    auto energy=[&]() {return kinetic(tree)+(sameTree ? 0. : .5*50*body.getLinearVelocity().length2())+capture.potential();};
    for(int step=0;step<60;++step) {
        const auto e0=capture.separation(),u0=relativeVelocity();const auto eBefore=energy();
        const double inverseMass=1./1000+1./50;
        const auto impulse=-(k*e0+(c+dt*k)*u0)*(dt/(1+dt*(c+dt*k)*inverseMass));
        const auto expectedU=u0+inverseMass*impulse,expectedE=e0+dt*expectedU;
        world.stepSimulation(dt,0,dt);
        const auto u1=relativeVelocity(),e1=capture.separation();
        maxVelocityError=std::max(maxVelocityError,double(u1.distance(expectedU)));
        maxPositionError=std::max(maxPositionError,double(e1.distance(expectedE)));
        maxEnergyGain=std::max(maxEnergyGain,energy()-eBefore);
        const double implicitLoss=.5/inverseMass*(u1-u0).length2()+.5*k*(e1-e0).length2()+dt*c*u1.length2();
        maxWorkBalanceError=std::max(maxWorkBalanceError,std::abs(energy()-eBefore+implicitLoss));
        const auto installedImpulse=(u1-u0)/inverseMass;
        maxConstitutiveError=std::max(maxConstitutiveError,double((installedImpulse+dt*(k*e1+c*u1)).length()));
    }
    std::printf("finite_capture_constitutive hz=60 iterations=20 sameTree=%d velocityError=%.12g positionErrorM=%.12g impulseLawErrorNs=%.12g workBalanceErrorJ=%.12g maxGainJ=%.12g accepted=%d attempts=%d\n",
        int(sameTree),maxVelocityError,maxPositionError,maxConstitutiveError,maxWorkBalanceError,maxEnergyGain,int(solver.successes),int(solver.attempts));
    world.removeMultiBodyConstraint(&capture);if(sameTree) world.removeCollisionObject(&link);else world.removeRigidBody(&body);
    world.removeCollisionObject(&base);world.removeMultiBody(&tree);
    check(maxVelocityError<1e-8 && maxPositionError<1e-10 && maxConstitutiveError<1e-5 && maxWorkBalanceError<1e-8 && maxEnergyGain<=1e-8,
        "finite capture differs from independent implicit constitutive response/work");
    check(solver.successes==solver.attempts && solver.attempts>0,"finite capture did not use common world solve");
}

static void materialMapping() {
    btMultiBody tree(2,1000,btVector3(200,300,400),false,false);
    for(int l=0;l<2;++l) tree.setupPrismatic(l,100,btVector3(10,12,15),-1,btQuaternion::getIdentity(),
        btVector3(0,1,0),btVector3(0,-.5,l ? .7 : -.7),btVector3(0,0,0),true);
    tree.finalizeMultiDof();tree.setLinearDamping(0);tree.setAngularDamping(0);
    const btTransform pose(btQuaternion(btVector3(.2,.3,.4).normalized(),.37),btVector3(.4,2,-.7));
    const double q[2]={.13,-.09};
    Scratch scratch;
    auto reset=[&]() {tree.setBaseWorldTransform(pose);for(int l=0;l<2;++l) tree.setJointPos(l,q[l]);
        tree.clearVelocities();scratch.prepare(tree);};
    const material_surface::OwnerPoint a{0,btVector3(0,-.1,.03)},b{1,btVector3(0,-.1,-.04)};
    const btVector3 axisLocal(1,0,0),force(.7,-1.3,2.1);
    double derivativeError=0,powerError=0,installedError=0,energyError=0;
    for(double fraction:{0.,.13,.71,1.}) for(double normalOffset:{-.05,0.,.05}) for(double lateral:{-.3,.2}) {
        reset();const int count=tree.getNumDofs()+6;
        const auto row=material_surface::row(tree,a,b,-1,axisLocal,fraction,normalOffset,lateral,force,
            scratch.scalars,scratch.vectors,scratch.matrices);
        auto point=[&]() {return material_surface::map(tree.localPosToWorld(a.link,a.local),tree.localPosToWorld(b.link,b.local),
            tree.localDirToWorld(-1,axisLocal),fraction,normalOffset,lateral,force).point;};
        const double epsilon=1e-6;
        for(int i=0;i<count;++i) {
            std::vector<btScalar> unit(count,0);unit[i]=1;tree.applyDeltaVeeMultiDof(unit.data(),1);
            tree.stepPositionsMultiDof(epsilon);tree.forwardKinematics(scratch.rotations,scratch.origins);const auto plus=point();
            reset();tree.applyDeltaVeeMultiDof(unit.data(),1);tree.stepPositionsMultiDof(-epsilon);
            tree.forwardKinematics(scratch.rotations,scratch.origins);const auto minus=point();
            derivativeError=std::max(derivativeError,std::abs(double(row[i])-force.dot((plus-minus)/(2*epsilon))));
            reset();
        }
        const auto sample=material_surface::map(tree.localPosToWorld(a.link,a.local),tree.localPosToWorld(b.link,b.local),
            tree.localDirToWorld(-1,axisLocal),fraction,normalOffset,lateral,force);
        tree.setBaseOmega(btVector3(.17,-.11,.21));tree.setBaseVel(btVector3(.4,-.3,.2));
        tree.setJointVel(0,.23);tree.setJointVel(1,-.31);
        const auto* v=tree.getVelocityVector();double mappedPower=0;for(int i=0;i<count;++i) mappedPower+=row[i]*v[i];
        btVector3 omega[3],linear[3];tree.compTreeLinkVelocities(omega,linear);
        auto ownerVelocity=[&](int link,const btVector3& local) {return tree.localDirToWorld(link,linear[link+1]+omega[link+1].cross(local));};
        const double ownerPower=sample.forceA.dot(ownerVelocity(a.link,a.local))+sample.forceB.dot(ownerVelocity(b.link,b.local))+
            sample.axisTorque.dot(tree.getBaseOmega());
        powerError=std::max(powerError,std::abs(mappedPower-ownerPower));
        std::vector<btScalar> response(count);scratch.prepare(tree);
        tree.calcAccelerationDeltasMultiDof(row.data(),response.data(),scratch.scalars,scratch.vectors);
        const double before=kinetic(tree),impulse=2.7;
        std::vector<btScalar> velocityBefore(v,v+count);double inverse=0;for(int i=0;i<count;++i) inverse+=row[i]*response[i];
        tree.applyDeltaVeeMultiDof(response.data(),impulse);
        for(int i=0;i<count;++i) installedError=std::max(installedError,std::abs(double(tree.getVelocityVector()[i])-velocityBefore[i]-impulse*response[i]));
        energyError=std::max(energyError,std::abs(kinetic(tree)-before-impulse*mappedPower-.5*impulse*impulse*inverse));
    }
    // Boundary policy is explicit: no zero-length convex primitive is invented.
    bool rejected=false;try {material_surface::map(btVector3(0,0,0),btVector3(0,0,0),axisLocal,.5,.05,0,force);}
    catch(const std::invalid_argument&) {rejected=true;}
    std::printf("material_multibody_map samples=24 derivativeError=%.12g virtualWorkErrorW=%.12g installedError=%.12g energyErrorJ=%.12g collapsedRejected=%d\n",
        derivativeError,powerError,installedError,energyError,int(rejected));
    check(derivativeError<1e-8 && powerError<1e-10 && installedError<1e-12 && energyError<1e-8 && rejected,
        "endpoint material map loses derivative,owner reaction or actual impulse energy");
}

// Move only the planar director's ancestor. The endpoints stay fixed on
// the base, so the point derivative measures the director torque in isolation.
static void materialDirectorOwner() {
    const btVector3 inertia(2, 3, 4);
    const btVector3 zero(0, 0, 0);
    btMultiBody tree(2, 10, inertia, true, false);
    tree.setupPlanar(0, 2, inertia, -1, btQuaternion::getIdentity(), btVector3(0, 1, 0), zero, true);
    tree.setupFixed(1, 1, inertia, 0, btQuaternion(btVector3(0, 0, 1), .24), zero, zero, true);
    tree.finalizeMultiDof();
    Scratch scratch;
    const material_surface::OwnerPoint a{-1, btVector3(-.2, .1, -.6)};
    const material_surface::OwnerPoint b{-1, btVector3(.1, -.2, .8)};
    const btVector3 axis(1, 0, 0);
    const btVector3 force(.7, -.3, 2.1);
    const auto setAngle = [&](double theta) {
        const btScalar state[]{theta, .12, -.14};
        tree.setJointPosMultiDof(0, state);
        scratch.prepare(tree);
    };
    const auto point = [&]() {
        return material_surface::map(tree.localPosToWorld(-1, a.local), tree.localPosToWorld(-1, b.local),
                                     tree.localDirToWorld(1, axis), .37, -.09, .23, force).point;
    };
    constexpr double theta = .3;
    constexpr double epsilon = 1e-6;
    setAngle(theta + epsilon);
    const auto plus = point();
    setAngle(theta - epsilon);
    const auto minus = point();
    setAngle(theta);
    const double expected = force.dot((plus - minus) / (2 * epsilon));
    const auto row = material_surface::row(tree, a, b, 1, axis, .37, -.09, .23, force,
                                          scratch.scalars, scratch.vectors, scratch.matrices);
    const auto angular = 6 + tree.getLink(0).m_dofOffset;
    std::printf("material_director_ancestor measured=%.17g mapped=%.17g\n", expected, double(row[angular]));
    check(std::abs(expected) > .1 && std::abs(expected - row[angular]) < 1e-8,
          "Material constraint loses virtual work of its planar director ancestor");
}

static void zeroRankCapture() {
    btDefaultCollisionConfiguration config;btCollisionDispatcher dispatcher(&config);btDbvtBroadphase broadphase;
    CoupledNormals solver;solver.enabled=true;btMultiBodyDynamicsWorld world(&dispatcher,&broadphase,&solver,&config);
    world.setMultiBodyConstraintSolver(&solver);world.setGravity(btVector3(0,0,0));world.getSolverInfo().m_numIterations=20;
    btMultiBody tree(1,1000,btVector3(200,300,400),false,false);
    tree.setupFixed(0,50,btVector3(7,9,11),-1,btQuaternion::getIdentity(),btVector3(.0002,0,0),btVector3(0,0,0),true);
    tree.finalizeMultiDof();tree.setLinearDamping(0);tree.setAngularDamping(0);
    btBoxShape shape(btVector3(.1,.1,.1));btMultiBodyLinkCollider base(&tree,-1),link(&tree,0);
    base.setCollisionShape(&shape);link.setCollisionShape(&shape);tree.setBaseCollider(&base);tree.getLink(0).m_collider=&link;
    world.addMultiBody(&tree);world.addCollisionObject(&base,1,0);world.addCollisionObject(&link,1,0);world.forwardKinematics();
    const btVector3 zero(0,0,0);FiniteCapture capture(&tree,-1,&tree,0,zero,zero);capture.setMaxAppliedImpulse(1e6);
    world.addMultiBodyConstraint(&capture);const double initial=capture.potential(),dt=1./60;
    world.stepSimulation(dt,0,dt);
    const double expected=capture.stiffness*capture.separation().x()*dt;
    const double reaction=capture.getAppliedImpulse(0),gain=kinetic(tree)+capture.potential()-initial;
    std::printf("finite_capture_zero_rank expectedNs=%.12g actualNs=%.12g speed=%.12g gainJ=%.12g accepted=%d attempts=%d\n",
        expected,reaction,double(tree.getBaseVel().length()+tree.getBaseOmega().length()),gain,int(solver.successes),int(solver.attempts));
    world.removeMultiBodyConstraint(&capture);world.removeCollisionObject(&link);world.removeCollisionObject(&base);world.removeMultiBody(&tree);
    check(std::abs(reaction-expected)<1e-7 && kinetic(tree)<1e-12 && std::abs(gain)<1e-8 && std::abs(reaction)>1,
        "finite zero-rank row lost required elastic reaction or energized tree");
}

static void collapsedMaterialFrame() {
    const btVector3 a(.2,-.4,.3),axis(1,0,0),normal(0,1,0),direction(0,0,-1),impulse(.7,-1.3,2.1);
    const btVector3 velocity(.3,-.1,.2),omega(.4,-.2,.7);
    const double h=.05,w=.3,s=.71,epsilon=1e-6;
    const auto sample=material_surface::collapsed(a,a,axis,normal,s,h,w,impulse);
    auto rotatedPoint=[&](double dt) {
        const btQuaternion turn(omega.normalized(),omega.length()*dt);
        const auto endpoint=a+velocity*dt;
        return material_surface::collapsed(endpoint,endpoint,quatRotate(turn,axis),quatRotate(turn,normal),s,h,w,impulse).point;
    };
    const auto rate=(rotatedPoint(epsilon)-rotatedPoint(-epsilon))/(2*epsilon);
    const double powerError=std::abs(impulse.dot(rate)-sample.forceA.dot(velocity)-sample.forceB.dot(velocity)-sample.axisTorque.dot(omega));
    double boundaryError=0;
    for(double length:{1e-2,1e-4,1e-6,1e-8}) {
        const auto near=material_surface::map(a,a+length*direction,axis,s,h,w,impulse);
        boundaryError=std::max(boundaryError,double((near.point-sample.point-s*length*direction).length()));
    }
    bool invalidFrame=false,nonzero=false;
    try {material_surface::collapsed(a,a,axis,btVector3(0,0,0),s,h,w,impulse);} catch(const std::invalid_argument&) {invalidFrame=true;}
    try {material_surface::collapsed(a,a+direction,axis,normal,s,h,w,impulse);} catch(const std::invalid_argument&) {nonzero=true;}
    std::printf("collapsed_material_frame emptyCollision=1 framePowerErrorW=%.12g collinearBoundaryErrorM=%.12g invalidFrameRejected=%d nonzeroRejected=%d\n",
        powerError,boundaryError,int(invalidFrame),int(nonzero));
    check(powerError<1e-8 && boundaryError<1e-12 && invalidFrame && nonzero,"collapsed material frame loses finite geometry/virtual work");
}

static void installedMaterialReaction(bool emptyMaterial=false) {
    btDefaultCollisionConfiguration config;btCollisionDispatcher dispatcher(&config);btDbvtBroadphase broadphase;
    CoupledNormals solver;solver.enabled=true;btMultiBodyDynamicsWorld world(&dispatcher,&broadphase,&solver,&config);
    world.setMultiBodyConstraintSolver(&solver);world.setGravity(btVector3(0,0,0));world.getSolverInfo().m_numIterations=20;
    world.getSolverInfo().m_splitImpulse=false;
    btMultiBody tree(2,1000,btVector3(200,300,400),false,false);
    for(int l=0;l<2;++l) tree.setupPrismatic(l,100,btVector3(10,12,15),-1,btQuaternion::getIdentity(),
        btVector3(0,1,0),btVector3(0,-.5,l ? .7 : -.7),btVector3(0,0,0),true);
    tree.finalizeMultiDof();tree.setLinearDamping(0);tree.setAngularDamping(0);tree.setJointPos(0,.13);tree.setJointPos(1,-.09);
    btBoxShape shape(btVector3(.1,.1,.1));btMultiBodyLinkCollider base(&tree,-1),left(&tree,0),right(&tree,1);
    for(auto* collider:{&base,&left,&right}) collider->setCollisionShape(&shape);
    tree.setBaseCollider(&base);tree.getLink(0).m_collider=&left;tree.getLink(1).m_collider=&right;
    world.addMultiBody(&tree);for(auto* collider:{&base,&left,&right}) world.addCollisionObject(collider,1,0);
    world.forwardKinematics();Scratch scratch;scratch.prepare(tree);
    const material_surface::OwnerPoint a{0,btVector3(0,-.1,.03)},b{1,btVector3(0,-.1,-.04)};
    const btVector3 director(1,0,0),zero(0,0,0),incoming(.03,-.02,.04);
    const double fraction=.71,height=-.05,width=.2;
    const auto point=material_surface::map(tree.localPosToWorld(0,a.local),tree.localPosToWorld(1,b.local),director,
        fraction,height,width,zero).point;
    btEmptyShape emptyShape;
    btRigidBody body(50,nullptr,emptyMaterial ? static_cast<btCollisionShape*>(&emptyShape) : &shape,btVector3(7,9,11));
    body.setDamping(0,0);body.setActivationState(DISABLE_DEACTIVATION);
    btTransform pose=btTransform::getIdentity();pose.setOrigin(point);body.setWorldTransform(pose);body.setLinearVelocity(incoming);
    world.addRigidBody(&body,1,0);
    MaterialPointConstraint constraint(&tree,a,b,-1,director,fraction,height,width,&body,zero);
    constraint.setMaxAppliedImpulse(1e6);world.addMultiBodyConstraint(&constraint);
    const int count=tree.getNumDofs()+6;
    std::vector<std::vector<btScalar>> jac(3),response(3,std::vector<btScalar>(count));
    std::vector<double> matrix(9),rhs(3);
    for(int axis=0;axis<3;++axis) {
        btVector3 direction(0,0,0);direction[axis]=-1;
        jac[axis]=material_surface::row(tree,a,b,-1,director,fraction,height,width,direction,scratch.scalars,scratch.vectors,scratch.matrices);
        tree.calcAccelerationDeltasMultiDof(jac[axis].data(),response[axis].data(),scratch.scalars,scratch.vectors);
        rhs[axis]=-incoming[axis];
    }
    for(int i=0;i<3;++i) for(int j=0;j<3;++j) {
        matrix[i*3+j]=(i==j ? 1./50 : 0.);
        for(int d=0;d<count;++d) matrix[i*3+j]+=jac[i][d]*response[j][d];
    }
    const auto impulse=solve(matrix,rhs,3);std::vector<double> expected(count,0);
    for(int d=0;d<count;++d) for(int axis=0;axis<3;++axis) expected[d]+=response[axis][d]*impulse[axis];
    const auto expectedBody=incoming+btVector3(impulse[0],impulse[1],impulse[2])/50;
    const double initial=.5*50*incoming.length2();world.stepSimulation(btScalar(1)/60,0,btScalar(1)/60);
    double error=body.getLinearVelocity().distance(expectedBody);
    for(int d=0;d<count;++d) error=std::max(error,std::abs(double(tree.getVelocityVector()[d])-expected[d]));
    const double gain=kinetic(tree)+.5*50*body.getLinearVelocity().length2()-initial;
    const auto inverseInertia=body.getInvInertiaDiagLocal();
    const bool materialFinite=body.getInvMass()==btScalar(1)/50 && std::abs(double(inverseInertia.x())-1./7)<1e-12 &&
        std::abs(double(inverseInertia.y())-1./9)<1e-12 && std::abs(double(inverseInertia.z())-1./11)<1e-12;
    const bool noContact=!emptyMaterial || dispatcher.getNumManifolds()==0;
    std::printf("material_installed_reaction hz=60 iterations=20 emptyMaterial=%d finiteMassInertia=%d velocityError=%.12g gainJ=%.12g wheel0Speed=%.12g wheel1Speed=%.12g accepted=%d attempts=%d residual=%.12g\n",
        int(emptyMaterial),int(materialFinite),error,gain,double(tree.getJointVel(0)),double(tree.getJointVel(1)),int(solver.successes),int(solver.attempts),solver.maxInstalledResidual);
    world.removeMultiBodyConstraint(&constraint);world.removeRigidBody(&body);
    for(auto* collider:{&base,&left,&right}) world.removeCollisionObject(collider);world.removeMultiBody(&tree);
    check(error<1e-10 && gain<=1e-8 && materialFinite && noContact && std::abs(tree.getJointVel(0))>1e-7 && std::abs(tree.getJointVel(1))>1e-7,
        "mapped material row lost common-world installed reaction or passive impulse");
    check(solver.successes==solver.attempts && solver.attempts>0 && solver.maxInstalledResidual<=1e-8,
        "mapped material row did not satisfy common solver contract");
    check(world.getNumCollisionObjects()==0 && world.getNumMultiBodyConstraints()==0 && world.getNumMultibodies()==0,
        "mapped material teardown leaks participants");
}

int main(int argc,char** argv) {
    try {
        check(sizeof(btScalar)==8,"planar probe requires actual double Bullet");
        const std::string mode=argc>1 ? argv[1] : "all";
        const std::vector<std::string> modes={"all","basis","kinematics","response","world","loaded","supported","external","wrench",
            "finite-step","serial-world","serial-loaded","serial-supported","inertial-bias","finite-world","finite-loaded","finite-supported",
            "capture-mixed","capture-tree","material-map","capture-zero","material-collapsed","material-installed","material-empty","material-director"};
        check(std::find(modes.begin(),modes.end(),mode)!=modes.end(),"unknown planar probe mode");
        const btVector3 axes[]={btVector3(1,0,0),btVector3(-1,0,0),btVector3(-1,1e-8,0).normalized(),btVector3(.2,-.3,.7).normalized()};
        if(mode=="basis" || mode=="all") for(const auto& axis:axes) basis(axis);
        if(mode=="kinematics" || mode=="all") for(const auto& axis:axes) kinematics(axis);
        if(mode=="response" || mode=="all") aggregateResponse();
        if(mode=="world" || mode=="all") sharedWorld();
        if(mode=="loaded" || mode=="all") sharedWorld(true);
        if(mode=="supported") sharedWorld(true,true);
        if(mode=="external") mixedExternalForce();
        if(mode=="wrench") mixedExternalWrench();
        if(mode=="finite-step") finiteStepKinematics();
        if(mode=="serial-world") sharedWorld(false,false,true);
        if(mode=="serial-loaded") sharedWorld(true,false,true);
        if(mode=="serial-supported") sharedWorld(true,true,true);
        if(mode=="inertial-bias") inertialBias();
        if(mode=="finite-world") sharedWorld(false,false,false,true);
        if(mode=="finite-loaded") sharedWorld(true,false,false,true);
        if(mode=="finite-supported") sharedWorld(true,true,false,true);
        if(mode=="capture-mixed") captureConstitutive(false);
        if(mode=="capture-tree") captureConstitutive(true);
        if(mode=="material-map") materialMapping();
        if (mode == "material-director") materialDirectorOwner();
        if(mode=="capture-zero") zeroRankCapture();
        if(mode=="material-collapsed") collapsedMaterialFrame();
        if(mode=="material-installed") installedMaterialReaction();
        if(mode=="material-empty") installedMaterialReaction(true);
        return 0;
    } catch(const std::exception& e) {std::fprintf(stderr,"%s\n",e.what());return 1;}
}
