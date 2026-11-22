// Actual pinned Bullet integration and reduced-coordinate response probes.
// No production solver or vehicle configuration is replaced by this executable.
#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Featherstone/btMultiBody.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraintSolver.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btMultiBodyPoint2Point.h"
#include "BulletDynamics/Featherstone/btMultiBodyJointLimitConstraint.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>
#include "../../../main/native/articulation/cone_candidate.h"
#include "coupled_normals.h"
#include "speculative_limit.h"
#include "implicit_spring.h"

static void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

static void projectedContactAfterRejectedValidation() {
    const double coupling = std::ldexp(1.0, 20);
    const double response = std::ldexp(1.0, 41);
    const std::vector<double> matrix{1.0, coupling, coupling, response};
    const std::vector<double> rhs{-std::ldexp(1.0, -37), -std::ldexp(1.0, -17)};
    const std::vector<double> lower{0.0, -1.0};
    const std::vector<double> upper{1.0, 1.0};
    std::vector<double> impulses{0.0, -std::ldexp(1.0, -38)};
    int updates = 0;

    // The first correction reaches the unconstrained solution. Validation clamps
    // the first row to zero and rejects the resulting second-row velocity error.
    const bool solved = articulation_cone::boundedProjectedContact(
        matrix, rhs, lower, upper, {}, impulses, 2, updates);
    require(solved && updates == 2, "projected contact must recover after validation clamps and rejects");
    // With the first impulse at its lower bound, the second row is diagonal.
    require(impulses[0] == 0.0 && impulses[1] == rhs[1] / response,
            "second correction must solve the original response at the clamped impulse");
}

static void gravity(int hz) {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broadphase;
    btSequentialImpulseConstraintSolver solver;
    btDiscreteDynamicsWorld world(&dispatcher, &broadphase, &solver, &config);
    // Same float-authored inputs and dt as the existing shipped-JNI regression.
    const btScalar g = btScalar(-9.81f), dt = btScalar(1.f / hz), mass = 55000;
    world.setGravity(btVector3(0, g, 0));
    btBoxShape shape(btVector3(.5, .5, .5));
    btVector3 inertia; shape.calculateLocalInertia(mass, inertia);
    btRigidBody body(mass, nullptr, &shape, inertia);
    btTransform pose = btTransform::getIdentity(); pose.setOrigin(btVector3(0, 20, 0));
    body.setWorldTransform(pose); body.setLinearVelocity(btVector3(0, btScalar(-1.3f), 0));
    body.setDamping(0, 0); body.setActivationState(DISABLE_DEACTIVATION);
    world.addRigidBody(&body, 1, 0);
    const double before = body.getLinearVelocity().y();
    world.stepSimulation(dt, 0, dt);
    const double after = body.getLinearVelocity().y();
    const double delta = .5 * double(mass) * (after * after - before * before);
    const double work = double(mass) * double(g) * double(dt) * (before + after) * .5;
    const double residual = delta - work;
    std::printf("native_gravity scalarBytes=%zu hz=%d before=%.17g after=%.17g residualJ=%.12g\n",
        sizeof(btScalar), hz, before, after, residual);
    world.removeRigidBody(&body);
    require(std::abs(residual) < .001, "actual Bullet gravity integration exceeds original .001 J gate");
}

static void sharedTreeResponse() {
    btMultiBody tree(2, 1000, btVector3(200, 300, 400), false, false);
    const btQuaternion identity(0, 0, 0, 1);
    for (int link = 0; link < 2; ++link)
        tree.setupPrismatic(link, 100, btVector3(10, 12, 15), -1, identity,
            btVector3(0, 1, 0), btVector3(link ? 1 : -1, 0, 0), btVector3(0, 0, 0), true);
    tree.finalizeMultiDof(); tree.setLinearDamping(0); tree.setAngularDamping(0);
    btAlignedObjectArray<btQuaternion> rotations;
    btAlignedObjectArray<btVector3> origins, scratchV;
    btAlignedObjectArray<btScalar> scratchR;
    btAlignedObjectArray<btMatrix3x3> scratchM;
    tree.forwardKinematics(rotations, origins);
    tree.computeAccelerationsArticulatedBodyAlgorithmMultiDof(btScalar(1. / 60),
        scratchR, scratchV, scratchM, false, false, false);
    const int n = tree.getNumDofs() + 6;
    std::vector<btScalar> a(n), b(n), combined(n), da(n), db(n), dc(n);
    // A real relative point row between two links of one floating tree.
    tree.fillConstraintJacobianMultiDof(0, btVector3(-1, 0, 0), btVector3(0, 0, 0),
        btVector3(1, 0, 0), a.data(), scratchR, scratchV, scratchM);
    tree.fillConstraintJacobianMultiDof(1, btVector3(1, 0, 0), btVector3(0, 0, 0),
        btVector3(-1, 0, 0), b.data(), scratchR, scratchV, scratchM);
    for (int i = 0; i < n; ++i) combined[i] = a[i] + b[i];
    tree.calcAccelerationDeltasMultiDof(a.data(), da.data(), scratchR, scratchV);
    tree.calcAccelerationDeltasMultiDof(b.data(), db.data(), scratchR, scratchV);
    tree.calcAccelerationDeltasMultiDof(combined.data(), dc.data(), scratchR, scratchV);
    double separate = 0, merged = 0, cross = 0;
    for (int i = 0; i < n; ++i) {
        separate += double(a[i])*da[i] + double(b[i])*db[i];
        merged += double(combined[i])*dc[i];
        cross += double(a[i])*db[i] + double(b[i])*da[i];
    }
    std::printf("same_tree_response dofs=%d separate=%.12g combined=%.12g cross=%.12g\n",
        n, separate, merged, cross);
    require(separate > 0, "negative control must have nonzero independent responses");
    require(std::abs(merged) < 1e-10, "locked relative translation must have zero combined response");
    require(std::abs(merged-separate-cross) < 1e-9, "same-tree cross terms must reconcile");
}

static void jacobianAndVirtualWork() {
    btMultiBody tree(2,1000,btVector3(200,300,400),false,false);
    for (int link=0;link<2;++link)
        tree.setupPrismatic(link,100,btVector3(10,12,15),-1,btQuaternion(0,0,0,1),
            btVector3(0,1,0),btVector3(link?1:-1,0,0),btVector3(0,0,0),true);
    tree.finalizeMultiDof();
    btTransform pose(btQuaternion(btVector3(.2,.3,.4).normalized(),.37),btVector3(.4,2,-.7));
    tree.setBaseWorldTransform(pose); tree.setJointPos(0,.13); tree.setJointPos(1,-.09);
    tree.setBaseVel(btVector3(.4,-.3,.2)); tree.setBaseOmega(btVector3(.17,-.11,.21));
    tree.setJointVel(0,-.23); tree.setJointVel(1,.31);
    btAlignedObjectArray<btQuaternion> rotations;
    btAlignedObjectArray<btVector3> origins,scratchV;
    btAlignedObjectArray<btScalar> scratchR;
    btAlignedObjectArray<btMatrix3x3> scratchM;
    tree.forwardKinematics(rotations,origins);
    const btVector3 localPoint(.12,-.07,.04), direction(.3,-.7,.2), force(2,-3,5);
    const auto point=tree.localPosToWorld(0,localPoint);
    const int n=tree.getNumDofs()+6;
    std::vector<btScalar> j(n),wrench(n),response(n);
    const std::vector<btScalar> velocity(tree.getVelocityVector(),tree.getVelocityVector()+n);
    tree.fillConstraintJacobianMultiDof(0,point,btVector3(0,0,0),direction,
        j.data(),scratchR,scratchV,scratchM);
    double rate=0;
    for(int i=0;i<n;++i) rate+=double(j[i])*velocity[i];
    const btScalar epsilon=1e-6;
    tree.stepPositionsMultiDof(epsilon); tree.forwardKinematics(rotations,origins);
    const auto plus=tree.localPosToWorld(0,localPoint);
    tree.setBaseWorldTransform(pose); tree.setJointPos(0,.13); tree.setJointPos(1,-.09);
    tree.stepPositionsMultiDof(-epsilon); tree.forwardKinematics(rotations,origins);
    const auto minus=tree.localPosToWorld(0,localPoint);
    const double finiteDifference=direction.dot((plus-minus)/(2*epsilon));
    require(std::abs(rate-finiteDifference)<1e-9,"multibody point Jacobian differs from actual kinematics");
    tree.setBaseWorldTransform(pose); tree.setJointPos(0,.13); tree.setJointPos(1,-.09);
    tree.forwardKinematics(rotations,origins);
    tree.computeAccelerationsArticulatedBodyAlgorithmMultiDof(btScalar(1./60),scratchR,scratchV,scratchM,false,false,false);
    tree.fillConstraintJacobianMultiDof(0,point,btVector3(0,0,0),force,
        wrench.data(),scratchR,scratchV,scratchM);
    tree.calcAccelerationDeltasMultiDof(wrench.data(),response.data(),scratchR,scratchV);
    double generalizedPower=0,positiveMass=0;
    for(int i=0;i<n;++i) {
        generalizedPower+=double(wrench[i])*velocity[i];
        positiveMass+=double(wrench[i])*response[i];
    }
    const double pointPower=force.dot((plus-minus)/(2*epsilon));
    std::printf("multibody_point finiteDifferenceError=%.12g virtualWorkErrorW=%.12g inverseMass=%.12g\n",
        rate-finiteDifference,generalizedPower-pointPower,positiveMass);
    require(std::abs(generalizedPower-pointPower)<1e-8,"point force transpose loses virtual work");
    require(positiveMass>0,"moving slider point must have positive effective inverse mass");
}

static void mixedWorld(int hz) {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broadphase;
    btMultiBodyConstraintSolver solver;
    btMultiBodyDynamicsWorld world(&dispatcher, &broadphase, &solver, &config);
    world.setGravity(btVector3(0,0,0));
    world.getSolverInfo().m_numIterations = 20;
    world.getSolverInfo().m_solverMode &= ~SOLVER_RANDMIZE_ORDER;
    btMultiBody tree(2, 1000, btVector3(200,300,400), false, false);
    for (int link = 0; link < 2; ++link)
        tree.setupPrismatic(link, 100, btVector3(10,12,15), -1, btQuaternion(0,0,0,1),
            btVector3(0,1,0), btVector3(link ? 1 : -1,0,0), btVector3(0,0,0), true);
    tree.finalizeMultiDof(); tree.setLinearDamping(0); tree.setAngularDamping(0);
    btBoxShape baseShape(btVector3(.3,.3,.3)), wheelShape(btVector3(.1,.1,.1));
    btMultiBodyLinkCollider base(&tree,-1), left(&tree,0), right(&tree,1);
    base.setCollisionShape(&baseShape); left.setCollisionShape(&wheelShape); right.setCollisionShape(&wheelShape);
    tree.setBaseCollider(&base); tree.getLink(0).m_collider = &left; tree.getLink(1).m_collider = &right;
    world.addMultiBody(&tree);
    world.addCollisionObject(&base,1,0); world.addCollisionObject(&left,1,0); world.addCollisionObject(&right,1,0);
    world.forwardKinematics();
    btVector3 inertia; wheelShape.calculateLocalInertia(50,inertia);
    btRigidBody plate(50,nullptr,&wheelShape,inertia);
    btTransform pose = btTransform::getIdentity(); pose.setOrigin(btVector3(-1,0,0));
    plate.setWorldTransform(pose); plate.setDamping(0,0); plate.setActivationState(DISABLE_DEACTIVATION);
    world.addRigidBody(&plate,1,0);
    btMultiBodyPoint2Point capture(&tree,0,&plate,btVector3(0,0,0),btVector3(0,0,0));
    capture.setMaxAppliedImpulse(1e6);
    world.addMultiBodyConstraint(&capture);
    const btScalar dt = btScalar(1)/btScalar(hz);
    plate.applyCentralImpulse(btVector3(.6,15,0));
    double maxGap = 0, maxMomentumError = 0, maxEnergy = 0;
    const auto momentum = [&]() {
        // Slider axes remain parallel to world Y in this symmetric fixture.
        return tree.getBaseVel()*1200
            +btVector3(0,100*(tree.getJointVel(0)+tree.getJointVel(1)),0)
            +plate.getLinearVelocity()*50;
    };
    const auto energy = [&]() {
        const double v = tree.getBaseVel().y(), a = tree.getJointVel(0), b = tree.getJointVel(1);
        return .5*1000*v*v + .5*1200*double(tree.getBaseVel().x()*tree.getBaseVel().x())
            + .5*100*(v+a)*(v+a) + .5*100*(v+b)*(v+b)
            +.5*50*double(plate.getLinearVelocity().length2());
    };
    for (int step = 0; step < hz; ++step) {
        world.stepSimulation(dt,0,dt);
        maxGap = std::max(maxGap,double(tree.localPosToWorld(0,btVector3(0,0,0))
            .distance(plate.getWorldTransform().getOrigin())));
        maxMomentumError = std::max(maxMomentumError,double(momentum().distance(btVector3(.6,15,0))));
        maxEnergy = std::max(maxEnergy,energy());
    }
    std::printf("mixed_world hz=%d maxGapM=%.12g momentumErrorNs=%.12g peakEnergyJ=%.12g sliderVel=%.12g baseVel=%.12g\n",
        hz,maxGap,maxMomentumError,maxEnergy,double(tree.getJointVel(0)),double(tree.getBaseVel().y()));
    require(maxGap < 1e-9,"mixed tree/rigid capture separates");
    require(maxMomentumError < 1e-9,"mixed tree/rigid solve loses momentum");
    require(std::abs(tree.getJointVel(0)) > .01,"slider must independently move");
    require(std::abs(tree.getBaseVel().x()-.6/1250)<1e-10,"locked wheel direction must react on the floating base");
    require(maxEnergy <= (15*15+.6*.6)/100+1e-9,"capture creates kinetic energy above the input impulse");
    world.removeMultiBodyConstraint(&capture);
    const auto beforeDetach = momentum()-plate.getLinearVelocity()*50;
    world.removeRigidBody(&plate);
    for (int i = 0; i < 4; ++i) world.stepSimulation(dt,0,dt);
    require((momentum()-plate.getLinearVelocity()*50).distance(beforeDetach) < 1e-9,"detach changes surviving tree momentum");
    // Recreate the constraint only after re-admitting the material body.
    // Recreate a fresh material body/constraint at the surviving tree. No
    // previously solved body's position or velocity is projected.
    btRigidBody replacement(50,nullptr,&wheelShape,inertia);
    pose.setOrigin(tree.localPosToWorld(0,btVector3(0,0,0))); replacement.setWorldTransform(pose);
    replacement.setLinearVelocity(plate.getLinearVelocity()); replacement.setDamping(0,0);
    btMultiBodyPoint2Point rebuilt(&tree,0,&replacement,btVector3(0,0,0),btVector3(0,0,0));
    rebuilt.setMaxAppliedImpulse(1e6);
    world.addRigidBody(&replacement,1,0); world.addMultiBodyConstraint(&rebuilt);
    world.stepSimulation(dt,0,dt);
    require(tree.localPosToWorld(0,btVector3(0,0,0)).distance(replacement.getWorldTransform().getOrigin())<1e-9,
        "rebuilt mixed capture separates");
    world.removeMultiBodyConstraint(&rebuilt); world.removeRigidBody(&replacement);
    world.removeCollisionObject(&right); world.removeCollisionObject(&left); world.removeCollisionObject(&base);
    world.removeMultiBody(&tree);
    require(world.getNumMultiBodyConstraints()==0 && world.getNumCollisionObjects()==0
        && world.getNumMultibodies()==0,"mixed-world teardown leaves participants");
}

#include "full_tree.h"

static void loadedContactAndLimit(int hz, bool coupled, bool speculative, bool springEnabled = false,
                                  bool saturated = false, bool wheelFriction = false,
                                  bool auditBoundedSpring = false) {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broadphase;
    CoupledNormals solver;solver.enabled=coupled;
    btMultiBodyDynamicsWorld world(&dispatcher,&broadphase,&solver,&config);
    world.setGravity(btVector3(0,-9.81,0));
    world.getSolverInfo().m_numIterations=20;
    world.getSolverInfo().m_solverMode &= ~SOLVER_RANDMIZE_ORDER;
    // Exercise the adapter independently of MultiBodyDynamicsWorld's default.
    // The caller requests one direction; the common solver must consistently
    // use two in setup/iterations without mutating this caller-owned setting.
    if(wheelFriction) world.getSolverInfo().m_solverMode &= ~SOLVER_USE_2_FRICTION_DIRECTIONS;
    btMultiBody tree(1,1000,btVector3(200,300,400),false,false);
    tree.setupPrismatic(0,100,btVector3(10,12,15),-1,btQuaternion(0,0,0,1),
        btVector3(0,1,0),btVector3(0,-.6,0),btVector3(0,0,0),true);
    tree.finalizeMultiDof();tree.setLinearDamping(0);tree.setAngularDamping(0);
    btTransform pose=btTransform::getIdentity();pose.setOrigin(btVector3(0,.9,0));tree.setBaseWorldTransform(pose);
    btBoxShape baseShape(btVector3(.3,.2,.3)),wheelShape(btVector3(.2,.2,.2)),plateShape(btVector3(.5,.05,.5)),floorShape(btVector3(3,.1,3));
    btMultiBodyLinkCollider base(&tree,-1),wheel(&tree,0);
    base.setCollisionShape(&baseShape);wheel.setCollisionShape(&wheelShape);
    tree.setBaseCollider(&base);tree.getLink(0).m_collider=&wheel;
    base.setFriction(0);wheel.setFriction(wheelFriction ? .8 : 0);
    world.addMultiBody(&tree);world.addCollisionObject(&base,2,0);world.addCollisionObject(&wheel,2,1);
    world.forwardKinematics();
    btAlignedObjectArray<btQuaternion> initialRotations;
    btAlignedObjectArray<btVector3> initialOrigins;
    tree.forwardKinematics(initialRotations,initialOrigins);
    tree.updateCollisionObjectWorldTransforms(initialRotations,initialOrigins);
    btVector3 inertia;plateShape.calculateLocalInertia(50,inertia);
    btRigidBody plate(50,nullptr,&plateShape,inertia),floor(0,nullptr,&floorShape);
    pose.setOrigin(btVector3(0,.05,0));plate.setWorldTransform(pose);
    pose.setOrigin(btVector3(0,-.1,0));floor.setWorldTransform(pose);
    plate.setFriction(.8);floor.setFriction(.8);plate.setActivationState(DISABLE_DEACTIVATION);
    world.addRigidBody(&plate,1,3);world.addRigidBody(&floor,1,1);
    btMultiBodyJointLimitConstraint stockLimit(&tree,0,-.1,.1);
    SpeculativeLimit speculativeLimit(&tree,0,-.1,.1);
    btMultiBodyJointLimitConstraint& limit=speculative ? static_cast<btMultiBodyJointLimitConstraint&>(speculativeLimit) : stockLimit;
    // Mechanical stops have no authored actuator force cap. Bullet's default
    // 100 Ns is an unrelated helper default, not the vehicle's travel stop.
    limit.setMaxAppliedImpulse(SIMD_INFINITY);
    world.addMultiBodyConstraint(&limit);
    ImplicitSpring spring(&tree,0);
    const btScalar stiffness=200000,damping=12000,maxForce=saturated ? 1000 : 70000;
    spring.stiffness = stiffness;
    spring.damping = damping;
    spring.maxForce = maxForce;
    if (auditBoundedSpring) {
        spring.restPosition = 0;
    }
    if(springEnabled) world.addMultiBodyConstraint(&spring);
    double peakSpringImpulse=0;
    double saturatedPotentialDeficit=0;
    double boundedSpringDefect = 0;
    double boundedSpringResidual = 0;
    double wheelLoad=0,floorLoad=0,maxPenetration=0,maxTravel=0,maxStepGain=0,maxGlobalGain=0;
    const auto energy=[&]() {
        btVector3 omega[2],velocity[2];tree.compTreeLinkVelocities(omega,velocity);
        double value=0;
        for(int link=-1;link<1;++link) {
            const auto mass=link<0 ? tree.getBaseMass() : tree.getLinkMass(link);
            const auto inertia=link<0 ? tree.getBaseInertia() : tree.getLinkInertia(link);
            value+=.5*mass*velocity[link+1].length2();
            for(int axis=0;axis<3;++axis) value+=.5*inertia[axis]*omega[link+1][axis]*omega[link+1][axis];
            value+=mass*9.81*tree.localPosToWorld(link,btVector3(0,0,0)).y();
        }
        value+=.5*50*plate.getLinearVelocity().length2()+50*9.81*plate.getWorldTransform().getOrigin().y();
        const auto spin=plate.getWorldTransform().getBasis().transpose()*plate.getAngularVelocity();
        for(int axis=0;axis<3;++axis) value+=.5*inertia[axis]*spin[axis]*spin[axis];
        if (springEnabled) {
            value += auditBoundedSpring ? spring.storedEnergy() : .5 * stiffness * tree.getJointPos(0) * tree.getJointPos(0);
        }
        return value;
    };
    double baseline=energy();
    double tangentialImpulse=0,wheelTangentialImpulse=0,injectedEnergy=0;
    const btScalar dt=btScalar(1)/btScalar(hz);
    for(int step=0;step<2*hz;++step) {
        if(wheelFriction && step==hz/2) {
            const double beforeImpulse=energy();
            plate.applyCentralImpulse(btVector3(5,0,3));
            injectedEnergy=energy()-beforeImpulse;baseline+=injectedEnergy;
        }
        if(wheelFriction && step==3*hz/4) {
            const double beforeImpulse=energy();
            btAlignedObjectArray<btScalar> scratchR;
            btAlignedObjectArray<btVector3> scratchV;
            btAlignedObjectArray<btMatrix3x3> scratchM;
            std::vector<btScalar> jacobian(tree.getNumDofs()+6),delta(jacobian.size());
            const btVector3 impulse(5,0,3);
            tree.fillConstraintJacobianMultiDof(0,tree.localPosToWorld(0,btVector3(0,0,0)),btVector3(0,0,0),
                impulse.normalized(),jacobian.data(),scratchR,scratchV,scratchM);
            tree.calcAccelerationDeltasMultiDof(jacobian.data(),delta.data(),scratchR,scratchV);
            tree.applyDeltaVeeMultiDof(delta.data(),impulse.length());
            const double added=energy()-beforeImpulse;injectedEnergy+=added;baseline+=added;
        }
        const auto before=energy();
        const auto qBefore=tree.getJointPos(0);
        const auto vBefore=tree.getJointVel(0);
        const auto baseYBefore = tree.getBasePos().y();
        const auto plateYBefore = plate.getWorldTransform().getOrigin().y();
        spring.force = stiffness * tree.getJointPos(0);
        const auto storedBefore = auditBoundedSpring ? spring.storedEnergy() : 0;
        world.stepSimulation(dt,0,dt);
        if(springEnabled) peakSpringImpulse=std::max(peakSpringImpulse,std::abs(double(spring.getAppliedImpulse(0))));
        if(wheelFriction) for(int m=0;m<dispatcher.getNumManifolds();++m) {
            const auto* manifold=dispatcher.getManifoldByIndexInternal(m);
            for(int p=0;p<manifold->getNumContacts();++p) {
                const auto& point=manifold->getContactPoint(p);
                const double tangent=std::hypot(double(point.m_appliedImpulseLateral1),double(point.m_appliedImpulseLateral2));
                tangentialImpulse+=tangent;
                if(manifold->getBody0()==&wheel || manifold->getBody1()==&wheel) wheelTangentialImpulse+=tangent;
            }
        }
        if (auditBoundedSpring) {
            const auto q = tree.getJointPos(0);
            const auto rate = tree.getJointVel(0);
            const auto applied = spring.getAppliedImpulse(0);
            const auto expected = -dt * std::clamp(stiffness * q + damping * rate, -maxForce, maxForce);
            const auto work = applied * (q - qBefore) / dt;
            boundedSpringResidual = std::max(boundedSpringResidual, btFabs(applied - expected));
            boundedSpringDefect = std::max(boundedSpringDefect, spring.storedEnergy() - storedBefore + work);
        }
        if(springEnabled) {
            const double qAfter=tree.getJointPos(0),vAfter=tree.getJointVel(0);
            const double springWork=double(spring.getAppliedImpulse(0))*(double(vBefore)+vAfter)*.5;
            const double potentialChange=.5*stiffness*(qAfter*qAfter-double(qBefore)*qBefore);
            saturatedPotentialDeficit=std::max(saturatedPotentialDeficit,potentialChange+springWork);
            if (saturated && std::getenv("SPARK_ARTICULATION_SPRING_TRACE")) {
                std::printf("spring_trace step=%d h=%.17g q0=%.17g q1=%.17g v0=%.17g v1=%.17g "
                            "impulse=%.17g energy0=%.17g energy1=%.17g baseY0=%.17g baseY1=%.17g "
                            "baseVy=%.17g plateY0=%.17g plateY1=%.17g plateVy=%.17g\n",
                            step, double(dt), double(qBefore), qAfter, double(vBefore), vAfter,
                            double(spring.getAppliedImpulse(0)), before, energy(),
                            double(baseYBefore), double(tree.getBasePos().y()), double(tree.getBaseVel().y()),
                            double(plateYBefore), double(plate.getWorldTransform().getOrigin().y()),
                            double(plate.getLinearVelocity().y()));
            }
        }
        maxGlobalGain=std::max(maxGlobalGain,energy()-baseline);
        maxTravel=std::max(maxTravel,std::abs(double(tree.getJointPos(0))));
        if (auditBoundedSpring) {
            // The historical fixture measures steady-state penetration and
            // step gain. The bounded spring also audits the entire startup.
            maxStepGain = std::max(maxStepGain, energy() - before);
            const auto wheelBottom = tree.localPosToWorld(0, btVector3(0, -.2, 0)).y();
            const auto plateCenter = plate.getWorldTransform().getOrigin().y();
            maxPenetration = std::max({maxPenetration, plateCenter + .05 - wheelBottom, .05 - plateCenter});
        }
        if(step<hz) continue;
        maxStepGain=std::max(maxStepGain,energy()-before);
        for(int m=0;m<dispatcher.getNumManifolds();++m) {
            const auto* manifold=dispatcher.getManifoldByIndexInternal(m);
            for(int p=0;p<manifold->getNumContacts();++p) {
                const auto& point=manifold->getContactPoint(p);
                maxPenetration=std::max(maxPenetration,-double(point.getDistance()));
                const auto impulse=double(point.getAppliedImpulse());
                if(manifold->getBody0()==&wheel || manifold->getBody1()==&wheel) wheelLoad+=impulse;
                if(manifold->getBody0()==&floor || manifold->getBody1()==&floor) floorLoad+=impulse;
            }
        }
    }
    std::printf("multibody_contact hz=%d wheelLoadNs=%.12g floorLoadNs=%.12g penetrationM=%.12g travelM=%.12g finalQ=%.12g baseY=%.12g\n",
        hz,wheelLoad,floorLoad,maxPenetration,maxTravel,double(tree.getJointPos(0)),double(tree.getBasePos().y()));
    std::printf("multibody_common_normals enabled=%d attempts=%zu successes=%zu\n",coupled,solver.attempts,solver.successes);
    std::printf("multibody_degenerate_solve activeSet=%zu enumeration=%zu\n",solver.activeSetSuccesses,solver.enumerationSuccesses);
    std::printf("multibody_loaded_energy hz=%d maxStepGainJ=%.12g globalGainJ=%.12g\n",hz,maxStepGain,maxGlobalGain);
    std::printf("multibody_spring enabled=%d saturated=%d peakImpulseNs=%.12g boundNs=%.12g\n",springEnabled,saturated,peakSpringImpulse,double(maxForce*dt));
    std::printf("multibody_spring_work maxPotentialPlusWorkJ=%.12g\n",saturatedPotentialDeficit);
    if (auditBoundedSpring) {
        std::printf("bounded_spring forceResidualNs=%.12g workDefectJ=%.12g\n",
                    boundedSpringResidual, boundedSpringDefect);
        require(boundedSpringResidual <= 1e-9, "Spring impulse disagrees with the bounded constitutive law");
        require(boundedSpringDefect <= 1e-6, "Bounded spring injects energy");
    }
    std::printf("multibody_wheel_friction enabled=%d endWorkJ=%.12g diskFailures=%zu\n",wheelFriction,solver.lastFrictionEndWork,solver.diskFailures);
    std::printf("multibody_installed_residual maxMps=%.12g\n",solver.maxInstalledResidual);
    std::printf("multibody_cone accepted=%zu attempts=%zu reused=%zu\n",solver.coneSuccesses,solver.coneAttempts,solver.candidateReuses);
    if(wheelFriction) std::printf("multibody_friction_response tangentialImpulseNs=%.12g wheelTangentialImpulseNs=%.12g injectedEnergyJ=%.12g\n",tangentialImpulse,wheelTangentialImpulse,injectedEnergy);
    require(std::abs(wheelLoad-1100*9.81)<1100*9.81*.01,"mixed wheel contact does not carry the floating tree load");
    require(std::abs(floorLoad-1150*9.81)<1150*9.81*.01,"ordinary material body does not transmit the complete load");
    require(maxPenetration<.005,"mixed loaded contact exceeds original penetration gate");
    if(!springEnabled || saturated) require(std::abs(tree.getJointPos(0)-.1)<.005,"joint limit fails to carry base weight");
    else require(std::abs(tree.getJointPos(0)-1000*9.81/stiffness)<.005,"implicit multibody spring does not carry authored static load");
    if(springEnabled) {
        require(peakSpringImpulse<=double(maxForce*dt)+1e-9,"spring actuator exceeds authored impulse bound");
        if(saturated) require(std::abs(peakSpringImpulse-double(maxForce*dt))<1e-8,"limited spring never reaches the requested saturation");
    }
    require(maxTravel<.105,"predictive joint limit crosses the authored boundary by more than5mm");
    require(maxStepGain<=1 && maxGlobalGain<=1,"loaded multibody violates original1J energy gates");
    if(wheelFriction) require(solver.successes==solver.attempts && solver.diskFailures==0,"mixed multibody friction candidate rejected physical iterations");
    if(wheelFriction) require(tangentialImpulse>1e-4 && injectedEnergy>0,"mixed friction fixture never exercises tangential reaction");
    if(wheelFriction) require(wheelTangentialImpulse>1e-4,"multibody wheel never receives the tangential reaction");
    if(wheelFriction) require(solver.checkedDisks>0 && solver.invalidDiskPairs==0,"mixed friction must pair both rows of the same contact");
    if(wheelFriction && std::getenv("SPARK_ARTICULATION_FORCE_CONE"))
        require(solver.coneSuccesses>0 && solver.coneAttempts==solver.coneSuccesses,"forced cone fixture must actually install accepted cone impulses");
    if(wheelFriction) require(!(world.getSolverInfo().m_solverMode & SOLVER_USE_2_FRICTION_DIRECTIONS),"common solver must preserve caller-owned solver mode");
    if(wheelFriction) std::printf("multibody_friction_pairs checked=%zu invalid=%zu callerSingleDirection=1\n",solver.checkedDisks,solver.invalidDiskPairs);
    if(wheelFriction) require(solver.maxInstalledResidual<=1e-8,"installed mixed friction response exceeds original velocity residual gate");
    if(springEnabled) world.removeMultiBodyConstraint(&spring);
    world.removeMultiBodyConstraint(&limit);world.removeRigidBody(&floor);world.removeRigidBody(&plate);
    world.removeCollisionObject(&wheel);world.removeCollisionObject(&base);world.removeMultiBody(&tree);
    require(world.getNumMultiBodyConstraints()==0 && world.getNumCollisionObjects()==0,"loaded multibody teardown leaves objects");
}

int main(int argc,char** argv) {
    try {
        if (argc > 1 && std::string(argv[1]) == "cone") {
            CoupledNormals solver;
            require(solver.coneCandidateRegression(), "candidate cone sticking/sliding regression fails");
            projectedContactAfterRejectedValidation();
            return 0;
        }
        if(argc>2 && std::string(argv[1])=="replay-distribution") {CoupledNormals solver;require(solver.replayDistribution(argv[2],argc>3),"recorded distribution fails");return 0;}
        if(argc>1 && std::string(argv[1])=="dependent") {CoupledNormals solver;require(solver.dependentBoundedRows(),"dependent bounded contact rows fail");return 0;}
        if(argc>1 && std::string(argv[1])=="distribution") {CoupledNormals solver;require(solver.dependentFrictionDistribution(),"dependent friction distribution fails");return 0;}
        if(argc>1 && std::string(argv[1])=="inconsistent") {CoupledNormals solver;require(solver.inconsistentFrictionDistribution(),"inconsistent duplicate contact distribution fails");return 0;}
        if (argc > 1 && std::string(argv[1]) == "incomplete-sticking-pivots") {
            CoupledNormals solver;
            require(solver.stickingDistributionWithIncompletePivots(),
                    "incomplete sticking pivots must preserve the full friction distribution");
            return 0;
        }
        if(argc>1 && std::string(argv[1])=="friction") {
            loadedContactAndLimit(argc>2 ? std::stoi(argv[2]) : 60,true,true,true,false,true);return 0;
        }
        if(argc>2 && std::string(argv[1])=="replay") {CoupledNormals solver;require(solver.replay(argv[2]),"recorded contact matrix fails complementarity");return 0;}
        if(argc>1 && std::string(argv[1])=="full") {fullTree(argc>2 ? std::stoi(argv[2]) : 60,argc>3,argc>4 ? std::stoi(argv[4]) : 0);return 0;}
        if(argc>1 && std::string(argv[1])=="spring") {
            const int hz=argc>2 ? std::stoi(argv[2]) : 60;
            loadedContactAndLimit(hz,true,true,true,argc>3);
            return 0;
        }
        if (argc > 1 && std::string(argv[1]) == "bounded-spring") {
            loadedContactAndLimit(60, true, true, true, true, false, true);
            return 0;
        }
        sharedTreeResponse();
        jacobianAndVirtualWork();
        gravity(60);
        mixedWorld(60);
        loadedContactAndLimit(60,argc>1,argc>2);
        if(argc>3) {
            loadedContactAndLimit(60,true,true,true,false);
            loadedContactAndLimit(60,true,true,true,true);
        }
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
