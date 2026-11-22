// Structure-scale generic fixture: 12 sliders, 4 fixed wheels, 24 ordinary
// material plates. Does not replace the vehicle's deforming-belt fixture.
#pragma once
#include <algorithm>
#include <memory>
#include <chrono>
#include <array>
#include <numeric>
#include <vector>
#include "predictive_world.h"

static void fullTree(int hz,bool predictive=false,int limitSteps=0) {
    const auto started=std::chrono::steady_clock::now();
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);btDbvtBroadphase broadphase;
    CoupledNormals solver;solver.enabled=true;
    PredictiveWorld world(&dispatcher,&broadphase,&solver,&config);world.predictive=predictive;
    world.setGravity(btVector3(0,-9.81,0));world.getSolverInfo().m_numIterations=20;
    world.getSolverInfo().m_solverMode &= ~SOLVER_RANDMIZE_ORDER;
    btMultiBody tree(16,38824,btVector3(170000,210000,90000),false,false);
    for(int i=0;i<16;++i) {
        const auto x=i<8 ? -1.8 : 1.8;
        const int station=i%8;
        const btVector3 pivot(x,-.65,(station-3.5)*1.05);
        if(station>0 && station<7)
            tree.setupPrismatic(i,300,btVector3(30,35,30),-1,btQuaternion(0,0,0,1),btVector3(0,1,0),pivot,btVector3(0,0,0),true);
        else tree.setupFixed(i,300,btVector3(30,35,30),-1,btQuaternion(0,0,0,1),pivot,btVector3(0,0,0),true);
    }
    tree.finalizeMultiDof();tree.setLinearDamping(0);tree.setAngularDamping(0);
    btTransform pose=btTransform::getIdentity();pose.setOrigin(btVector3(0,.95,0));tree.setBaseWorldTransform(pose);
    btBoxShape baseShape(btVector3(1.2,.2,3)),wheelShape(btVector3(.25,.2,.25)),plateShape(btVector3(.35,.05,.24)),floorShape(btVector3(5,.1,6));
    std::vector<std::unique_ptr<btMultiBodyLinkCollider>> colliders;
    auto base=std::make_unique<btMultiBodyLinkCollider>(&tree,-1);base->setCollisionShape(&baseShape);tree.setBaseCollider(base.get());
    world.addMultiBody(&tree);world.addCollisionObject(base.get(),2,0);
    std::vector<std::unique_ptr<SpeculativeLimit>> limits;
    std::vector<std::unique_ptr<ImplicitSpring>> springs;
    std::vector<std::unique_ptr<btRigidBody>> plates;
    std::vector<int> suspended;
    btVector3 plateInertia;plateShape.calculateLocalInertia(474,plateInertia);
    for(int i=0;i<16;++i) {
        auto collider=std::make_unique<btMultiBodyLinkCollider>(&tree,i);
        collider->setCollisionShape(&wheelShape);collider->setFriction(0);
        tree.getLink(i).m_collider=collider.get();
        const bool slider=i%8>0 && i%8<7;
        world.addCollisionObject(collider.get(),2,slider ? 1 : 0);
        colliders.push_back(std::move(collider));
        if(!slider) continue;
        suspended.push_back(i);
        limits.push_back(std::make_unique<SpeculativeLimit>(&tree,i,-.24,.18));
        springs.push_back(std::make_unique<ImplicitSpring>(&tree,i));
        world.addMultiBodyConstraint(limits.back().get());world.addMultiBodyConstraint(springs.back().get());
        for(int half=0;half<2;++half) {
            auto plate=std::make_unique<btRigidBody>(474,nullptr,&plateShape,plateInertia);
            pose.setOrigin(btVector3(i<8 ? -1.8 : 1.8,.05,(i%8-3.5)*1.05+(half ? .24 : -.24)));
            plate->setWorldTransform(pose);plate->setActivationState(DISABLE_DEACTIVATION);plate->setFriction(.8);
            world.addRigidBody(plate.get(),1,3);plates.push_back(std::move(plate));
        }
    }
    btAlignedObjectArray<btQuaternion> rotations;btAlignedObjectArray<btVector3> origins;
    tree.forwardKinematics(rotations,origins);tree.updateCollisionObjectWorldTransforms(rotations,origins);world.updateAabbs();
    btRigidBody floor(0,nullptr,&floorShape);pose.setOrigin(btVector3(0,-.1,0));floor.setWorldTransform(pose);floor.setFriction(.8);
    world.addRigidBody(&floor,1,1);
    const btScalar dt=btScalar(1)/btScalar(hz);
    std::vector<double> stepMilliseconds;
    stepMilliseconds.reserve(2 * hz + hz / 4);
    const auto advance = [&]() {
        const auto before = std::chrono::steady_clock::now();
        world.stepSimulation(dt, 0, dt);
        stepMilliseconds.push_back(std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - before).count());
    };
    auto components=[&]() {
        btVector3 omega[17],velocity[17];tree.compTreeLinkVelocities(omega,velocity);
        std::array<double,3> value{};
        for(int link=-1;link<16;++link) {
            const auto mass=link<0 ? tree.getBaseMass() : tree.getLinkMass(link);
            const auto inertia=link<0 ? tree.getBaseInertia() : tree.getLinkInertia(link);
            value[0]+=.5*mass*velocity[link+1].length2();value[1]+=mass*9.81*tree.localPosToWorld(link,btVector3(0,0,0)).y();
            for(int axis=0;axis<3;++axis) value[0]+=.5*inertia[axis]*omega[link+1][axis]*omega[link+1][axis];
        }
        for(int link:suspended) value[2]+=.5*400000*tree.getJointPos(link)*tree.getJointPos(link);
        for(const auto& plate:plates) {
            value[0]+=.5*474*plate->getLinearVelocity().length2();value[1]+=474*9.81*plate->getWorldTransform().getOrigin().y();
            const auto spin=plate->getWorldTransform().getBasis().transpose()*plate->getAngularVelocity();
            for(int axis=0;axis<3;++axis) value[0]+=.5*plateInertia[axis]*spin[axis]*spin[axis];
        }
        return value;
    };
    auto energy=[&]() {const auto c=components();return c[0]+c[1]+c[2];};
    world.energyProbe=components;
    const auto baseline=energy();
    double maxPenetration=0,maxStepGain=0,maxGlobalGain=0,maxSpringImpulse=0;std::vector<double> loads(16,0);
    for(int step=0;step<2*hz;++step) {
        for(size_t s=0;s<springs.size();++s) {
            auto& spring=*springs[s];spring.force=400000*tree.getJointPos(suspended[s]);
            spring.stiffness=400000;spring.damping=25000;spring.maxForce=70000;
        }
        const auto before=energy();
        advance();
        if(solver.stickingFriction && (step<2 || step%10==0 || limitSteps))
            std::fprintf(stderr,"full_tree_sticking_progress step=%d accepted=%zu/%zu diskFailures=%zu distributed=%zu reused=%zu seconds=%.3f solveSeconds=%.3f distributionSeconds=%.3f\n",step,solver.successes,solver.attempts,solver.diskFailures,solver.distributionSuccesses,solver.candidateReuses,std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count(),solver.candidateSeconds,solver.distributionSeconds);
        if(std::getenv("SPARK_ARTICULATION_FIRST_REJECTION") && solver.successes!=solver.attempts) limitSteps=step+1;
        if(limitSteps && step+1==limitSteps) {
            std::fprintf(stderr,"full_tree_short_complete steps=%d accepted=%zu/%zu solveSeconds=%.3f distributionSeconds=%.3f separatingResolves=%zu\n",limitSteps,solver.successes,solver.attempts,solver.candidateSeconds,solver.distributionSeconds,solver.separatingResolves);
            std::fprintf(stderr,"full_tree_active_sets passes=%zu maxPasses=%zu\n",solver.feasiblePasses,solver.maxFeasiblePasses);
            std::fprintf(stderr,"full_tree_disk_pairs checked=%zu invalid=%zu\n",solver.checkedDisks,solver.invalidDiskPairs);
            std::fprintf(stderr,"full_tree_candidates algebraRejected=%zu recovered=%zu frictionRejected=%zu cone=%zu/%zu\n",
                solver.algebraRejections,solver.algebraRecoveries,solver.frictionLawRejections,solver.coneSuccesses,solver.coneAttempts);
            world.energyProbe={};
            for(auto& spring:springs) world.removeMultiBodyConstraint(spring.get());
            for(auto& limit:limits) world.removeMultiBodyConstraint(limit.get());
            for(auto& plate:plates) world.removeRigidBody(plate.get());
            world.removeRigidBody(&floor);
            for(auto& collider:colliders) world.removeCollisionObject(collider.get());
            world.removeCollisionObject(base.get());world.removeMultiBody(&tree);
            std::printf("full_tree_basis_cache factors=%zu rangeDirections=%zu\n",
                        solver.activeFactorizations, solver.cachedRangeDirections);
            require(solver.successes==solver.attempts,"short diagnostic contact block rejected; not full acceptance");return;
        }
        maxGlobalGain=std::max(maxGlobalGain,energy()-baseline);
        for(const auto& spring:springs) maxSpringImpulse=std::max(maxSpringImpulse,std::abs(double(spring->getAppliedImpulse(0))));
        if(step<hz) continue;
        maxStepGain=std::max(maxStepGain,energy()-before);
        for(int m=0;m<dispatcher.getNumManifolds();++m) {
            const auto* manifold=dispatcher.getManifoldByIndexInternal(m);
            for(int p=0;p<manifold->getNumContacts();++p) {
                const auto& point=manifold->getContactPoint(p);
                maxPenetration=std::max(maxPenetration,-double(point.getDistance()));
                for(int i:suspended) if(manifold->getBody0()==colliders[i].get() || manifold->getBody1()==colliders[i].get()) loads[i]+=point.getAppliedImpulse();
            }
        }
    }
    double totalLoad=0;int loaded=0;for(int i:suspended) {totalLoad+=loads[i];if(loads[i]>0) ++loaded;}
    std::printf("full_tree hz=%d dofs=%d plates=%zu massKg=55000 loaded=%d wheelLoadNs=%.12g penetrationM=%.12g accepted=%zu/%zu active=%zu enumeration=%zu\n",
        hz,tree.getNumDofs()+6,plates.size(),loaded,totalLoad,maxPenetration,solver.successes,solver.attempts,solver.activeSetSuccesses,solver.enumerationSuccesses);
    std::printf("full_tree_energy hz=%d maxStepGainJ=%.12g globalGainJ=%.12g maxSpringImpulseNs=%.12g\n",hz,maxStepGain,maxGlobalGain,maxSpringImpulse);
    std::printf("full_tree_feasible successes=%zu\n",solver.feasibleSetSuccesses);
    require(loaded==12,"all twelve independent sliders must carry real material contact load");
    require(std::abs(totalLoad-(55000-11376)*9.81)<(55000-11376)*9.81*.02,"full tree load does not match authored fixture mass");
    require(maxPenetration<.005,"structure-scale contact exceeds5mm penetration gate");
    require(solver.enumerationSuccesses==0,"structure-scale contact cannot rely on exhaustive enumeration");
    require(maxStepGain<=1 && maxGlobalGain<=1,"structure-scale energy exceeds original1J gates");
    require(maxSpringImpulse<=70000*double(dt)+1e-9,"structure-scale spring exceeds authored force bound");
    std::vector<btScalar> beforePulse(12);
    for(size_t i=0;i<suspended.size();++i) beforePulse[i]=tree.getJointPos(suspended[i]);
    btAlignedObjectArray<btScalar> scratchR;btAlignedObjectArray<btVector3> scratchV;btAlignedObjectArray<btMatrix3x3> scratchM;
    std::vector<btScalar> jacobian(tree.getNumDofs()+6),delta(jacobian.size());
    tree.fillConstraintJacobianMultiDof(suspended[2],tree.localPosToWorld(suspended[2],btVector3(0,0,0)),
        btVector3(0,0,0),btVector3(0,1,0),jacobian.data(),scratchR,scratchV,scratchM);
    tree.calcAccelerationDeltasMultiDof(jacobian.data(),delta.data(),scratchR,scratchV);
    // Exceed one 60 Hz support impulse so the wheel can actually unload;
    // use the identical physical impulse at both cadences.
    tree.applyDeltaVeeMultiDof(delta.data(),1500);
    const auto pulseBaseline=energy();double independent=0,pulseGain=0;
    for(int step=0;step<hz/4;++step) {
        for(size_t s=0;s<springs.size();++s) {
            springs[s]->force=400000*tree.getJointPos(suspended[s]);
        }
        const auto before=energy();
        const auto beforeComponents=components();
        std::vector<double> qBefore(12);
        for(size_t i=0;i<springs.size();++i) qBefore[i]=tree.getJointPos(suspended[i]);
        advance();
        if(energy()-before>1) {
            double springEndWork=0,potentialChange=0,integrationError=0;
            for(size_t i=0;i<springs.size();++i) {
                const double q=tree.getJointPos(suspended[i]),v=tree.getJointVel(suspended[i]);
                springEndWork+=springs[i]->getAppliedImpulse(0)*v;
                potentialChange+=.5*400000*(q*q-qBefore[i]*qBefore[i]);
                integrationError=std::max(integrationError,std::abs(q-qBefore[i]-double(dt)*v));
            }
            double penetration=0;
            for(int m=0;m<dispatcher.getNumManifolds();++m) {
                const auto* manifold=dispatcher.getManifoldByIndexInternal(m);
                for(int p=0;p<manifold->getNumContacts();++p) penetration=std::max(penetration,-double(manifold->getContactPoint(p).getDistance()));
            }
            std::printf("full_tree_pulse_gain hz=%d step=%d gainJ=%.12g springEndWorkJ=%.12g springPotentialChangeJ=%.12g integrationErrorM=%.12g penetrationM=%.12g\n",
                hz,step,energy()-before,springEndWork,potentialChange,integrationError,penetration);
            const auto after=components();
            std::printf("full_tree_pulse_components kineticJ=%.12g gravityJ=%.12g springJ=%.12g\n",after[0]-beforeComponents[0],after[1]-beforeComponents[1],after[2]-beforeComponents[2]);
            std::printf("full_tree_pulse_contact endWorkJ=%.12g targetWorkJ=%.12g otherWorkJ=%.12g\n",solver.lastContactEndWork,solver.lastContactTargetWork,solver.lastOtherEndWork);
            std::printf("full_tree_pulse_friction endWorkJ=%.12g\n",solver.lastFrictionEndWork);
            for(const auto& phase:{world.beforeSolve,world.afterExternal,world.afterSolve,world.beforeIntegration,world.afterIntegration})
                std::printf("full_tree_pulse_phase kineticJ=%.12g gravityJ=%.12g springJ=%.12g\n",phase[0],phase[1],phase[2]);
            std::printf("full_tree_pulse_vel baseY=%.12g joint=[",double(tree.getBaseVel().y()));
            for(int i:suspended) std::printf(" %.12g",double(tree.getJointVel(i)));
            std::printf("] plateY=[");for(const auto& plate:plates) std::printf(" %.12g",double(plate->getLinearVelocity().y()));std::printf("]\n");
        }
        pulseGain=std::max({pulseGain,energy()-before,energy()-pulseBaseline});
        independent=std::max(independent,std::abs(double((tree.getJointPos(suspended[2])-beforePulse[2])-(tree.getJointPos(suspended[3])-beforePulse[3]))));
    }
    double fixedError=0;
    for(int link:{0,7,8,15}) {
        const auto actual=tree.worldPosToLocal(-1,tree.localPosToWorld(link,btVector3(0,0,0)));
        const btVector3 expected(link<8 ? -1.8 : 1.8,-.65,(link%8-3.5)*1.05);
        fixedError=std::max(fixedError,double(actual.distance(expected)));
    }
    std::printf("full_tree_response hz=%d independentM=%.12g fixedErrorM=%.12g pulseGainJ=%.12g\n",hz,independent,fixedError,pulseGain);
    std::printf("full_tree_completion hz=%d accepted=%zu/%zu elapsedSeconds=%.6f\n",hz,solver.successes,solver.attempts,
        std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count());
    std::sort(stepMilliseconds.begin(), stepMilliseconds.end());
    const size_t stepCount = stepMilliseconds.size();
    const double mean = std::accumulate(stepMilliseconds.begin(), stepMilliseconds.end(), 0.0) / stepCount;
    const size_t p95 = (95 * stepCount + 99) / 100 - 1;
    const double budgetMilliseconds = 1000.0 / hz;
    const auto firstOverBudget = std::upper_bound(stepMilliseconds.begin(), stepMilliseconds.end(), budgetMilliseconds);
    const size_t overBudget = stepMilliseconds.end() - firstOverBudget;
    std::printf("full_tree_step_budget total=%zu over=%zu budgetMs=%.9f\n",
                stepCount, overBudget, budgetMilliseconds);
    std::printf("full_tree_step_wall count=%zu meanMs=%.6f p95Ms=%.6f maxMs=%.6f cachedNullDirections=%zu\n",
        stepCount, mean, stepMilliseconds[p95], stepMilliseconds.back(), solver.cachedNullDirections);
    std::printf("full_tree_basis_cache factors=%zu rangeDirections=%zu\n",
                solver.activeFactorizations, solver.cachedRangeDirections);
    std::printf("full_tree_predictive enabled=%d points=%zu sticking=%d diskFailures=%zu\n",predictive,world.predictedPoints,solver.stickingFriction,solver.diskFailures);
    std::printf("full_tree_installed_residual maxMps=%.12g\n",solver.maxInstalledResidual);
    std::printf("full_tree_dantzig candidates=%zu attempts=%zu\n",solver.dantzigCandidates,solver.dantzigAttempts);
    std::printf("full_tree_cone accepted=%zu attempts=%zu maxImpulseNs=%.12g\n",solver.coneSuccesses,solver.coneAttempts,solver.maxConeImpulse);
    std::printf("full_tree_friction_law trialRejections=%zu algebraRecoveries=%zu acceptedResidualMps=%.12g\n",solver.frictionLawRejections,solver.algebraRecoveries,solver.maxFrictionLawResidual);
    std::printf("full_tree_algebra trialRejections=%zu\n",solver.algebraRejections);
    std::printf("full_tree_disk_pairs checked=%zu invalid=%zu\n",solver.checkedDisks,solver.invalidDiskPairs);
    require(independent>1e-5,"structure-scale suspension fails independent impulse response");
    require(fixedError<1e-9,"fixed guide/drive wheel translates relative to base");
    require(pulseGain<=1,"structure-scale pulse violates original1J energy gate");
    require(solver.successes==solver.attempts,"structure-scale common solve rejected one or more physical iterations");
    require(solver.maxInstalledResidual<=1e-8,"installed impulse response exceeds original velocity residual gate");
    if(solver.stickingFriction) require(solver.checkedDisks>0 && solver.invalidDiskPairs==0,"friction disks must cover exactly two rows of their own contact");
    for(auto& spring:springs) world.removeMultiBodyConstraint(spring.get());
    world.energyProbe={};
    for(auto& limit:limits) world.removeMultiBodyConstraint(limit.get());
    for(auto& plate:plates) world.removeRigidBody(plate.get());
    world.removeRigidBody(&floor);
    for(auto& collider:colliders) world.removeCollisionObject(collider.get());
    world.removeCollisionObject(base.get());world.removeMultiBody(&tree);
    require(world.getNumMultiBodyConstraints()==0 && world.getNumCollisionObjects()==0,"full tree teardown leaves native objects");
}
