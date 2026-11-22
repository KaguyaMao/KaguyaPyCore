// Isolated JNI mixed-world adapter. Excluded from production resources.
#include "jmePhysicsSpace.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "coupled_normals.h"
#include "speculative_limit.h"
#include "implicit_spring.h"
#include <jni.h>
#include <memory>
#include <unordered_map>
#include <limits>

namespace {
struct Session {
    jlong handle;
    btMultiBodyDynamicsWorld* world;
    btConstraintSolver* original;
    CoupledNormals solver;
    btMultiBody* tree;
    std::unique_ptr<SpeculativeLimit> limit;
    std::unique_ptr<ImplicitSpring> spring;
};
std::unordered_map<btMultiBodyDynamicsWorld*,std::unique_ptr<Session>> sessions;
jlong nextHandle=1;
void invalid(JNIEnv* env,const char* message) {env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"),message);}
Session* liveSession(JNIEnv* env,jlong id) {
    for(const auto& entry:sessions) if(entry.second->handle==id) return entry.second.get();
    invalid(env,"Live admitted mixed-world session required");return nullptr;
}
double mechanicalEnergy(const Session& session) {
    const auto& tree=*session.tree;
    btVector3 omega[2],velocity[2];tree.compTreeLinkVelocities(omega,velocity);
    const auto gravity=session.world->getGravity();
    double value=0;
    for(int link=-1;link<1;++link) {
        const auto mass=link<0 ? tree.getBaseMass() : tree.getLinkMass(link);
        const auto inertia=link<0 ? tree.getBaseInertia() : tree.getLinkInertia(link);
        value+=.5*mass*velocity[link+1].length2()-mass*gravity.dot(tree.localPosToWorld(link,btVector3(0,0,0)));
        for(int axis=0;axis<3;++axis) value+=.5*inertia[axis]*omega[link+1][axis]*omega[link+1][axis];
    }
    value+=.5*200000*tree.getJointPos(0)*tree.getJointPos(0);
    for(int i=0;i<session.world->getNumCollisionObjects();++i) {
        const auto* body=btRigidBody::upcast(session.world->getCollisionObjectArray()[i]);
        if(!body || body->getInvMass()==0) continue;
        const double mass=1/double(body->getInvMass());
        value+=.5*mass*body->getLinearVelocity().length2()-mass*gravity.dot(body->getWorldTransform().getOrigin());
        const auto spin=body->getWorldTransform().getBasis().transpose()*body->getAngularVelocity();
        for(int axis=0;axis<3;++axis) if(body->getInvInertiaDiagLocal()[axis]>0)
            value+=.5*spin[axis]*spin[axis]/body->getInvInertiaDiagLocal()[axis];
    }
    return value;
}
}

extern "C" JNIEXPORT jlong JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MixedWorldPrecisionTest_attach(
    JNIEnv* env,jclass,jlong worldId,jlong treeId,jboolean friction) {
    if(!worldId || !treeId || sizeof(btScalar)!=8) {invalid(env,"Live double world/tree required");return 0;}
    auto* base=reinterpret_cast<jmePhysicsSpace*>(worldId)->getDynamicsWorld();
    auto* world=dynamic_cast<btMultiBodyDynamicsWorld*>(base);
    if(!world || sessions.count(world)) {invalid(env,"Unowned multibody world required");return 0;}
    auto* tree=reinterpret_cast<btMultiBody*>(treeId);
    bool present=false;
    for(int i=0;i<world->getNumMultibodies();++i) if(world->getMultiBody(i)==tree) present=true;
    if(!present || tree->getNumLinks()!=1) {invalid(env,"Admitted single-slider tree required");return 0;}
    if(nextHandle==std::numeric_limits<jlong>::max()) {invalid(env,"Mixed-world session handles exhausted");return 0;}
    auto session=std::make_unique<Session>();session->handle=nextHandle++;session->world=world;session->tree=tree;
    session->original=world->getConstraintSolver();session->solver.enabled=true;
    session->solver.stickingFriction=friction;
    session->limit=std::make_unique<SpeculativeLimit>(tree,0,-.1,.1);
    session->spring=std::make_unique<ImplicitSpring>(tree,0);
    tree->setLinearDamping(0);tree->setAngularDamping(0);
    btAlignedObjectArray<btQuaternion> rotations;btAlignedObjectArray<btVector3> origins;
    tree->forwardKinematics(rotations,origins);tree->updateCollisionObjectWorldTransforms(rotations,origins);
    world->updateAabbs();
    auto* result=session.get();sessions.emplace(world,std::move(session));
    world->setMultiBodyConstraintSolver(&result->solver);
    world->addMultiBodyConstraint(result->limit.get());world->addMultiBodyConstraint(result->spring.get());
    return result->handle;
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MixedWorldPrecisionTest_prepare(JNIEnv* env,jclass,jlong id) {
    auto* live=liveSession(env,id);if(!live) return;
    auto& session=*live;
    session.spring->force=200000*session.tree->getJointPos(0);
    session.spring->stiffness=200000;session.spring->damping=12000;session.spring->maxForce=70000;
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MixedWorldPrecisionTest_state(JNIEnv* env,jclass,jlong id) {
    auto* live=liveSession(env,id);if(!live) return nullptr;
    const auto& s=*live;
    const auto& p=s.tree->getBasePos();const auto& v=s.tree->getBaseVel();
    const jdouble values[]{p.x(),p.y(),p.z(),v.x(),v.y(),v.z(),s.tree->getJointPos(0),s.tree->getJointVel(0),
        s.tree->getBaseMass(),s.tree->getLinkMass(0),s.spring->getAppliedImpulse(0),
        double(s.solver.attempts),double(s.solver.successes),double(s.solver.enumerationSuccesses),
        s.solver.maxInstalledResidual,double(s.solver.diskFailures),double(s.solver.checkedDisks),double(s.solver.invalidDiskPairs),
        s.solver.maxFrictionLawResidual,double(s.solver.frictionLawRejections),double(s.solver.algebraRejections),
        double(s.solver.coneAttempts),double(s.solver.coneSuccesses)};
    auto result=env->NewDoubleArray(23);
    if(result) env->SetDoubleArrayRegion(result,0,23,values);
    return result;
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MixedWorldPrecisionTest_impulse(JNIEnv* env,jclass,jlong id) {
    auto* live=liveSession(env,id);if(!live) return;
    auto& tree=*live->tree;
    btAlignedObjectArray<btScalar> scratchR;
    btAlignedObjectArray<btVector3> scratchV;
    btAlignedObjectArray<btMatrix3x3> scratchM;
    std::vector<btScalar> jacobian(tree.getNumDofs()+6),delta(jacobian.size());
    const btVector3 impulse(5,0,3);
    tree.fillConstraintJacobianMultiDof(0,tree.localPosToWorld(0,btVector3(0,0,0)),btVector3(0,0,0),
        impulse.normalized(),jacobian.data(),scratchR,scratchV,scratchM);
    tree.calcAccelerationDeltasMultiDof(jacobian.data(),delta.data(),scratchR,scratchV);
    tree.applyDeltaVeeMultiDof(delta.data(),impulse.length());
}

extern "C" JNIEXPORT jdouble JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MixedWorldPrecisionTest_energy(JNIEnv* env,jclass,jlong id) {
    auto* live=liveSession(env,id);if(!live) return 0;
    return mechanicalEnergy(*live);
}

extern "C" JNIEXPORT jdouble JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MixedWorldPrecisionTest_tangent(JNIEnv* env,jclass,jlong pointId) {
    if(!pointId) {invalid(env,"Live manifold point required");return 0;}
    const auto& point=*reinterpret_cast<btManifoldPoint*>(pointId);
    return std::hypot(double(point.m_appliedImpulseLateral1),double(point.m_appliedImpulseLateral2));
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MixedWorldPrecisionTest_detach(JNIEnv* env,jclass,jlong id) {
    auto* live=liveSession(env,id);if(!live) return;
    auto& s=*live;
    auto* world=s.world;
    if(world->getConstraintSolver()!=&s.solver) {invalid(env,"World solver changed during experiment");return;}
    world->removeMultiBodyConstraint(s.spring.get());world->removeMultiBodyConstraint(s.limit.get());
    world->setMultiBodyConstraintSolver(static_cast<btMultiBodyConstraintSolver*>(s.original));sessions.erase(world);
}
