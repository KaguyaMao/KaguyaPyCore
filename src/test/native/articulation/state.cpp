#include "btBulletDynamicsCommon.h"
#include <jni.h>

// Read actual state through the extension's compiled ABI. No projections,
// integration substitutes, or changes to the solved world.
extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_ActualStatePrecisionTest_state(
    JNIEnv* env,jclass,jlong id) {
    if (!id || sizeof(btScalar)!=sizeof(jdouble)) {
        env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"),"Live double-precision body required");
        return nullptr;
    }
    const auto& body = *reinterpret_cast<const btRigidBody*>(id);
    const auto& v = body.getLinearVelocity(); const auto& w = body.getAngularVelocity();
    const auto& p = body.getWorldTransform().getOrigin(); const auto& i = body.getInvInertiaDiagLocal();
    const jdouble values[]{v.x(),v.y(),v.z(),w.x(),w.y(),w.z(),p.x(),p.y(),p.z(),
        body.getInvMass(),i.x(),i.y(),i.z()};
    auto result = env->NewDoubleArray(13);
    if (result) env->SetDoubleArrayRegion(result,0,13,values);
    return result;
}
