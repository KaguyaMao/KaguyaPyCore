// Runtime ABI probe against the same pinned Bullet headers used by the rows.
#include "btBulletDynamicsCommon.h"
#include <jni.h>

extern "C" JNIEXPORT jfloatArray JNICALL
Java_cn_solarmoon_spark_1core_physics_constraint_NativeConstraintRows_inspectBody(
    JNIEnv* env,jclass,jlong id) {
    if (!id) {
        env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"),"Body required"); return nullptr;
    }
    const auto& body = *reinterpret_cast<btRigidBody*>(id);
    const auto& transform = body.getWorldTransform();
    const auto q = transform.getRotation(); const auto p = transform.getOrigin();
    const auto inertia = body.getInvInertiaDiagLocal();
    const jfloat values[]{p.x(),p.y(),p.z(),q.x(),q.y(),q.z(),q.w(),body.getInvMass(),inertia.x(),inertia.y(),inertia.z()};
    auto result = env->NewFloatArray(11);
    if (result) env->SetFloatArrayRegion(result,0,11,values);
    return result;
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_constraint_NativeConstraintRows_inspectBodyState(
    JNIEnv* env,jclass,jlong id) {
    if (!id) {
        env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"),"Body required"); return nullptr;
    }
    const auto& body = *reinterpret_cast<const btRigidBody*>(id);
    const auto& p = body.getWorldTransform().getOrigin(); const auto q = body.getWorldTransform().getRotation();
    const auto& v = body.getLinearVelocity(); const auto& w = body.getAngularVelocity();
    const auto& i = body.getInvInertiaDiagLocal(); const auto& g = body.getGravity();
    const jdouble values[]{p.x(),p.y(),p.z(),q.x(),q.y(),q.z(),q.w(),v.x(),v.y(),v.z(),
        w.x(),w.y(),w.z(),body.getInvMass(),i.x(),i.y(),i.z(),g.x(),g.y(),g.z()};
    auto result = env->NewDoubleArray(20);
    if (result) env->SetDoubleArrayRegion(result,0,20,values);
    return result;
}
