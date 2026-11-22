// Experimental adapter; compiled against pinned Libbulletjme headers, not shipped.
#include "runtime_exports.h"
#include "btBulletDynamicsCommon.h"
#include <jni.h>
#include <cmath>
#include <new>

namespace {
class MovingPoint final : public btPoint2PointConstraint {
public:
    btVector3 localRateA{0, 0, 0}, localRateB{0, 0, 0};
    btScalar maxCorrection = .2;
    btScalar localErp = .2;
    btJointFeedback feedback{};
    MovingPoint(btRigidBody& a, btRigidBody& b, const btVector3& pa, const btVector3& pb)
        : btPoint2PointConstraint(a, b, pa, pb) {
        setJointFeedback(&feedback);
        enableFeedback(true);
        setParam(BT_CONSTRAINT_ERP, .2);
        setParam(BT_CONSTRAINT_CFM, 0);
    }
    void getInfo2(btConstraintInfo2* info) override {
        btPoint2PointConstraint::getInfo2(info);
        const auto prescribed = getRigidBodyB().getWorldTransform().getBasis() * localRateB
            - getRigidBodyA().getWorldTransform().getBasis() * localRateA;
        // Subtract body origins before adding small local offsets. The stock
        // p2p ordering loses pivot precision even a few metres from the origin.
        const auto& a = getRigidBodyA().getWorldTransform();
        const auto& b = getRigidBodyB().getWorldTransform();
        const auto delta = (b.getOrigin() - a.getOrigin())
            + (b.getBasis()*getPivotInB() - a.getBasis()*getPivotInA());
        btVector3 correction = delta * (info->fps * localErp);
        const auto speed = correction.length();
        if (speed > maxCorrection) correction *= maxCorrection / speed;
        for (int axis = 0; axis != 3; ++axis)
            info->m_constraintError[axis * info->rowskip] = correction[axis] + prescribed[axis];
    }
};

void invalid(JNIEnv* env, const char* message) {
    env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"), message);
}

template<int N> bool input(JNIEnv* env, jfloatArray values, jfloat (&out)[N]) {
    if (!values || env->GetArrayLength(values) != N) { invalid(env, "Unexpected native input size"); return false; }
    env->GetFloatArrayRegion(values, 0, N, out);
    for (auto v : out) if (!std::isfinite(v)) { invalid(env, "Native input must be finite"); return false; }
    return !env->ExceptionCheck();
}
}

extern "C" JNIEXPORT jlong JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MovingEndpointJoint_create(
    JNIEnv* env, jclass, jlong aId, jlong bId, jfloatArray pivots) {
    jfloat p[6];
    if (!input(env, pivots, p)) return 0;
    if (!aId || !bId || aId == bId) { invalid(env, "Two distinct bodies required"); return 0; }
    try {
        auto* a = reinterpret_cast<btRigidBody*>(aId);
        auto* b = reinterpret_cast<btRigidBody*>(bId);
        return reinterpret_cast<jlong>(new MovingPoint(*a, *b, {p[0], p[1], p[2]}, {p[3], p[4], p[5]}));
    } catch (const std::bad_alloc&) {
        env->ThrowNew(env->FindClass("java/lang/OutOfMemoryError"), "Moving endpoint allocation failed");
        return 0;
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MovingEndpointJoint_configure(
    JNIEnv* env, jclass, jlong id, jfloatArray values) {
    jfloat p[16];
    if (!input(env, values, p)) return;
    if (!id || p[12] < 0 || p[12] > 1 || p[13] < 0 || p[14] < 0 || p[15] < 0) {
        invalid(env, "Invalid local ERP/CFM/correction/impulse bounds"); return;
    }
    auto* joint = reinterpret_cast<MovingPoint*>(id);
    joint->setPivotA({p[0], p[1], p[2]}); joint->setPivotB({p[3], p[4], p[5]});
    joint->localRateA.setValue(p[6], p[7], p[8]); joint->localRateB.setValue(p[9], p[10], p[11]);
    joint->setParam(BT_CONSTRAINT_ERP, p[12]); joint->setParam(BT_CONSTRAINT_CFM, p[13]);
    joint->localErp = p[12];
    joint->maxCorrection = p[14]; joint->m_setting.m_impulseClamp = p[15];
}

// Read native headers' view of the real loaded bodies before registering a joint.
// Java compares this against the original wrapper to fail fast on ABI mismatch.
extern "C" JNIEXPORT jfloatArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MovingEndpointJoint_inspectBody(
    JNIEnv* env, jclass, jlong id) {
    if (!id) { invalid(env, "Body required"); return nullptr; }
    const auto& body = *reinterpret_cast<btRigidBody*>(id);
    const auto& transform = body.getWorldTransform();
    const auto q = transform.getRotation();
    const auto p = transform.getOrigin(); const auto inertia = body.getInvInertiaDiagLocal();
    const jfloat values[]{p.x(), p.y(), p.z(), q.x(), q.y(), q.z(), q.w(), body.getInvMass(),
        inertia.x(), inertia.y(), inertia.z()};
    auto result = env->NewFloatArray(11);
    if (result) env->SetFloatArrayRegion(result, 0, 11, values);
    return result;
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_cn_solarmoon_spark_1core_physics_experimental_MovingEndpointJoint_reactionImpulse(
    JNIEnv* env, jclass, jlong id, jfloat dt) {
    if (!id || !std::isfinite(dt) || dt <= 0) { invalid(env, "Positive dt and live joint required"); return nullptr; }
    const auto& f = reinterpret_cast<MovingPoint*>(id)->feedback;
    jfloat values[]{f.m_appliedForceBodyA.x()*dt, f.m_appliedForceBodyA.y()*dt, f.m_appliedForceBodyA.z()*dt,
        f.m_appliedForceBodyB.x()*dt, f.m_appliedForceBodyB.y()*dt, f.m_appliedForceBodyB.z()*dt};
    auto result = env->NewFloatArray(6);
    if (result) env->SetFloatArrayRegion(result, 0, 6, values);
    return result;
}
