// Linked into the opt-in double Libbulletjme build to use the same Java
// callback functions and JNI class cache as the world's ordinary update path.
#include "jmePhysicsSpace.h"
#include "com_jme3_bullet_StepFlag.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "finite_capture.h"

#include "contact_step.h"
#ifdef ARTICULATION_LEGACY_D7
#include "material_impulse_history.h"
#include "material_world_step.h"
#endif

namespace {
btMultiBodyDynamicsWorld& checkedWorld(JNIEnv* env, jlong spaceId) {
    static_assert(sizeof(btScalar) == sizeof(jdouble));
    auto* space = reinterpret_cast<jmePhysicsSpace*>(spaceId);
    if (!space || space->getCreateEnv() != env) {
        throw std::logic_error("Step requires the world's creation thread");
    }
    auto* world = dynamic_cast<btMultiBodyDynamicsWorld*>(space->getDynamicsWorld());
    if (!world) {
        throw std::logic_error("Live multibody world required");
    }
    return *world;
}

class SuppressRepeatedPreTick {
    btMultiBodyDynamicsWorld& world;
    void* const userInfo;

public:
    explicit SuppressRepeatedPreTick(btMultiBodyDynamicsWorld& space)
        : world(space), userInfo(world.getWorldUserInfo()) {
        world.setInternalTickCallback(nullptr, userInfo, true);
    }

    ~SuppressRepeatedPreTick() {
        world.setInternalTickCallback(&jmePhysicsSpace::preTickCallback, userInfo, true);
    }

    SuppressRepeatedPreTick(const SuppressRepeatedPreTick&) = delete;
    SuppressRepeatedPreTick& operator=(const SuppressRepeatedPreTick&) = delete;
};

constexpr btScalar legacyStepSeconds = btScalar(1) / 60;

void step(JNIEnv* env, btMultiBodyDynamicsWorld& world, jint flags, btScalar dt) {
    auto& info = world.getSolverInfo();
    auto* callbacks = world.m_callbacks;
    callbacks->m_contactConceivedCallback = flags & com_jme3_bullet_StepFlag_contactConceived ?
        &jmePhysicsSpace::contactConceivedCallback : nullptr;
    callbacks->m_contactStartedCallback = flags & com_jme3_bullet_StepFlag_contactStarted ?
        &jmePhysicsSpace::contactStartedCallback : nullptr;
    callbacks->m_contactProcessedCallback = flags & com_jme3_bullet_StepFlag_contactProcessed ?
        &jmePhysicsSpace::contactProcessedCallback : nullptr;
    callbacks->m_contactEndedCallback = flags & com_jme3_bullet_StepFlag_contactEnded ?
        &jmePhysicsSpace::contactEndedCallback : nullptr;
    info.m_numIterations = 20;
    // Run the authored forces and geometry updates before stepping the solver.
    // The live integration below dispatches only the post-tick.
    jmePhysicsSpace::preTickCallback(&world, dt);
    if (env->ExceptionCheck()) {
        return;
    }
    info.m_numIterations = 20;
    const int constraintCount = world.getNumMultiBodyConstraints();
    for (int i = 0; i < constraintCount; ++i) {
        if (auto* capture = dynamic_cast<FiniteCapture*>(world.getMultiBodyConstraint(i))) {
            capture->preflightTangent();
        }
    }
    const SuppressRepeatedPreTick suppress(world);
    // The caller owns the fixed-step clock. maxSubSteps=0 integrates exactly
    // this interval once, independently of any accumulator in the world.
#ifdef ARTICULATION_LEGACY_D7
    material_surface::stepMaterialWorld(world, dt, [&] { return articulation::stepWithCoupledTravel(world, dt); });
#else
    // Stage N6: retired D7 material-surface world scan removed; step directly into
    // Featherstone (with optional coupled-travel fast check).
    articulation::stepWithCoupledTravel(world, dt);
#endif
}

void advanceWorld(JNIEnv* env, jlong spaceId, jint flags, btScalar dt) {
    try {
        step(env, checkedWorld(env, spaceId), flags, dt);
    } catch (const std::exception& error) {
        if (!env->ExceptionCheck()) {
            env->ThrowNew(env->FindClass("java/lang/IllegalStateException"), error.what());
        }
    }
}

#ifdef ARTICULATION_LEGACY_D7
// Carrier, three material coordinates, then the two witness points and the
// two world impulse vectors. The Java result owns all values after return.
jdoubleArray pack(JNIEnv* env, const std::vector<material_surface::MaterialImpulse>& samples) {
    constexpr size_t stride = 16;
    if (samples.size() > size_t(std::numeric_limits<jsize>::max()) / stride) {
        throw std::length_error("Material contact history exceeds Java array capacity");
    }
    std::vector<jdouble> values;
    values.reserve(stride * samples.size());
    for (const auto& sample : samples) {
        const auto& c = sample.coordinate;
        values.insert(values.end(), {double(sample.carrier), c.fraction, c.height, c.width});
        for (const auto& v : {sample.materialPoint, sample.otherPoint, sample.normalImpulse, sample.frictionImpulse}) {
            values.insert(values.end(), {v.x(), v.y(), v.z()});
        }
    }
    auto result = env->NewDoubleArray(static_cast<jsize>(values.size()));
    if (result && !values.empty()) {
        env->SetDoubleArrayRegion(result, 0, static_cast<jsize>(values.size()), values.data());
    }
    return result;
}

jobject packPhaseContacts(JNIEnv* env, const material_surface::InstalledPhaseContacts& publication) {
    constexpr size_t bodiesPerPoint = 2;
    constexpr size_t valuesPerPoint = 14;
    size_t pointCount = 0;
    const auto maxPoints = size_t(std::numeric_limits<jsize>::max()) / valuesPerPoint;
    for (const auto& view : publication) {
        if (view.points->size() > maxPoints - pointCount) {
            throw std::length_error("Committed phase contacts exceed Java array capacity");
        }
        pointCount += view.points->size();
    }
    std::vector<jlong> bodies;
    std::vector<jdouble> values;
    const auto& replaced = publication.replacedPairs();
    if (replaced.size() > size_t(std::numeric_limits<jsize>::max()) / bodiesPerPoint) {
        throw std::length_error("Committed phase pairs exceed Java array capacity");
    }
    std::vector<jlong> covered;
    covered.reserve(replaced.size() * bodiesPerPoint);
    for (const auto& pair : replaced) {
        covered.push_back(reinterpret_cast<jlong>(pair.carrier));
        covered.push_back(reinterpret_cast<jlong>(pair.partner));
    }
    bodies.reserve(pointCount * bodiesPerPoint);
    values.reserve(pointCount * valuesPerPoint);
    for (const auto& view : publication) {
        for (const auto& point : *view.points) {
            const auto* carrier = point.carrier < 0 ? view.owner->getBaseCollider()
                    : view.owner->getLinkCollider(point.carrier);
            if (!carrier || !point.phasePartner) {
                throw std::logic_error("Committed phase contact requires both live colliders");
            }
            bodies.push_back(reinterpret_cast<jlong>(carrier));
            bodies.push_back(reinterpret_cast<jlong>(point.phasePartner));
            for (const auto& value : {point.materialPoint, point.otherPoint, point.normal,
                                     point.normalImpulse + point.frictionImpulse}) {
                values.insert(values.end(), {value.x(), value.y(), value.z()});
            }
            values.push_back(point.normalImpulse.length());
            values.push_back(point.closingSpeed);
        }
    }
    auto ids = env->NewLongArray(static_cast<jsize>(bodies.size()));
    if (!ids) {
        return nullptr;
    }
    auto samples = env->NewDoubleArray(static_cast<jsize>(values.size()));
    if (!samples) {
        return nullptr;
    }
    auto coveredIds = env->NewLongArray(static_cast<jsize>(covered.size()));
    if (!coveredIds) {
        return nullptr;
    }
    if (!bodies.empty()) {
        env->SetLongArrayRegion(ids, 0, static_cast<jsize>(bodies.size()), bodies.data());
        env->SetDoubleArrayRegion(samples, 0, static_cast<jsize>(values.size()), values.data());
    }
    if (!covered.empty()) {
        env->SetLongArrayRegion(coveredIds, 0, static_cast<jsize>(covered.size()), covered.data());
    }
    auto type = env->FindClass("cn/solarmoon/spark_core/physics/level/NativePhaseContacts");
    if (!type) {
        return nullptr;
    }
    auto init = env->GetMethodID(type, "<init>", "([J[D[J)V");
    return init ? env->NewObject(type, init, ids, samples, coveredIds) : nullptr;
}
#endif
} // namespace

extern "C" JNIEXPORT jobject JNICALL
Java_cn_solarmoon_spark_1core_physics_level_WorldContactEventsKt_readPhaseContacts(
    JNIEnv* env, jclass, jlong spaceId) {
#ifdef ARTICULATION_LEGACY_D7
    try {
        auto& world = checkedWorld(env, spaceId);
        const auto* publication = material_surface::InstalledPhaseContacts::find(world);
        return publication ? packPhaseContacts(env, *publication) : nullptr;
    } catch (const std::exception& error) {
        if (!env->ExceptionCheck()) {
            env->ThrowNew(env->FindClass("java/lang/IllegalStateException"), error.what());
        }
        return nullptr;
    }
#else
    (void)env;
    (void)spaceId;
    return nullptr;
#endif
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodySteps_validateWorld(
    JNIEnv* env, jclass, jlong spaceId) {
    try {
        checkedWorld(env, spaceId);
    } catch (const std::exception& error) {
        if (!env->ExceptionCheck()) {
            env->ThrowNew(env->FindClass("java/lang/IllegalStateException"), error.what());
        }
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodySteps_advance(
    JNIEnv* env, jclass, jlong spaceId, jint flags) {
    advanceWorld(env, spaceId, flags, legacyStepSeconds);
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodySteps_advanceFixed(
    JNIEnv* env, jclass, jlong spaceId, jint flags, jdouble stepSeconds) {
    advanceWorld(env, spaceId, flags, stepSeconds);
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodySteps_advanceObserved(
    JNIEnv* env, jclass, jlong spaceId, jint flags, jlong treeId) {
    try {
        auto& world = checkedWorld(env, spaceId);
        for (int i = 0; i < world.getNumMultibodies(); ++i) {
            const auto* tree = world.getMultiBody(i);
            if (reinterpret_cast<jlong>(tree) != treeId) {
                continue;
            }
#ifdef ARTICULATION_LEGACY_D7
            std::vector<material_surface::MaterialImpulse> samples;
            {
                material_surface::MaterialImpulseHistory history(*tree, samples);
                step(env, world, flags, legacyStepSeconds);
            }
            return env->ExceptionCheck() ? nullptr : pack(env, samples);
#else
            step(env, world, flags, legacyStepSeconds);
            return env->ExceptionCheck() ? nullptr : env->NewDoubleArray(0);
#endif
        }
        throw std::logic_error("Observed material tree is outside the world");
    } catch (const std::exception& error) {
        if (!env->ExceptionCheck()) {
            env->ThrowNew(env->FindClass("java/lang/IllegalStateException"), error.what());
        }
        return nullptr;
    }
}
