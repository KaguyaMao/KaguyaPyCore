#include "owner_removal.h"

#include "jmePhysicsSpace.h"
#include <new>
#include <unordered_set>

namespace {
thread_local std::unordered_set<jlong> observedWorlds;
}

namespace articulation {
OwnerRemoval::OwnerRemoval(JNIEnv* env, jlong world, jlong owner) : env(env) {
    if (observedWorlds.find(world) == observedWorlds.end()) {
        return;
    }
    const auto type = env->FindClass("cn/solarmoon/spark_core/physics/articulation/ArticulationResources");
    if (type) {
        const auto method = env->GetStaticMethodID(type, "beforeRemoval", "(JJ)V");
        if (method) {
            env->CallStaticVoidMethod(type, method, world, owner);
        }
        env->DeleteLocalRef(type);
    }
    failure = env->ExceptionOccurred();
    if (failure) {
        env->ExceptionClear();
    }
}

OwnerRemoval::~OwnerRemoval() {
    if (failure) {
        if (!env->ExceptionCheck()) {
            env->Throw(failure);
        }
        env->DeleteLocalRef(failure);
    }
}
} // namespace articulation

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_ArticulationResources_observeRemoval(
    JNIEnv* env, jclass, jlong world, jboolean enabled) {
    const auto* space = reinterpret_cast<const jmePhysicsSpace*>(world);
    if (!space || space->getCreateEnv() != env) {
        env->ThrowNew(env->FindClass("java/lang/IllegalStateException"), "Resource registration requires the world owner thread");
        return;
    }
    if (!enabled) {
        observedWorlds.erase(world);
        return;
    }
    try {
        observedWorlds.insert(world);
    } catch (const std::bad_alloc&) {
        env->ThrowNew(env->FindClass("java/lang/OutOfMemoryError"), "Cannot register articulation owner removal");
    }
}
