#pragma once

#include <jni.h>

namespace articulation {
// Any Java exception from ordered resource retirement is propagated after
// Libbulletjme finishes the native removal and matches its Java collection.
class OwnerRemoval {
    JNIEnv* env;
    jthrowable failure = nullptr;

public:
    OwnerRemoval(JNIEnv* env, jlong world, jlong owner);
    ~OwnerRemoval();
    OwnerRemoval(const OwnerRemoval&) = delete;
    OwnerRemoval& operator=(const OwnerRemoval&) = delete;
};
} // namespace articulation
