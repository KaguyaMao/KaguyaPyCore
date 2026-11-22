// Double physical definitions are installed only on detached standard owners.
#include "jmeUserInfo.h"
#include "BulletDynamics/Featherstone/btMultiBody.h"

#include <cmath>
#include <jni.h>
#include <stdexcept>
#include <vector>

namespace {

btMultiBody& detached(jlong id) {
    if (!id || sizeof(btScalar) != sizeof(double)) {
        throw std::invalid_argument("Detached double-precision tree required");
    }
    auto& tree = *reinterpret_cast<btMultiBody*>(id);
    const auto* user = static_cast<jmeUserPointer>(tree.getUserPointer());
    if (!user || user->m_jmeSpace || tree.getBaseCollider()) {
        throw std::invalid_argument("Initialize before admission and collider creation");
    }
    for (int index = 0; index < tree.getNumLinks(); ++index) {
        if (tree.getLink(index).m_collider || tree.getLink(index).m_jointFeedback) {
            throw std::invalid_argument("Initialize before collider/feedback installation");
        }
    }
    return tree;
}

std::vector<double> read(JNIEnv* env, jdoubleArray input, size_t count) {
    if (!input || size_t(env->GetArrayLength(input)) != count) {
        throw std::invalid_argument("Definition/state array length mismatch");
    }
    std::vector<double> values(count);
    env->GetDoubleArrayRegion(input, 0, count, values.data());
    if (env->ExceptionCheck()) {
        throw std::invalid_argument("Cannot copy definition/state array");
    }
    for (double value : values) {
        if (!std::isfinite(value)) {
            throw std::invalid_argument("Definition/state inputs must be finite");
        }
    }
    return values;
}

btVector3 vector(const double* values) {
    return btVector3(values[0], values[1], values[2]);
}

btQuaternion rotation(const double* values) {
    btQuaternion result(values[0], values[1], values[2], values[3]);
    const double norm =
        std::hypot(std::hypot(values[0], values[1]), std::hypot(values[2], values[3]));
    if (!(norm > 0) || !std::isfinite(norm)) {
        throw std::invalid_argument("Finite nonzero orientation required");
    }
    return result / norm;
}

void requireMaterial(const double* values) {
    for (int component = 0; component < 4; ++component) {
        if (!(values[component] > 0)) {
            throw std::invalid_argument("Material mass and principal inertia must be positive");
        }
    }
}

btVector3 unit(const double* values) {
    const double norm = std::hypot(std::hypot(values[0], values[1]), values[2]);
    if (!(norm > 0) || !std::isfinite(norm)) {
        throw std::invalid_argument("Joint direction must be finite and nonzero");
    }
    return vector(values) / norm;
}

void invalid(JNIEnv* env, const char* message) {
    if (!env->ExceptionCheck()) {
        env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"), message);
    }
}

} // namespace

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_ArticulationNative_installDefinition(
    JNIEnv* env, jclass, jlong id, jdoubleArray input) {
    try {
        auto& tree = detached(id);
        const auto values = read(env, input, 4 + 17 * size_t(tree.getNumLinks()));
        requireMaterial(values.data());
        // Validate the entire definition before modifying any physical field.
        for (int index = 0; index < tree.getNumLinks(); ++index) {
            const auto* link = values.data() + 4 + 17 * index;
            requireMaterial(link);
            rotation(link + 4);
            const auto type = tree.getLink(index).m_jointType;
            if (type == btMultibodyLink::ePrismatic || type == btMultibodyLink::eRevolute ||
                type == btMultibodyLink::ePlanar) {
                unit(link + 8);
            }
            if (type == btMultibodyLink::eInvalid) {
                throw std::invalid_argument("Every tree link must be configured");
            }
            if (type == btMultibodyLink::ePlanar && vector(link + 14).length2() != 0) {
                throw std::invalid_argument("Planar child offset must be zero");
            }
        }
        tree.setBaseMass(values[0]);
        tree.setBaseInertia(vector(values.data() + 1));
        for (int index = 0; index < tree.getNumLinks(); ++index) {
            const auto* definition = values.data() + 4 + 17 * index;
            auto& link = tree.getLink(index);
            link.m_mass = definition[0];
            link.m_inertiaLocal = vector(definition + 1);
            link.m_zeroRotParentToThis = rotation(definition + 4);
            link.m_cachedRotParentToThis = link.m_zeroRotParentToThis;
            link.m_eVector = vector(definition + 11);
            link.m_dVector = vector(definition + 14);
            const btVector3 zero(0, 0, 0);
            if (link.m_jointType == btMultibodyLink::ePrismatic) {
                link.setAxisBottom(0, unit(definition + 8));
            } else if (link.m_jointType == btMultibodyLink::eRevolute) {
                const auto axis = unit(definition + 8);
                link.setAxisTop(0, axis);
                link.setAxisBottom(0, axis.cross(link.m_dVector));
            } else if (link.m_jointType == btMultibodyLink::eSpherical) {
                for (int axis = 0; axis < 3; ++axis) {
                    btVector3 direction(0, 0, 0);
                    direction[axis] = 1;
                    link.setAxisTop(axis, direction);
                    link.setAxisBottom(axis, direction.cross(link.m_dVector));
                }
            } else if (link.m_jointType == btMultibodyLink::ePlanar) {
                const auto axis = unit(definition + 8);
                // Preserve the pinned convention, with its proven reverse-axis
                // degeneracy corrected before producing either tangent basis.
                const auto seed = btFabs(axis.x()) > .999 ? btVector3(0, 1, 0) : btVector3(1, 0, 0);
                const auto tangent = axis.cross(seed).normalized();
                link.setAxisTop(0, axis);
                link.setAxisTop(1, zero);
                link.setAxisTop(2, zero);
                link.setAxisBottom(0, zero);
                link.setAxisBottom(1, tangent);
                link.setAxisBottom(2, tangent.cross(axis).normalized());
            }
            link.updateCacheMultiDof();
            link.m_cachedRotParentToThis_interpolate = link.m_cachedRotParentToThis;
            link.m_cachedRVector_interpolate = link.m_cachedRVector;
        }
        btAlignedObjectArray<btQuaternion> rotations;
        btAlignedObjectArray<btVector3> origins;
        tree.forwardKinematics(rotations, origins);
    } catch (const std::exception& error) {
        invalid(env, error.what());
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyInitialState_install(
    JNIEnv* env, jclass, jlong id, jdoubleArray input) {
    try {
        auto& tree = detached(id);
        const auto values = read(env, input, 13 + tree.getNumPosVars() + tree.getNumDofs());
        const auto baseRotation = rotation(values.data() + 3);
        size_t offset = 13;
        std::vector<double> positions(values.begin() + offset,
                                      values.begin() + offset + tree.getNumPosVars());
        for (int index = 0; index < tree.getNumLinks(); ++index) {
            const auto& link = tree.getLink(index);
            if (link.m_jointType == btMultibodyLink::eSpherical) {
                const auto orientation = rotation(positions.data() + offset - 13);
                for (int axis = 0; axis < 4; ++axis) {
                    positions[offset - 13 + axis] = orientation[axis];
                }
            }
            offset += link.m_posVarCount;
        }
        // All validation is complete. This is authored initial state before
        // admission, never a solver correction or a runtime teleport.
        tree.setBaseWorldTransform(btTransform(baseRotation, vector(values.data())));
        tree.setBaseVel(vector(values.data() + 7));
        tree.setBaseOmega(vector(values.data() + 10));
        size_t positionOffset = 0;
        size_t velocityOffset = 13 + tree.getNumPosVars();
        for (int index = 0; index < tree.getNumLinks(); ++index) {
            const auto& link = tree.getLink(index);
            if (link.m_posVarCount > 0) {
                tree.setJointPosMultiDof(index, positions.data() + positionOffset);
                tree.setJointVelMultiDof(index, values.data() + velocityOffset);
            }
            positionOffset += link.m_posVarCount;
            velocityOffset += link.m_dofCount;
        }
        btAlignedObjectArray<btQuaternion> rotations;
        btAlignedObjectArray<btVector3> origins;
        tree.forwardKinematics(rotations, origins);
    } catch (const std::exception& error) {
        invalid(env, error.what());
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_ArticulationNative_setDamping(
        JNIEnv* env, jclass, jlong id, jdouble linear, jdouble angular) {
    try {
        auto& tree = detached(id);
        if (!std::isfinite(linear) || !std::isfinite(angular) || linear < 0 || angular < 0) {
            throw std::invalid_argument("Expected nonnegative finite damping");
        }
        tree.setLinearDamping(linear);
        tree.setAngularDamping(angular);
    } catch (const std::exception& error) {
        invalid(env, error.what());
    }
}
