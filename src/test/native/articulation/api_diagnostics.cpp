// Read-only JNI evidence, linked only to the test state library.
#include "jmePhysicsSpace.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyJointFeedback.h"

#include <jni.h>
#include <stdexcept>
#include <vector>

namespace {

btMultiBody& tree(JNIEnv* env, jlong spaceId, jlong treeId) {
    auto* space = reinterpret_cast<jmePhysicsSpace*>(spaceId);
    if (!space || space->getCreateEnv() != env) {
        throw std::invalid_argument("Actual owning world thread required");
    }
    auto* world = dynamic_cast<btMultiBodyDynamicsWorld*>(space->getDynamicsWorld());
    if (world) {
        for (int index = 0; index < world->getNumMultibodies(); ++index) {
            if (reinterpret_cast<jlong>(world->getMultiBody(index)) == treeId) {
                return *world->getMultiBody(index);
            }
        }
    }
    throw std::invalid_argument("Admitted tree required");
}

void append(std::vector<double>& values, const btVector3& vector) {
    for (int axis = 0; axis < 3; ++axis) {
        values.push_back(vector[axis]);
    }
}

void appendRotation(std::vector<double>& values, const btQuaternion& rotation) {
    for (int component = 0; component < 4; ++component) {
        values.push_back(rotation[component]);
    }
}

void appendTransform(std::vector<double>& values, const btTransform& pose) {
    append(values, pose.getOrigin());
    for (int axis = 0; axis < 3; ++axis) {
        append(values, pose.getBasis().getColumn(axis));
    }
}

std::vector<double> observedState(const btMultiBody& body) {
    std::vector<double> output;
    append(output, body.getBasePos());
    append(output, body.getInterpolateBasePos());
    appendRotation(output, body.getWorldToBaseRot());
    appendRotation(output, body.getInterpolateWorldToBaseRot());
    append(output, body.getBaseForce());
    append(output, body.getBaseTorque());
    output.push_back(body.internalNeedsJointFeedback());
    output.push_back(body.isAwake());
    for (int dof = 0; dof < 6 + body.getNumDofs(); ++dof) {
        output.push_back(body.getVelocityVector()[dof]);
        output.push_back(body.getDeltaVelocityVector()[dof]);
        output.push_back(body.getSplitVelocityVector()[dof]);
    }
    for (int index = 0; index < body.getNumLinks(); ++index) {
        const auto& link = body.getLink(index);
        appendRotation(output, link.m_cachedRotParentToThis);
        appendRotation(output, link.m_cachedRotParentToThis_interpolate);
        append(output, link.m_cachedRVector);
        append(output, link.m_cachedRVector_interpolate);
        appendTransform(output, link.m_cachedWorldTransform);
        append(output, link.m_absFrameTotVelocity.getAngular());
        append(output, link.m_absFrameTotVelocity.getLinear());
        append(output, link.m_absFrameLocVelocity.getAngular());
        append(output, link.m_absFrameLocVelocity.getLinear());
        append(output, link.m_appliedForce);
        append(output, link.m_appliedTorque);
        append(output, link.m_appliedConstraintForce);
        append(output, link.m_appliedConstraintTorque);
        for (int position = 0; position < link.m_posVarCount; ++position) {
            output.push_back(link.m_jointPos[position]);
            output.push_back(link.m_jointPos_interpolate[position]);
        }
        for (int dof = 0; dof < link.m_dofCount; ++dof) {
            output.push_back(link.m_jointTorque[dof]);
        }
        if (link.m_jointFeedback) {
            append(output, link.m_jointFeedback->m_reactionForces.getAngular());
            append(output, link.m_jointFeedback->m_reactionForces.getLinear());
        }
    }
    return output;
}

} // namespace

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyQueriesTest_inspectFrames(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId) {
    try {
        auto& body = tree(env, spaceId, treeId);
        std::vector<double> output = {double(body.getWorldToBaseRot().length2())};
        for (int index = 0; index < body.getNumLinks(); ++index) {
            const auto& link = body.getLink(index);
            output.push_back(link.m_zeroRotParentToThis.length2());
            output.push_back(link.m_cachedRotParentToThis.length2());
            for (int dof = 0; dof < link.m_dofCount; ++dof) {
                append(output, link.getAxisTop(dof));
                append(output, link.getAxisBottom(dof));
            }
        }
        auto result = env->NewDoubleArray(output.size());
        if (result) {
            env->SetDoubleArrayRegion(result, 0, output.size(), output.data());
        }
        return result;
    } catch (const std::exception& error) {
        env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"), error.what());
        return nullptr;
    }
}

// The test owns this temporary feedback installation. The callback invokes the
// public query API; no production diagnostic writer is exported by the API lib.
extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyQueriesTest_auditQueryMutation(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId, jboolean refreshCaches, jobject query) {
    try {
        auto& body = tree(env, spaceId, treeId);
        std::vector<btMultiBodyJointFeedback> feedback(body.getNumLinks());
        std::vector<btMultiBodyJointFeedback*> original(body.getNumLinks());
        struct Restore {
            btMultiBody& body;
            const std::vector<btMultiBodyJointFeedback*>& original;
            ~Restore() {
                for (int index = 0; index < body.getNumLinks(); ++index) {
                    body.getLink(index).m_jointFeedback = original[index];
                }
            }
        };
        for (int index = 0; index < body.getNumLinks(); ++index) {
            original[index] = body.getLink(index).m_jointFeedback;
        }
        const Restore restore{body, original};
        for (int index = 0; index < body.getNumLinks(); ++index) {
            feedback[index].m_reactionForces.setVector(btVector3(11 + index, -7, .3),
                                                       btVector3(-5, 13 + index, -.2));
            body.getLink(index).m_jointFeedback = &feedback[index];
        }
        // Refresh once before the observation so normal lazy kinematic cache
        // population is distinguished from ABA/impulse/feedback mutation.
        btAlignedObjectArray<btQuaternion> rotations;
        btAlignedObjectArray<btVector3> origins;
        if (refreshCaches) {
            body.forwardKinematics(rotations, origins);
        }
        const auto before = observedState(body);
        const auto type = env->GetObjectClass(query);
        const auto run = env->GetMethodID(type, "run", "()V");
        if (!run || env->ExceptionCheck()) {
            return nullptr;
        }
        env->CallVoidMethod(query, run);
        if (env->ExceptionCheck()) {
            return nullptr;
        }
        const auto after = observedState(body);
        size_t changed = 0;
        double maximumDifference = 0;
        for (size_t component = 0; component < before.size(); ++component) {
            if (before[component] != after[component]) {
                ++changed;
                maximumDifference =
                    std::max(maximumDifference, std::abs(before[component] - after[component]));
            }
        }
        const double evidence[] = {double(before.size()), double(changed), maximumDifference};
        const auto result = env->NewDoubleArray(3);
        if (result) {
            env->SetDoubleArrayRegion(result, 0, 3, evidence);
        }
        return result;
    } catch (const std::exception& error) {
        env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"), error.what());
        return nullptr;
    }
}
