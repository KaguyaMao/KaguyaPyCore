// Generic queries only. No solver replacement, integration or installed impulses.
#include "jmePhysicsSpace.h"
#include "BulletCollision/NarrowPhaseCollision/btManifoldPoint.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "inertia_snapshot.h"

#include <algorithm>
#include <cmath>
#include <jni.h>
#include <stdexcept>
#include <vector>

namespace {

struct Scratch {
    btAlignedObjectArray<btQuaternion> rotations;
    btAlignedObjectArray<btVector3> origins;
    btAlignedObjectArray<btVector3> vectors;
    btAlignedObjectArray<btScalar> scalars;
    btAlignedObjectArray<btMatrix3x3> matrices;
};

void invalid(JNIEnv* env, const char* message) {
    env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"), message);
}

btMultiBody& admitted(JNIEnv* env, jlong spaceId, jlong treeId) {
    if (sizeof(btScalar) != sizeof(jdouble) || !spaceId || !treeId) {
        throw std::invalid_argument("Live double-precision world and tree required");
    }
    // Java retains both native owners and checks thread/liveness before calling.
    auto* space = reinterpret_cast<jmePhysicsSpace*>(spaceId);
    if (space->getCreateEnv() != env) {
        throw std::invalid_argument("Queries must run on the world creation thread");
    }
    auto* world = dynamic_cast<btMultiBodyDynamicsWorld*>(space->getDynamicsWorld());
    if (world) {
        for (int index = 0; index < world->getNumMultibodies(); ++index) {
            auto* tree = world->getMultiBody(index);
            if (reinterpret_cast<jlong>(tree) == treeId) {
                return *tree;
            }
        }
    }
    throw std::invalid_argument("Tree is not admitted to this multibody world");
}

void requireLink(const btMultiBody& tree, int link) {
    if (link < -1 || link >= tree.getNumLinks()) {
        throw std::invalid_argument("Link is outside the configured tree");
    }
}

btVector3 vector(const double* values) {
    for (int axis = 0; axis < 3; ++axis) {
        if (!std::isfinite(values[axis])) {
            throw std::invalid_argument("Query inputs must be finite");
        }
    }
    return btVector3(values[0], values[1], values[2]);
}

jdoubleArray result(JNIEnv* env, const std::vector<double>& values) {
    for (double value : values) {
        if (!std::isfinite(value)) {
            throw std::invalid_argument("Nonfinite multibody query result");
        }
    }
    auto output = env->NewDoubleArray(values.size());
    if (output) {
        env->SetDoubleArrayRegion(output, 0, values.size(), values.data());
    }
    return output;
}

void append(std::vector<double>& values, const btVector3& vector) {
    for (int axis = 0; axis < 3; ++axis) {
        values.push_back(vector[axis]);
    }
}

// Correct the pinned planar angular omission without replacing the world's
// btMultiBody implementation. All translational terms retain Bullet's mapping.
void jacobian(btMultiBody& tree,
              int link,
              const btVector3& point,
              const btVector3& linear,
              const btVector3& angular,
              std::vector<btScalar>& row,
              Scratch& scratch) {
    tree.fillConstraintJacobianMultiDof(link,
                                        point,
                                        angular,
                                        linear,
                                        row.data(),
                                        scratch.scalars,
                                        scratch.vectors,
                                        scratch.matrices);
    for (int ancestor = link; ancestor != -1; ancestor = tree.getParent(ancestor)) {
        const auto& joint = tree.getLink(ancestor);
        if (joint.m_jointType == btMultibodyLink::ePlanar) {
            row[6 + joint.m_dofOffset] +=
                angular.dot(tree.localDirToWorld(ancestor, joint.getAxisTop(0)));
        }
    }
}

} // namespace

// The Level callback borrows this manifold point for the duration of the
// call. Return copies in metres, unit normal and newton seconds.
extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_body_ContactSnapshotKt_readDoubleManifoldPoint(
    JNIEnv* env, jclass, jlong pointId, jboolean first) {
    try {
        if (sizeof(btScalar) != sizeof(jdouble) || !pointId) {
            throw std::invalid_argument("Expected a live double-precision manifold point");
        }
        const auto& point = *reinterpret_cast<const btManifoldPoint*>(pointId);
        const auto sign = first ? btScalar(1) : btScalar(-1);
        const auto normal = sign * point.m_normalWorldOnB;
        auto impulse = normal * point.m_appliedImpulse;
        if (point.m_appliedImpulseLateral1 != 0) {
            impulse += sign * point.m_appliedImpulseLateral1 * point.m_lateralFrictionDir1;
        }
        if (point.m_appliedImpulseLateral2 != 0) {
            impulse += sign * point.m_appliedImpulseLateral2 * point.m_lateralFrictionDir2;
        }
        std::vector<double> values;
        values.reserve(10);
        append(values, first ? point.getPositionWorldOnA() : point.getPositionWorldOnB());
        append(values, normal);
        append(values, impulse);
        values.push_back(point.m_appliedImpulse);
        return result(env, values);
    } catch (const std::exception& error) {
        invalid(env, error.what());
        return nullptr;
    }
}

extern "C" JNIEXPORT jint JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_ArticulationNative_scalarBytes(JNIEnv*, jclass) {
    return sizeof(btScalar);
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyQueries_inspectVelocity(JNIEnv* env,
                                                                                    jclass,
                                                                                    jlong spaceId,
                                                                                    jlong treeId) {
    try {
        auto& tree = admitted(env, spaceId, treeId);
        const auto* velocity = tree.getVelocityVector();
        return result(env, {velocity, velocity + 6 + tree.getNumDofs()});
    } catch (const std::exception& error) {
        invalid(env, error.what());
        return nullptr;
    }
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyQueries_inspectLinkMotions(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId) {
    try {
        const auto& tree = admitted(env, spaceId, treeId);
        const auto count = tree.getNumLinks() + 1;
        std::vector<btVector3> linear(count);
        std::vector<btVector3> angular(count);
        std::vector<btQuaternion> worldToLocal(count);
        tree.compTreeLinkVelocities(angular.data(), linear.data());
        worldToLocal[0] = tree.getWorldToBaseRot();
        std::vector<double> values;
        values.reserve(size_t(count) * 6);
        append(values, tree.getBaseVel());
        append(values, tree.getBaseOmega());
        for (int link = 0; link < tree.getNumLinks(); ++link) {
            const int index = link + 1;
            const int parent = tree.getParent(link) + 1;
            worldToLocal[index] = tree.getParentToLocalRot(link) * worldToLocal[parent];
            const auto localToWorld = worldToLocal[index].inverse();
            append(values, quatRotate(localToWorld, linear[index]));
            append(values, quatRotate(localToWorld, angular[index]));
        }
        return result(env, values);
    } catch (const std::exception& error) {
        invalid(env, error.what());
        return nullptr;
    }
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyQueries_inspectPoint(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId, jint link, jdouble x, jdouble y, jdouble z) {
    try {
        auto& tree = admitted(env, spaceId, treeId);
        requireLink(tree, link);
        const double coordinates[] = {x, y, z};
        const auto local = vector(coordinates);
        auto trial = articulation::inertiaSnapshot(tree);
        Scratch scratch;
        trial->forwardKinematics(scratch.rotations, scratch.origins);
        const auto point = trial->localPosToWorld(link, local);
        std::vector<btVector3> angular(tree.getNumLinks() + 1);
        std::vector<btVector3> linear(tree.getNumLinks() + 1);
        trial->compTreeLinkVelocities(angular.data(), linear.data());
        const auto omega = trial->localDirToWorld(link, angular[link + 1]);
        const auto velocity = trial->localDirToWorld(link, linear[link + 1]) +
                              omega.cross(trial->localDirToWorld(link, local));
        std::vector<double> values;
        append(values, point);
        append(values, velocity);
        append(values, omega);
        values.push_back(link == -1 ? tree.getBaseMass() : tree.getLinkMass(link));
        append(values, link == -1 ? tree.getBaseInertia() : tree.getLinkInertia(link));
        return result(env, values);
    } catch (const std::exception& error) {
        invalid(env, error.what());
        return nullptr;
    }
}

namespace {

// Each group is a physical wrench row. All groups share the same FK and ABA
// snapshot, so cross-direction responses refer to one configuration.
jdoubleArray inspectRows(JNIEnv* env, jlong spaceId, jlong treeId, jintArray owners, jdoubleArray loads, int groups) {
    try {
        auto& tree = admitted(env, spaceId, treeId);
        if (!owners || !loads || groups <= 0 || env->GetArrayLength(owners) % groups != 0 ||
            jlong(env->GetArrayLength(owners)) * 9 != env->GetArrayLength(loads)) {
            throw std::invalid_argument("Each owner requires nine wrench components");
        }
        const int loadCount = env->GetArrayLength(owners);
        std::vector<jint> links(loadCount);
        std::vector<double> values(9 * size_t(loadCount));
        env->GetIntArrayRegion(owners, 0, loadCount, links.data());
        env->GetDoubleArrayRegion(loads, 0, values.size(), values.data());
        if (env->ExceptionCheck()) {
            return nullptr;
        }
        for (int index = 0; index < loadCount; ++index) {
            requireLink(tree, links[index]);
            for (int component = 0; component < 9; ++component) {
                if (!std::isfinite(values[9 * index + component])) {
                    throw std::invalid_argument("Wrench components must be finite");
                }
            }
        }
        Scratch scratch;
        // Even FK writes the active tree's matrix/world-transform caches.
        // Keep all kinematics, Jacobians and ABA on the same private snapshot.
        auto trial = articulation::inertiaSnapshot(tree);
        trial->forwardKinematics(scratch.rotations, scratch.origins);
        // Evaluate on private physical state: zero-dt ABA still writes feedback
        // and internal flags. This correctness path has no performance claim.
        trial->computeAccelerationsArticulatedBodyAlgorithmMultiDof(
            0, scratch.scalars, scratch.vectors, scratch.matrices, false, false, false);
        const int groupSize = loadCount / groups;
        const int count = 6 + tree.getNumDofs();
        std::vector<double> output;
        output.reserve(std::size_t(groups) * (2 * count + 2));
        for (int group = 0; group < groups; ++group) {
            std::vector<btScalar> aggregate(count, 0);
            std::vector<btScalar> row(count, 0);
            std::vector<btScalar> response(count, 0);
            for (int index = group * groupSize; index < (group + 1) * groupSize; ++index) {
                const double* load = values.data() + 9 * index;
                const auto point = trial->localPosToWorld(links[index], vector(load));
                jacobian(*trial, links[index], point, vector(load + 3), vector(load + 6), row, scratch);
                for (int dof = 0; dof < count; ++dof) {
                    aggregate[dof] += row[dof];
                }
            }
            trial->calcAccelerationDeltasMultiDof(
                aggregate.data(), response.data(), scratch.scalars, scratch.vectors);
            output.insert(output.end(), aggregate.begin(), aggregate.end());
            output.insert(output.end(), response.begin(), response.end());
            double speed = 0;
            double effective = 0;
            for (int dof = 0; dof < count; ++dof) {
                speed += aggregate[dof] * tree.getVelocityVector()[dof];
                effective += aggregate[dof] * response[dof];
            }
            output.push_back(speed);
            output.push_back(effective);
        }
        return result(env, output);
    } catch (const std::exception& error) {
        invalid(env, error.what());
        return nullptr;
    }
}

} // namespace

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyQueries_inspectResponse(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId, jintArray owners, jdoubleArray loads) {
    return inspectRows(env, spaceId, treeId, owners, loads, 1);
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyQueries_inspectSurfaceAxes(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId, jintArray owners, jdoubleArray loads) {
    return inspectRows(env, spaceId, treeId, owners, loads, 3);
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyQueries_inspectDirection(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId, jint link, jdouble x, jdouble y, jdouble z) {
    try {
        auto& tree = admitted(env, spaceId, treeId);
        requireLink(tree, link);
        const double input[] = {x, y, z};
        const auto local = vector(input);
        auto trial = articulation::inertiaSnapshot(tree);
        Scratch scratch;
        trial->forwardKinematics(scratch.rotations, scratch.origins);
        std::vector<double> output;
        append(output, trial->localDirToWorld(link, local));
        return result(env, output);
    } catch (const std::exception& error) {
        invalid(env, error.what());
        return nullptr;
    }
}
