// Generic queries only. No solver replacement, integration or installed impulses.
#include "jmePhysicsSpace.h"
#include "BulletCollision/NarrowPhaseCollision/btManifoldPoint.h"
#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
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

struct QueryBuffers {
    std::vector<double> doubles;
    std::vector<int> chain;
    std::vector<btVector3> angular;
    std::vector<btVector3> linear;
    std::vector<btQuaternion> worldToLocal;
    std::vector<btVector3> worldOrigins;
    std::vector<jlong> bodyIds;
};

thread_local QueryBuffers queryBuffers;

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

jdoubleArray result(JNIEnv* env, const double* data, size_t count) {
    for (size_t i = 0; i < count; ++i) {
        if (!std::isfinite(data[i])) {
            throw std::invalid_argument("Nonfinite multibody query result");
        }
    }
    auto output = env->NewDoubleArray(static_cast<jsize>(count));
    if (output && count > 0) {
        env->SetDoubleArrayRegion(output, 0, static_cast<jsize>(count), data);
    }
    return output;
}

jdoubleArray result(JNIEnv* env, const std::vector<double>& values) {
    return result(env, values.data(), values.size());
}

void append(std::vector<double>& values, const btVector3& vector) {
    values.push_back(vector[0]);
    values.push_back(vector[1]);
    values.push_back(vector[2]);
}

// Compute local-frame (omega, vel) of a single link along its ancestor chain only,
// matching btMultiBody::compTreeLinkVelocities without mutating the live tree or
// cloning a btMultiBody on the heap.
void computeLinkLocalVelocity(const btMultiBody& tree, int targetLink, btVector3& outOmega, btVector3& outVel) {
    const btQuaternion& baseRot = tree.getWorldToBaseRot();
    btVector3 curOmega = quatRotate(baseRot, tree.getBaseOmega());
    btVector3 curVel = quatRotate(baseRot, tree.getBaseVel());
    if (targetLink < 0) {
        outOmega = curOmega;
        outVel = curVel;
        return;
    }
    auto& chain = queryBuffers.chain;
    chain.clear();
    for (int cursor = targetLink; cursor != -1; cursor = tree.getParent(cursor)) {
        chain.push_back(cursor);
    }
    for (int idx = static_cast<int>(chain.size()) - 1; idx >= 0; --idx) {
        const int linkIdx = chain[idx];
        const btMultibodyLink& link = tree.getLink(linkIdx);
        btVector3 nextOmega;
        btVector3 nextVel;
        btMultiBody::spatialTransform(btMatrix3x3(link.m_cachedRotParentToThis),
                                      link.m_cachedRVector,
                                      curOmega,
                                      curVel,
                                      nextOmega,
                                      nextVel);
        const btScalar* jointVel = tree.getJointVelMultiDof(linkIdx);
        for (int dof = 0; dof < link.m_dofCount; ++dof) {
            nextOmega += jointVel[dof] * link.getAxisTop(dof);
            nextVel += jointVel[dof] * link.getAxisBottom(dof);
        }
        curOmega = nextOmega;
        curVel = nextVel;
    }
    outOmega = curOmega;
    outVel = curVel;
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
        const auto pos = first ? point.getPositionWorldOnA() : point.getPositionWorldOnB();
        const double values[10] = {
            pos[0], pos[1], pos[2],
            normal[0], normal[1], normal[2],
            impulse[0], impulse[1], impulse[2],
            point.m_appliedImpulse
        };
        return result(env, values, 10);
    } catch (const std::exception& error) {
        invalid(env, error.what());
        return nullptr;
    }
}

// Single-JNI read of both witness points, normal on B (reaction on A), total impulse on A,
// and normal impulse. Eliminates repeated per-side JNI crossings during contact publication.
extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_body_ContactSnapshotKt_readDoubleManifoldPointBoth(
    JNIEnv* env, jclass, jlong pointId) {
    try {
        if (sizeof(btScalar) != sizeof(jdouble) || !pointId) {
            throw std::invalid_argument("Expected a live double-precision manifold point");
        }
        const auto& point = *reinterpret_cast<const btManifoldPoint*>(pointId);
        const auto& normal = point.m_normalWorldOnB;
        auto impulse = normal * point.m_appliedImpulse;
        if (point.m_appliedImpulseLateral1 != 0) {
            impulse += point.m_appliedImpulseLateral1 * point.m_lateralFrictionDir1;
        }
        if (point.m_appliedImpulseLateral2 != 0) {
            impulse += point.m_appliedImpulseLateral2 * point.m_lateralFrictionDir2;
        }
        const auto& posA = point.getPositionWorldOnA();
        const auto& posB = point.getPositionWorldOnB();
        const double values[13] = {
            posA[0], posA[1], posA[2],
            posB[0], posB[1], posB[2],
            normal[0], normal[1], normal[2],
            impulse[0], impulse[1], impulse[2],
            point.m_appliedImpulse
        };
        return result(env, values, 13);
    } catch (const std::exception& error) {
        invalid(env, error.what());
        return nullptr;
    }
}

// Zero-allocation read of a btMultiBodyLinkCollider's double-precision world CoM position,
// world linear velocity, and world angular velocity into a caller-owned length-9 buffer.
extern "C" JNIEXPORT jboolean JNICALL
Java_cn_solarmoon_spark_1core_physics_body_ContactSnapshotKt_readMultiBodyColliderMotion(
    JNIEnv* env, jclass, jlong colliderId, jdoubleArray out9) {
    try {
        if (sizeof(btScalar) != sizeof(jdouble) || !colliderId || !out9 || env->GetArrayLength(out9) < 9) {
            return JNI_FALSE;
        }
        const auto* collider = reinterpret_cast<const btMultiBodyLinkCollider*>(colliderId);
        const btMultiBody* tree = collider->m_multiBody;
        if (!tree) {
            return JNI_FALSE;
        }
        const int link = collider->m_link;
        if (link < -1 || link >= tree->getNumLinks()) {
            return JNI_FALSE;
        }
        const btVector3 origin = link < 0
            ? tree->getBasePos()
            : tree->localPosToWorld(link, btVector3(0, 0, 0));
        btVector3 localOmega;
        btVector3 localLinear;
        computeLinkLocalVelocity(*tree, link, localOmega, localLinear);
        const btVector3 omega = link < 0 ? tree->getBaseOmega() : tree->localDirToWorld(link, localOmega);
        const btVector3 linear = link < 0 ? tree->getBaseVel() : tree->localDirToWorld(link, localLinear);
        const double values[9] = {
            origin[0], origin[1], origin[2],
            linear[0], linear[1], linear[2],
            omega[0], omega[1], omega[2]
        };
        for (int i = 0; i < 9; ++i) {
            if (!std::isfinite(values[i])) {
                return JNI_FALSE;
            }
        }
        env->SetDoubleArrayRegion(out9, 0, 9, values);
        return env->ExceptionCheck() ? JNI_FALSE : JNI_TRUE;
    } catch (...) {
        return JNI_FALSE;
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
        return result(env, velocity, static_cast<size_t>(6 + tree.getNumDofs()));
    } catch (const std::exception& error) {
        invalid(env, error.what());
        return nullptr;
    }
}

namespace {

// Per-link 1-DOF joint coordinate (position or velocity). Fixed links report 0; for multi-DOF joints the
// first component is returned. Units: m or rad for positions, m/s or rad/s for velocities.
jdoubleArray readJointCoordinates(JNIEnv* env, jlong spaceId, jlong treeId, bool velocity) {
    try {
        const auto& tree = admitted(env, spaceId, treeId);
        const int numLinks = tree.getNumLinks();
        auto& values = queryBuffers.doubles;
        values.assign(static_cast<size_t>(numLinks), 0.0);
        for (int link = 0; link < numLinks; ++link) {
            if (tree.getLink(link).m_dofCount < 1) continue;
            values[link] = velocity ? tree.getJointVelMultiDof(link)[0] : tree.getJointPosMultiDof(link)[0];
        }
        return result(env, values);
    } catch (const std::exception& error) {
        invalid(env, error.what());
        return nullptr;
    }
}

} // namespace

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyQueries_inspectJointPositions(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId) {
    return readJointCoordinates(env, spaceId, treeId, false);
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyQueries_inspectJointVelocities(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId) {
    return readJointCoordinates(env, spaceId, treeId, true);
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyQueries_inspectLinkMotions(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId) {
    try {
        const auto& tree = admitted(env, spaceId, treeId);
        const int numLinks = tree.getNumLinks();
        const int count = numLinks + 1;
        auto& linear = queryBuffers.linear;
        auto& angular = queryBuffers.angular;
        auto& worldToLocal = queryBuffers.worldToLocal;
        linear.resize(static_cast<size_t>(count));
        angular.resize(static_cast<size_t>(count));
        worldToLocal.resize(static_cast<size_t>(count));
        tree.compTreeLinkVelocities(angular.data(), linear.data());
        worldToLocal[0] = tree.getWorldToBaseRot();
        auto& values = queryBuffers.doubles;
        values.clear();
        values.reserve(static_cast<size_t>(count) * 6);
        append(values, tree.getBaseVel());
        append(values, tree.getBaseOmega());
        for (int link = 0; link < numLinks; ++link) {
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

// Single-JNI read-only full-tree kinematics snapshot. Zero btMultiBody heap clones, zero live-tree writes.
// Layout:
//   For bodyIndex in [0 .. numLinks] (0 = base, link + 1 = link): 17 doubles:
//     [0..2]   worldPos (m)
//     [3..6]   localToWorld quaternion (x, y, z, w)
//     [7..9]   linearVelWorld (m/s)
//     [10..12] angularVelWorld (rad/s)
//     [13]     mass (kg)
//     [14..16] localInertia (kg*m^2)
//   Followed by numLinks jointPositions (m or rad, 0 for fixed links)
//   Followed by numLinks jointVelocities (m/s or rad/s, 0 for fixed links)
extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyQueries_inspectTreeKinematics(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId) {
    try {
        const auto& tree = admitted(env, spaceId, treeId);
        const int numLinks = tree.getNumLinks();
        const int count = numLinks + 1;
        auto& linear = queryBuffers.linear;
        auto& angular = queryBuffers.angular;
        auto& worldToLocal = queryBuffers.worldToLocal;
        auto& worldOrigins = queryBuffers.worldOrigins;
        linear.resize(static_cast<size_t>(count));
        angular.resize(static_cast<size_t>(count));
        worldToLocal.resize(static_cast<size_t>(count));
        worldOrigins.resize(static_cast<size_t>(count));

        tree.compTreeLinkVelocities(angular.data(), linear.data());
        worldToLocal[0] = tree.getWorldToBaseRot();
        worldOrigins[0] = tree.getBasePos();
        for (int link = 0; link < numLinks; ++link) {
            const int index = link + 1;
            const int parent = tree.getParent(link) + 1;
            worldToLocal[index] = tree.getParentToLocalRot(link) * worldToLocal[parent];
            const auto localToWorld = worldToLocal[index].inverse();
            worldOrigins[index] = worldOrigins[parent] + quatRotate(localToWorld, tree.getRVector(link));
        }

        auto& values = queryBuffers.doubles;
        values.clear();
        values.reserve(static_cast<size_t>(count) * 17 + static_cast<size_t>(numLinks) * 2);

        // Base (index 0)
        {
            const auto baseLocalToWorld = worldToLocal[0].inverse();
            append(values, worldOrigins[0]);
            values.push_back(baseLocalToWorld.x());
            values.push_back(baseLocalToWorld.y());
            values.push_back(baseLocalToWorld.z());
            values.push_back(baseLocalToWorld.w());
            append(values, tree.getBaseVel());
            append(values, tree.getBaseOmega());
            values.push_back(tree.getBaseMass());
            append(values, tree.getBaseInertia());
        }
        // Links (index 1..numLinks)
        for (int link = 0; link < numLinks; ++link) {
            const int index = link + 1;
            const auto localToWorld = worldToLocal[index].inverse();
            append(values, worldOrigins[index]);
            values.push_back(localToWorld.x());
            values.push_back(localToWorld.y());
            values.push_back(localToWorld.z());
            values.push_back(localToWorld.w());
            append(values, quatRotate(localToWorld, linear[index]));
            append(values, quatRotate(localToWorld, angular[index]));
            values.push_back(tree.getLinkMass(link));
            append(values, tree.getLinkInertia(link));
        }
        for (int link = 0; link < numLinks; ++link) {
            values.push_back(tree.getLink(link).m_dofCount < 1 ? 0.0 : tree.getJointPosMultiDof(link)[0]);
        }
        for (int link = 0; link < numLinks; ++link) {
            values.push_back(tree.getLink(link).m_dofCount < 1 ? 0.0 : tree.getJointVelMultiDof(link)[0]);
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
        const auto& tree = admitted(env, spaceId, treeId);
        requireLink(tree, link);
        const double coordinates[] = {x, y, z};
        const auto local = vector(coordinates);
        // Read-only const queries on the live tree: Bullet's localPosToWorld, localDirToWorld,
        // and link m_cachedRotParentToThis/m_cachedRVector are kept up to date by setup,
        // setJointPosMultiDof, and stepPositionsMultiDof without cloning btMultiBody.
        const auto point = tree.localPosToWorld(link, local);
        btVector3 localOmega;
        btVector3 localLinear;
        computeLinkLocalVelocity(tree, link, localOmega, localLinear);
        const auto omega = link == -1 ? tree.getBaseOmega() : tree.localDirToWorld(link, localOmega);
        const auto comVel = link == -1 ? tree.getBaseVel() : tree.localDirToWorld(link, localLinear);
        const auto velocity = (x == 0.0 && y == 0.0 && z == 0.0)
            ? comVel
            : comVel + omega.cross(tree.localDirToWorld(link, local));
        const double mass = link == -1 ? tree.getBaseMass() : tree.getLinkMass(link);
        const auto& inertia = link == -1 ? tree.getBaseInertia() : tree.getLinkInertia(link);
        const double values[13] = {
            point[0], point[1], point[2],
            velocity[0], velocity[1], velocity[2],
            omega[0], omega[1], omega[2],
            mass,
            inertia[0], inertia[1], inertia[2]
        };
        return result(env, values, 13);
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

extern "C" JNIEXPORT jboolean JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyQueries_inspectAwake(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId) {
    try {
        const auto& tree = admitted(env, spaceId, treeId);
        return tree.isAwake() ? JNI_TRUE : JNI_FALSE;
    } catch (const std::exception& error) {
        invalid(env, error.what());
        return JNI_TRUE;
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyQueries_wakeUpTree(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId) {
    try {
        auto& tree = admitted(env, spaceId, treeId);
        tree.wakeUp();
        if (auto* base = tree.getBaseCollider()) {
            base->activate(true);
        }
        for (int link = 0; link < tree.getNumLinks(); ++link) {
            if (auto* collider = tree.getLinkCollider(link)) {
                collider->activate(true);
            }
        }
    } catch (const std::exception& error) {
        invalid(env, error.what());
    }
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyQueries_inspectDirection(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId, jint link, jdouble x, jdouble y, jdouble z) {
    try {
        const auto& tree = admitted(env, spaceId, treeId);
        requireLink(tree, link);
        const double input[] = {x, y, z};
        const auto local = vector(input);
        const auto dir = tree.localDirToWorld(link, local);
        const double values[3] = {dir[0], dir[1], dir[2]};
        return result(env, values, 3);
    } catch (const std::exception& error) {
        invalid(env, error.what());
        return nullptr;
    }
}
