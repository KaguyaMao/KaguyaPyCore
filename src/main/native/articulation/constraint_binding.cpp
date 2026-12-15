#include "jmePhysicsSpace.h"
#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "finite_capture.h"
#include "implicit_spring.h"
#include "inertia_snapshot.h"
#include "swept_prismatic_limit.h"
#include "weighted_row.h"
#include <cmath>
#include <memory>
#include <unordered_map>
#include <vector>

namespace {
struct ConstraintSlot {
    btMultiBodyConstraint* ptr = nullptr;
    int hint = -1;
};

struct BindingScratch {
    std::unordered_map<const btMultiBodyDynamicsWorld*, std::unordered_map<jlong, ConstraintSlot>> installedByWorld;
    std::vector<jint> links;
    std::vector<jdouble> weights;
    std::vector<jdouble> points;
};

thread_local BindingScratch bindingScratch;

void registerInstalled(const btMultiBodyDynamicsWorld& world, btMultiBodyConstraint* constraint, int hint) {
    bindingScratch.installedByWorld[&world][reinterpret_cast<jlong>(constraint)] = {constraint, hint};
}

void unregisterInstalled(const btMultiBodyDynamicsWorld& world, jlong id) {
    auto wIt = bindingScratch.installedByWorld.find(&world);
    if (wIt != bindingScratch.installedByWorld.end()) {
        wIt->second.erase(id);
        if (wIt->second.empty()) {
            bindingScratch.installedByWorld.erase(wIt);
        }
    }
}

btMultiBodyDynamicsWorld& worldOnOwner(JNIEnv* env, jlong id) {
    auto* space = reinterpret_cast<jmePhysicsSpace*>(id);
    if (!space || space->getCreateEnv() != env) throw std::invalid_argument("Constraint requires world creation thread");
    auto* world = dynamic_cast<btMultiBodyDynamicsWorld*>(space->getDynamicsWorld());
    if (!world) throw std::invalid_argument("Multibody world required");
    return *world;
}

btMultiBody& admittedTree(btMultiBodyDynamicsWorld& world, jlong id, jint link) {
    for (int i = 0; i < world.getNumMultibodies(); ++i) {
        auto* tree = world.getMultiBody(i);
        if (reinterpret_cast<jlong>(tree) == id && link >= -1 && link < tree->getNumLinks()) return *tree;
    }
    throw std::invalid_argument("Constraint owner is outside this world or link range");
}

btRigidBody& admittedRigid(btMultiBodyDynamicsWorld& world, jlong id) {
    for (int i = 0; i < world.getNumCollisionObjects(); ++i) {
        auto* object = world.getCollisionObjectArray()[i];
        if (reinterpret_cast<jlong>(object) != id) continue;
        if (auto* body = btRigidBody::upcast(object)) return *body;
    }
    throw std::invalid_argument("Capture anchor is outside this world");
}

btMultiBodyConstraint& installed(btMultiBodyDynamicsWorld& world, jlong id) {
    const int count = world.getNumMultiBodyConstraints();
    auto wIt = bindingScratch.installedByWorld.find(&world);
    if (wIt != bindingScratch.installedByWorld.end()) {
        auto cIt = wIt->second.find(id);
        if (cIt != wIt->second.end()) {
            const int hint = cIt->second.hint;
            if (hint >= 0 && hint < count && world.getMultiBodyConstraint(hint) == cIt->second.ptr) {
                return *cIt->second.ptr;
            }
            for (int i = 0; i < count; ++i) {
                auto* constraint = world.getMultiBodyConstraint(i);
                if (reinterpret_cast<jlong>(constraint) == id) {
                    cIt->second.hint = i;
                    return *constraint;
                }
            }
            wIt->second.erase(cIt);
            if (wIt->second.empty()) {
                bindingScratch.installedByWorld.erase(wIt);
            }
            throw std::invalid_argument("Constraint is no longer installed");
        }
    }
    for (int i = 0; i < count; ++i) {
        auto* constraint = world.getMultiBodyConstraint(i);
        if (reinterpret_cast<jlong>(constraint) == id) {
            registerInstalled(world, constraint, i);
            return *constraint;
        }
    }
    throw std::invalid_argument("Constraint is no longer installed");
}

void fail(JNIEnv* env, const std::exception& error) {
    env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"), error.what());
}

// Installs a stock 1-DOF limit. `prismaticOnly` keeps the pre-2026-12-02 contract of
// createSimpleTravel (linear suspension travel) while createJointLimit accepts revolute joints.
jlong installJointLimit(JNIEnv* env, jlong spaceId, jlong treeId, jint link, jdouble lower, jdouble upper,
                        jdouble maxImpulse, bool prismaticOnly) {
    try {
        auto& world = worldOnOwner(env, spaceId);
        auto& tree = admittedTree(world, treeId, link);
        if (link < 0 || !std::isfinite(lower) || !std::isfinite(upper) || !(lower < upper) ||
            !std::isfinite(maxImpulse) || !(maxImpulse > 0)) {
            throw std::invalid_argument("Expected finite ordered travel and positive impulse bound");
        }
        if (prismaticOnly && tree.getLink(link).m_jointType != btMultibodyLink::ePrismatic) {
            throw std::invalid_argument("Simple prismatic limit requires an ordered prismatic travel interval");
        }
        auto stop = std::make_unique<SimpleJointLimit>(&tree, link, lower, upper);
        stop->setMaxAppliedImpulse(maxImpulse);
        stop->finalizeMultiDof();
        for (int row = 0; row < stop->getNumRows(); ++row) {
            stop->internalSetAppliedImpulse(row, 0);
        }
        const int hint = world.getNumMultiBodyConstraints();
        world.addMultiBodyConstraint(stop.get());
        auto* raw = stop.release();
        registerInstalled(world, raw, hint);
        return reinterpret_cast<jlong>(raw);
    } catch (const std::exception& error) {
        fail(env, error);
        return 0;
    }
}

// Applies `multiplier * M^-1 * J^T` to the live tree's real velocity buffer, where `jac` is built on a
// private inertia snapshot. The snapshot keeps the live tree's accumulated external loads and cached
// solver state untouched, and its articulated inertia is exact even before the first stepSimulation().
// `fillJacobian` receives the snapshot (after forward kinematics) and the generalized row to fill.
template <typename FillJacobian>
void applyGeneralizedImpulse(btMultiBody& tree, btScalar multiplier, FillJacobian fillJacobian) {
    auto trial = articulation::inertiaSnapshot(tree);
    btAlignedObjectArray<btQuaternion> rotations;
    btAlignedObjectArray<btVector3> origins;
    btAlignedObjectArray<btScalar> scalars;
    btAlignedObjectArray<btVector3> vectors;
    btAlignedObjectArray<btMatrix3x3> matrices;
    trial->forwardKinematics(rotations, origins);
    trial->computeAccelerationsArticulatedBodyAlgorithmMultiDof(0, scalars, vectors, matrices, true, false, false);
    const int count = 6 + tree.getNumDofs();
    std::vector<btScalar> jac(count, btScalar(0));
    std::vector<btScalar> deltaV(count, btScalar(0));
    fillJacobian(*trial, jac, scalars, vectors, matrices);
    trial->calcAccelerationDeltasMultiDof(jac.data(), deltaV.data(), scalars, vectors);
    for (int dof = 0; dof < count; ++dof) {
        if (!std::isfinite(double(deltaV[dof]))) {
            throw std::domain_error("Generalized impulse response is not finite");
        }
    }
    // applyDeltaVeeMultiDof writes m_realBuf immediately; the *2 variant only stages m_deltaV for the solver.
    tree.applyDeltaVeeMultiDof(deltaV.data(), multiplier);
    tree.wakeUp();
    if (auto* base = tree.getBaseCollider()) base->activate(true);
    for (int link = 0; link < tree.getNumLinks(); ++link) {
        if (auto* collider = tree.getLinkCollider(link)) collider->activate(true);
    }
}

jlong createAttachment(JNIEnv* env, jlong spaceId, jlong treeId, jint link,
                       jlong rigidId, jlong anchorTreeId, jint anchorLink, jdoubleArray input) {
    try {
        auto& world = worldOnOwner(env, spaceId);
        auto& tree = admittedTree(world, treeId, link);
        const int count = rigidId || anchorTreeId ? 9 : 4;
        if (!input || env->GetArrayLength(input) != count) throw std::invalid_argument("Invalid attachment definition");
        double values[9];
        env->GetDoubleArrayRegion(input, 0, count, values);
        if (env->ExceptionCheck()) return 0;
        for (int i = 0; i < count; ++i) {
            if (!std::isfinite(values[i])) throw std::invalid_argument("Nonfinite attachment value");
        }
        const double stiffness = values[0];
        const double damping = values[1];
        const double limit = values[2];
        if (stiffness <= 0 || damping < 0 || limit <= 0) throw std::invalid_argument("Invalid spring parameters");
        std::unique_ptr<btMultiBodyConstraint> constraint;
        if (rigidId || anchorTreeId) {
            const btVector3 a(values[3], values[4], values[5]);
            const btVector3 b(values[6], values[7], values[8]);
            std::unique_ptr<FiniteCapture> capture;
            if (anchorTreeId) {
                auto& anchor = admittedTree(world, anchorTreeId, anchorLink);
                capture = std::make_unique<FiniteCapture>(&tree, link, &anchor, anchorLink, a, b);
            } else {
                auto& rigid = admittedRigid(world, rigidId);
                capture = std::make_unique<FiniteCapture>(&tree, link, &rigid, a, b);
            }
            capture->stiffness = stiffness;
            capture->damping = damping;
            capture->setMaxAppliedImpulse(limit);
            constraint = std::move(capture);
        } else {
            if (link < 0 || tree.getLink(link).m_jointType != btMultibodyLink::ePrismatic) {
                throw std::invalid_argument("Linear suspension requires a prismatic link");
            }
            auto spring = std::make_unique<ImplicitSpring>(&tree, link);
            spring->stiffness = stiffness;
            spring->damping = damping;
            spring->maxForce = limit;
            spring->restPosition = values[3];
            spring->finalizeMultiDof();
            constraint = std::move(spring);
        }
        for (int i = 0; i < constraint->getNumRows(); ++i) constraint->internalSetAppliedImpulse(i, 0);
        const int hint = world.getNumMultiBodyConstraints();
        world.addMultiBodyConstraint(constraint.get());
        auto* raw = constraint.release();
        registerInstalled(world, raw, hint);
        return reinterpret_cast<jlong>(raw);
    } catch (const std::exception& error) {
        fail(env, error);
        return 0;
    }
}
}

extern "C" JNIEXPORT jlong JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_createTravel(
        JNIEnv* env, jclass, jlong spaceId, jlong treeId, jint link, jdouble lower, jdouble upper, jdouble maxImpulse) {
    try {
        auto& world = worldOnOwner(env, spaceId);
        auto& tree = admittedTree(world, treeId, link);
        if (link < 0 || !std::isfinite(lower) || !std::isfinite(upper) || !(lower < upper) ||
            !std::isfinite(maxImpulse) || !(maxImpulse > 0)) {
            throw std::invalid_argument("Expected finite ordered travel and positive impulse bound");
        }
        auto stop = std::make_unique<SweptPrismaticLimit>(&tree, link, lower, upper);
        stop->setMaxAppliedImpulse(maxImpulse);
        stop->finalizeMultiDof();
        for (int row = 0; row < stop->getNumRows(); ++row) {
            stop->internalSetAppliedImpulse(row, 0);
        }
        const int hint = world.getNumMultiBodyConstraints();
        world.addMultiBodyConstraint(stop.get());
        auto* raw = stop.release();
        registerInstalled(world, raw, hint);
        return reinterpret_cast<jlong>(raw);
    } catch (const std::exception& error) {
        fail(env, error);
        return 0;
    }
}

extern "C" JNIEXPORT jlong JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_create(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId, jint link, jlong rigidId, jdoubleArray input) {
    return createAttachment(env, spaceId, treeId, link, rigidId, 0, -1, input);
}

extern "C" JNIEXPORT jlong JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_createTreeCapture(
    JNIEnv* env, jclass, jlong spaceId, jlong treeId, jint link, jlong anchorId, jint anchorLink, jdoubleArray input) {
    return createAttachment(env, spaceId, treeId, link, 0, anchorId, anchorLink, input);
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_read(
    JNIEnv* env, jclass, jlong spaceId, jlong id) {
    try {
        auto& item = installed(worldOnOwner(env, spaceId), id);
        if (std::getenv("SPARK_ARTICULATION_TRACE")) {
            const auto* tree = item.getMultiBodyA();
            std::fprintf(stderr, "attachment_read link=%d islandA=%d islandB=%d\n",
                         item.getLinkA(), item.getIslandIdA(), item.getIslandIdB());
            for (int link = 0; link < tree->getNumLinks(); ++link) {
                const auto* collider = tree->getLinkCollider(link);
                if (collider) std::fprintf(stderr, "attachment_collider link=%d island=%d\n", link, collider->getIslandTag());
            }
        }
        auto values = env->NewDoubleArray(item.getNumRows());
        if (values) {
            for (int i = 0; i < item.getNumRows(); ++i) {
                const jdouble value = item.getAppliedImpulse(i);
                env->SetDoubleArrayRegion(values, i, 1, &value);
            }
        }
        return values;
    } catch (const std::exception& error) {
        fail(env, error);
        return nullptr;
    }
}

extern "C" JNIEXPORT jdouble JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_readSpringEnergy(
    JNIEnv* env, jclass, jlong spaceId, jlong id) {
    try {
        const auto* spring = dynamic_cast<const ImplicitSpring*>(&installed(worldOnOwner(env, spaceId), id));
        if (!spring) {
            throw std::invalid_argument("Expected a suspension attachment");
        }
        const auto energy = spring->storedEnergy();
        if (!std::isfinite(energy)) {
            throw std::domain_error("Suspension energy is outside the representable range");
        }
        return energy;
    } catch (const std::exception& error) {
        fail(env, error);
        return 0;
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_bindTangent(
    JNIEnv* env, jclass, jlong spaceId, jlong id, jintArray links, jdoubleArray radii) {
    try {
        auto& world = worldOnOwner(env, spaceId);
        auto& capture = dynamic_cast<FiniteCapture&>(installed(world, id));
        auto* tree = capture.getMultiBodyB();
        if (!tree || !links || !radii || env->GetArrayLength(links) != 3 || env->GetArrayLength(radii) != 3) {
            throw std::invalid_argument("Expected three circles on the anchor tree");
        }
        articulation::TangentAnchor anchor;
        anchor.frameLink = capture.getLinkB();
        std::array<jint, 3> rawLinks{};
        env->GetIntArrayRegion(links, 0, 3, rawLinks.data());
        if (env->ExceptionCheck()) return;
        for (size_t i = 0; i < 3; ++i) anchor.centerLinks[i] = static_cast<int>(rawLinks[i]);
        env->GetDoubleArrayRegion(radii, 0, 3, anchor.radii.data());
        if (env->ExceptionCheck()) return;
        for (int link : anchor.centerLinks) {
            if (link < -1 || link >= tree->getNumLinks()) throw std::invalid_argument("Invalid circle owner");
        }
        capture.setTangentAnchor(anchor);
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

extern "C" JNIEXPORT jlong JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_createSimpleTravel(
        JNIEnv* env, jclass, jlong spaceId, jlong treeId, jint link, jdouble lower, jdouble upper, jdouble maxImpulse) {
    return installJointLimit(env, spaceId, treeId, link, lower, upper, maxImpulse, true);
}

extern "C" JNIEXPORT jlong JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_createJointLimit(
        JNIEnv* env, jclass, jlong spaceId, jlong treeId, jint link, jdouble lower, jdouble upper, jdouble maxImpulse) {
    return installJointLimit(env, spaceId, treeId, link, lower, upper, maxImpulse, false);
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_applyJointImpulse(
        JNIEnv* env, jclass, jlong spaceId, jlong treeId, jint link, jdouble impulse) {
    try {
        auto& world = worldOnOwner(env, spaceId);
        auto& tree = admittedTree(world, treeId, link);
        if (!std::isfinite(impulse)) throw std::invalid_argument("Joint impulse must be finite");
        if (link < 0 || tree.getLink(link).m_dofCount != 1) {
            throw std::invalid_argument("Joint impulse requires a 1-DOF link");
        }
        if (std::fabs(impulse) <= 1e-18) return;
        const int offset = 6 + tree.getLink(link).m_dofOffset;
        applyGeneralizedImpulse(tree, btScalar(impulse),
            [offset](btMultiBody&, std::vector<btScalar>& jac, btAlignedObjectArray<btScalar>&,
                     btAlignedObjectArray<btVector3>&, btAlignedObjectArray<btMatrix3x3>&) {
                jac[offset] = btScalar(1);
            });
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_applyPointImpulse(
        JNIEnv* env, jclass, jlong spaceId, jlong treeId, jint link,
        jdouble ix, jdouble iy, jdouble iz, jdouble px, jdouble py, jdouble pz) {
    try {
        auto& world = worldOnOwner(env, spaceId);
        auto& tree = admittedTree(world, treeId, link);
        const double values[] = {ix, iy, iz, px, py, pz};
        for (double value : values) {
            if (!std::isfinite(value)) throw std::invalid_argument("Point impulse inputs must be finite");
        }
        const btVector3 impulse(ix, iy, iz);
        const btScalar magnitude = impulse.length();
        if (magnitude <= btScalar(1e-18)) return;
        const btVector3 direction = impulse / magnitude;
        const btVector3 point(px, py, pz);
        // A linear row has no angular term, so the planar-ancestor angular correction applied to
        // wrench rows in queries.cpp does not contribute and fillContactJacobianMultiDof is exact.
        applyGeneralizedImpulse(tree, magnitude,
            [&](btMultiBody& trial, std::vector<btScalar>& jac, btAlignedObjectArray<btScalar>& scalars,
                btAlignedObjectArray<btVector3>& vectors, btAlignedObjectArray<btMatrix3x3>& matrices) {
                trial.fillContactJacobianMultiDof(link, point, direction, jac.data(), scalars, vectors, matrices);
            });
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

extern "C" JNIEXPORT jlong JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_createWeightedRow(
        JNIEnv* env, jclass, jlong spaceId, jlong treeId) {
    try {
        auto& world = worldOnOwner(env, spaceId);
        auto& tree = admittedTree(world, treeId, -1);
        auto row = std::make_unique<WeightedRow>(&tree);
        const int hint = world.getNumMultiBodyConstraints();
        world.addMultiBodyConstraint(row.get());
        auto* raw = row.release();
        registerInstalled(world, raw, hint);
        return reinterpret_cast<jlong>(raw);
    } catch (const std::exception& error) {
        fail(env, error);
        return 0;
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_updateWeightedJointRow(
        JNIEnv* env, jclass, jlong spaceId, jlong id, jintArray links, jdoubleArray weights,
        jdouble gap, jdouble stiffness, jdouble damping, jdouble lowerImpulse, jdouble upperImpulse,
        jdouble desiredVelocity) {
    try {
        static_assert(sizeof(jint) == sizeof(int), "jint must match int");
        auto& world = worldOnOwner(env, spaceId);
        auto& row = dynamic_cast<WeightedRow&>(installed(world, id));
        if (!links || !weights) {
            throw std::invalid_argument("Weighted joint row requires links and weights arrays");
        }
        const jsize count = env->GetArrayLength(links);
        if (count <= 0 || env->GetArrayLength(weights) != count) {
            throw std::invalid_argument("Weighted joint row links and weights lengths must match and be positive");
        }
        auto& linkValues = bindingScratch.links;
        auto& weightValues = bindingScratch.weights;
        linkValues.resize(static_cast<size_t>(count));
        weightValues.resize(static_cast<size_t>(count));
        env->GetIntArrayRegion(links, 0, count, linkValues.data());
        env->GetDoubleArrayRegion(weights, 0, count, weightValues.data());
        if (env->ExceptionCheck()) return;
        row.configureJoint(reinterpret_cast<const int*>(linkValues.data()), weightValues.data(), static_cast<int>(count),
                           gap, stiffness, damping, lowerImpulse, upperImpulse, desiredVelocity);
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_updateWeightedPointRow(
        JNIEnv* env, jclass, jlong spaceId, jlong id, jintArray links, jdoubleArray pointsWorld,
        jdoubleArray weights, jdouble dirX, jdouble dirY, jdouble dirZ, jdouble gap, jdouble stiffness,
        jdouble damping, jdouble lowerImpulse, jdouble upperImpulse, jdouble desiredVelocity) {
    try {
        static_assert(sizeof(jint) == sizeof(int), "jint must match int");
        auto& world = worldOnOwner(env, spaceId);
        auto& row = dynamic_cast<WeightedRow&>(installed(world, id));
        if (!links || !pointsWorld || !weights) {
            throw std::invalid_argument("Weighted point row requires links, points and weights arrays");
        }
        const jsize count = env->GetArrayLength(links);
        if (count <= 0 || env->GetArrayLength(weights) != count || env->GetArrayLength(pointsWorld) != count * 3) {
            throw std::invalid_argument("Weighted point row array lengths do not match");
        }
        auto& linkValues = bindingScratch.links;
        auto& pointValues = bindingScratch.points;
        auto& weightValues = bindingScratch.weights;
        linkValues.resize(static_cast<size_t>(count));
        pointValues.resize(static_cast<size_t>(count) * 3);
        weightValues.resize(static_cast<size_t>(count));
        env->GetIntArrayRegion(links, 0, count, linkValues.data());
        env->GetDoubleArrayRegion(pointsWorld, 0, count * 3, pointValues.data());
        env->GetDoubleArrayRegion(weights, 0, count, weightValues.data());
        if (env->ExceptionCheck()) return;
        row.configurePoints(reinterpret_cast<const int*>(linkValues.data()), pointValues.data(), weightValues.data(), static_cast<int>(count),
                            btVector3(btScalar(dirX), btScalar(dirY), btScalar(dirZ)),
                            gap, stiffness, damping, lowerImpulse, upperImpulse, desiredVelocity);
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_configureGroup(
        JNIEnv* env, jclass, jlong spaceId, jlong id, jintArray links, jdouble budget,
        jdouble longitudinal, jdouble lateral) {
    try {
        auto& world = worldOnOwner(env, spaceId);
        auto& row = dynamic_cast<WeightedRow&>(installed(world, id));
        if (!links) throw std::invalid_argument("Contact link array required");
        const int count = env->GetArrayLength(links);
        auto& indices = bindingScratch.links;
        indices.resize(count);
        if (count) env->GetIntArrayRegion(links, 0, count, indices.data());
        if (env->ExceptionCheck()) return;
        std::vector<int> linkIds(static_cast<size_t>(count));
        for (int i = 0; i < count; ++i) linkIds[static_cast<size_t>(i)] = static_cast<int>(indices[i]);
        row.configureGroup(linkIds.data(), count, budget, longitudinal, lateral);
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_passiveFrame(
        JNIEnv* env, jclass, jlong spaceId, jlong id, jdouble x, jdouble y, jdouble z,
        jdouble minUp, jdouble wallFriction) {
    try {
        auto& world = worldOnOwner(env, spaceId);
        auto& row = dynamic_cast<WeightedRow&>(installed(world, id));
        const btVector3 axle(x, y, z);
        if (!row.group || !std::isfinite(axle.length2()) || !std::isfinite(minUp) ||
            minUp < 0 || minUp > 1 || !std::isfinite(wallFriction) || wallFriction < 0) {
            throw std::invalid_argument("Invalid passive contact frame");
        }
        row.group->passiveAxle = axle;
        row.group->minUp = minUp;
        row.group->wallFriction = wallFriction;
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_driveDirection(
        JNIEnv* env, jclass, jlong spaceId, jlong id, jint driveSign, jdouble rollingRatio) {
    try {
        auto& world = worldOnOwner(env, spaceId);
        auto& row = dynamic_cast<WeightedRow&>(installed(world, id));
        row.setDriveDirection(static_cast<int>(driveSign), rollingRatio);
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_bindPair(
        JNIEnv* env, jclass, jlong spaceId, jlong id, jlong normal, jlong compliant,
        jlong forward, jlong lateral) {
    try {
        auto& world = worldOnOwner(env, spaceId);
        auto row = [&](jlong handle) -> WeightedRow& {
            return dynamic_cast<WeightedRow&>(installed(world, handle));
        };
        row(id).bindPair(row(normal), compliant ? &row(compliant) : nullptr, row(forward), row(lateral));
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_deactivateWeightedRow(
        JNIEnv* env, jclass, jlong spaceId, jlong id) {
    try {
        auto& world = worldOnOwner(env, spaceId);
        auto& row = dynamic_cast<WeightedRow&>(installed(world, id));
        row.deactivate();
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_remove(
    JNIEnv* env, jclass, jlong spaceId, jlong id) {
    try {
        auto& world = worldOnOwner(env, spaceId);
        auto& item = installed(world, id);
        unregisterInstalled(world, id);
        world.removeMultiBodyConstraint(&item);
        delete &item;
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

#ifndef ARTICULATION_LEGACY_D7
extern "C" JNIEXPORT jlong JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_ExactBoxShape_create(
    JNIEnv* env, jclass, jdouble x, jdouble y, jdouble z) {
    try {
        if (!(x > 0 && y > 0 && z > 0 && std::isfinite(x) && std::isfinite(y) && std::isfinite(z))) {
            throw std::invalid_argument("Expected positive finite box half extents");
        }
        auto shape = std::make_unique<btBoxShape>(btVector3(x, y, z));
        shape->setMargin(0);
        return reinterpret_cast<jlong>(shape.release());
    } catch (const std::exception& error) {
        fail(env, error);
        return 0;
    }
}
#endif
