#include "jmePhysicsSpace.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "finite_capture.h"
#include "implicit_spring.h"
#include "swept_prismatic_limit.h"
#include <memory>

namespace {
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
    for (int i = 0; i < world.getNumMultiBodyConstraints(); ++i) {
        auto* constraint = world.getMultiBodyConstraint(i);
        if (reinterpret_cast<jlong>(constraint) == id) return *constraint;
    }
    throw std::invalid_argument("Constraint is no longer installed");
}

void fail(JNIEnv* env, const std::exception& error) {
    env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"), error.what());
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
        world.addMultiBodyConstraint(constraint.get());
        return reinterpret_cast<jlong>(constraint.release());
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
        world.addMultiBodyConstraint(stop.get());
        return reinterpret_cast<jlong>(stop.release());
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
        env->GetIntArrayRegion(links, 0, 3, anchor.centerLinks.data());
        if (env->ExceptionCheck()) return;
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

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MultiBodyAttachment_remove(
    JNIEnv* env, jclass, jlong spaceId, jlong id) {
    try {
        auto& world = worldOnOwner(env, spaceId);
        auto& item = installed(world, id);
        world.removeMultiBodyConstraint(&item);
        delete &item;
    } catch (const std::exception& error) {
        fail(env, error);
    }
}
