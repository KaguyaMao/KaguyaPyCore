#include "BulletCollision/CollisionShapes/btBoxShape.h"
#include "material_span_shape.h"
#include "jmePhysicsSpace.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include <memory>

namespace {
using material_surface::MaterialShape;

btMultiBodyDynamicsWorld& owner(JNIEnv* env, jlong spaceId) {
    auto* space = reinterpret_cast<jmePhysicsSpace*>(spaceId);
    if (!space || space->getCreateEnv() != env) throw std::logic_error("Material owner thread mismatch");
    auto* world = dynamic_cast<btMultiBodyDynamicsWorld*>(space->getDynamicsWorld());
    if (!world) throw std::logic_error("Expected a multibody world");
    return *world;
}

btMultiBodyLinkCollider& admitted(btMultiBodyDynamicsWorld& world, jlong bodyId) {
    for (int i = 0; i < world.getNumCollisionObjects(); ++i) {
        auto* object = world.getCollisionObjectArray()[i];
        if (reinterpret_cast<jlong>(object) != bodyId) continue;
        auto* carrier = btMultiBodyLinkCollider::upcast(object);
        if (carrier) return *carrier;
    }
    throw std::logic_error("Material collider is not admitted");
}

void fail(JNIEnv* env, const std::exception& error) {
    env->ThrowNew(env->FindClass("java/lang/IllegalStateException"), error.what());
}

MaterialShape& installedMaterial(btMultiBodyDynamicsWorld& world, jlong body, jlong shapeId) {
    auto* shape = admitted(world, body).getCollisionShape();
    auto* material = dynamic_cast<MaterialShape*>(shape);
    if (!material || reinterpret_cast<jlong>(shape) != shapeId) {
        throw std::logic_error("Expected the installed material span");
    }
    return *material;
}

jlong createSpan(JNIEnv* env, jlong spaceId, jlong bodyId, jint a, jint b, jint director,
                 jdoubleArray input, std::optional<material_surface::AdjacentSpan> adjacent,
                 std::optional<material_surface::CreaseCoordinates> crease = std::nullopt) {
    try {
        auto& world = owner(env, spaceId);
        auto& carrier = admitted(world, bodyId);
        if (!input || env->GetArrayLength(input) != 11 || dynamic_cast<MaterialShape*>(carrier.getCollisionShape())) {
            throw std::invalid_argument("Expected an unbound material collider and two section dimensions");
        }
        jdouble v[11];
        env->GetDoubleArrayRegion(input, 0, 11, v);
        if (env->ExceptionCheck()) return 0;
        world.forwardKinematics();
        if (std::getenv("SPARK_ARTICULATION_TRACE")) {
            auto* tree = carrier.m_multiBody;
            const auto pose = material_surface::spanCarrierPose(*tree, carrier.m_link);
            std::fprintf(stderr, "material_bind carrierY=%.12g fkY=%.12g\n",
                         carrier.getWorldTransform().getOrigin().y(), pose.getOrigin().y());
        }
        auto shape = std::make_unique<MaterialShape>(carrier, material_surface::OwnerPoint{a, {v[0], v[1], v[2]}},
            material_surface::OwnerPoint{b, {v[3], v[4], v[5]}}, director, btVector3(v[6], v[7], v[8]),
            v[9], v[10], adjacent, crease);
        shape->spanHull().refresh(world);
        return reinterpret_cast<jlong>(shape.release());
    } catch (const std::exception& error) {
        fail(env, error);
        return 0;
    }
}
}

extern "C" JNIEXPORT jlong JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MaterialSpanShape_create(
    JNIEnv* env, jclass, jlong spaceId, jlong bodyId, jint a, jint b, jint director, jdoubleArray input) {
    return createSpan(env, spaceId, bodyId, a, b, director, input, std::nullopt);
}

extern "C" JNIEXPORT jlong JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MaterialSpanShape_createFoldSpan(
    JNIEnv* env, jclass, jlong spaceId, jlong bodyId, jint a, jint b, jint director, jdoubleArray input,
    jint neighbor, jdouble x, jdouble y, jdouble z, jboolean atStart, jint peerLink) {
    material_surface::AdjacentSpan adjacent{{neighbor, {x, y, z}}, atStart != 0, peerLink};
    return createSpan(env, spaceId, bodyId, a, b, director, input, adjacent);
}

// One span of a pair whose crease is interpolated between the pair's outer points.
extern "C" JNIEXPORT jlong JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MaterialSpanShape_createCreaseSpan(
    JNIEnv* env, jclass, jlong spaceId, jlong bodyId, jint a, jint b, jint director, jdoubleArray input,
    jint neighbor, jdouble x, jdouble y, jdouble z, jboolean atStart, jint peerLink, jdouble fraction, jdouble height) {
    material_surface::AdjacentSpan adjacent{{neighbor, {x, y, z}}, atStart != 0, peerLink};
    return createSpan(env, spaceId, bodyId, a, b, director, input, adjacent,
                      material_surface::CreaseCoordinates{fraction, height});
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MaterialSpanShape_configureContactMotion(
    JNIEnv* env, jclass, jlong spaceId, jlong carrierId, jlong shapeId,
    jlong peerCarrierId, jlong peerShapeId, jboolean enabled, jdouble x, jdouble y, jdouble z, jdouble frictionLimit) {
    try {
        auto& world = owner(env, spaceId);
        auto& span = installedMaterial(world, carrierId, shapeId);
        auto* peer = peerCarrierId ? &installedMaterial(world, peerCarrierId, peerShapeId) : nullptr;
        std::optional<material_surface::ContactMotion> motion;
        if (enabled) {
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
                !std::isfinite(frictionLimit) || frictionLimit < 0) {
                throw std::invalid_argument("Expected a finite tangential target and nonnegative friction limit");
            }
            motion = material_surface::ContactMotion{btVector3(x, y, z), frictionLimit};
        }
        span.setContactMotion(motion);
        if (peer) {
            peer->setContactMotion(motion);
        }
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

// Move an interpolated crease between steps: both spans take the same coordinates and
// their installed hulls are refreshed together, independently of listener order.
extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MaterialSpanShape_setPairCrease(
    JNIEnv* env, jclass, jlong spaceId, jlong carrierA, jlong shapeA, jlong carrierB, jlong shapeB,
    jdouble fraction, jdouble height) {
    try {
        auto& world = owner(env, spaceId);
        auto& a = installedMaterial(world, carrierA, shapeA);
        auto& b = installedMaterial(world, carrierB, shapeB);
        if (!a.hasInterpolatedCrease() || !b.hasInterpolatedCrease()) {
            throw std::logic_error("Expected a fold pair with an interpolated crease");
        }
        const material_surface::CreaseCoordinates coordinates{fraction, height};
        material_surface::validateCrease(coordinates);
        const auto previousA = *a.creaseCoordinates();
        const auto previousB = *b.creaseCoordinates();
        try {
            a.setCrease(coordinates);
            b.setCrease(coordinates);
            // The hull transaction checks both frames and their witnesses before committing.
            a.spanHull().refreshPair(world, b.spanHull());
        } catch (...) {
            a.setCrease(previousA);
            b.setCrease(previousB);
            throw;
        }
    } catch (const std::domain_error& error) {
        auto type = env->FindClass(
            "cn/solarmoon/spark_core/physics/articulation/MaterialSpanShape$FoldPair$CreaseRejectedException");
        if (type) {
            env->ThrowNew(type, error.what());
        }
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MaterialSpanShape_readCreasePoint(
    JNIEnv* env, jclass, jlong spaceId, jlong bodyId, jlong shapeId, jdoubleArray output) {
    try {
        auto& world = owner(env, spaceId);
        auto& material = installedMaterial(world, bodyId, shapeId);
        if (!output || env->GetArrayLength(output) != 3) throw std::invalid_argument("Expected three output values");
        const auto point = material.creasePoint(*admitted(world, bodyId).m_multiBody);
        const jdouble values[3] = {double(point.x()), double(point.y()), double(point.z())};
        env->SetDoubleArrayRegion(output, 0, 3, values);
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MaterialSpanShape_refreshPair(
    JNIEnv* env, jclass, jlong spaceId, jlong carrierA, jlong shapeA, jlong carrierB, jlong shapeB) {
    try {
        auto& world = owner(env, spaceId);
        auto& a = installedMaterial(world, carrierA, shapeA);
        auto& b = installedMaterial(world, carrierB, shapeB);
        a.spanHull().refreshPair(world, b.spanHull());
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

extern "C" JNIEXPORT jdouble JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MaterialSpanShape_readPointSeparation(
    JNIEnv* env, jclass, jlong spaceId, jlong bodyId, jlong shapeId,
    jdouble x, jdouble y, jdouble z, jdouble radius) {
    try {
        auto& world = owner(env, spaceId);
        auto& material = installedMaterial(world, bodyId, shapeId);
        const auto separation = material.spanHull().pointSeparation(btVector3(x, y, z), radius);
        return separation.value_or(std::numeric_limits<jdouble>::infinity());
    } catch (const std::exception& error) {
        fail(env, error);
        return 0;
    }
}

extern "C" JNIEXPORT void JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_MaterialSpanShape_refresh(
    JNIEnv* env, jclass, jlong spaceId, jlong bodyId, jlong shapeId, jboolean changed) {
    try {
        auto& world = owner(env, spaceId);
        auto& carrier = admitted(world, bodyId);
        if (reinterpret_cast<jlong>(carrier.getCollisionShape()) != shapeId) {
            throw std::logic_error("Installed Java and Bullet material shapes differ");
        }
        if (changed) {
            auto& tree = *carrier.m_multiBody;
            const auto pose = material_surface::spanCarrierPose(tree, carrier.m_link);
            carrier.setWorldTransform(pose);
            carrier.setInterpolationWorldTransform(pose);
            world.refreshBroadphaseProxy(&carrier);
        }
        if (auto* shape = dynamic_cast<MaterialShape*>(carrier.getCollisionShape())) {
            shape->spanHull().refresh(world);
        }
    } catch (const std::exception& error) {
        fail(env, error);
    }
}

extern "C" JNIEXPORT jlong JNICALL
Java_cn_solarmoon_spark_1core_physics_articulation_ExactBoxShape_create(JNIEnv* env, jclass, jdouble x, jdouble y, jdouble z) {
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
