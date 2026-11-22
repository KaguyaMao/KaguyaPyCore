#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "coupled_normals.h"
#include "material_span_hull.h"
#include "../../../main/native/articulation/inertia_snapshot.h"

namespace {
constexpr double dt = 1.0 / 60;
constexpr double gravity = 9.81;
constexpr double tolerance = 1e-8;
const btVector3 zero(0, 0, 0);
const btVector3 up(0, 1, 0);
const btVector3 along(1, 0, 0);

struct ContactReadback {
    btManifoldPoint point;
    bool first;
    btScalar threshold;
    btScalar tip;
};

struct Scene {
    btDefaultCollisionConfiguration configuration;
    btCollisionDispatcher dispatcher{&configuration};
    btDbvtBroadphase broadphase;
    CoupledNormals solver;
    btMultiBodyDynamicsWorld world{&dispatcher, &broadphase, &solver, &configuration};
    btStaticPlaneShape plane{up, 0};
    btRigidBody ground{0, nullptr, &plane};
    btMultiBody tree{2, 1, btVector3(1, 1, 1), true, false};
    material_surface::ContactCollider carrier{tree, 0, {0, -along}, {1, along}, 0, btVector3(0, 0, 1)};
    material_surface::SpanHull geometry{carrier, .1, .25};
    std::optional<ContactReadback> solved;

    explicit Scene(double speed, double extension = 0, double elevation = .1) {
        const btVector3 inertia(1, 1, 1);
        tree.setupPrismatic(0, 4, inertia, -1, btQuaternion::getIdentity(), up, zero, zero, true);
        tree.setupPrismatic(1, 2, inertia, 0, btQuaternion::getIdentity(), along, zero, zero, true);
        tree.finalizeMultiDof();
        tree.setBasePos(btVector3(0, elevation, 0));
        tree.setLinearDamping(0);
        tree.setAngularDamping(0);
        tree.setJointVel(1, speed);
        tree.setJointPos(1, extension);
        tree.getLink(0).m_collider = &carrier;
        world.addMultiBody(&tree);
        world.forwardKinematics();
        carrier.setWorldTransform(tree.getLink(0).m_cachedWorldTransform);
        geometry.refresh(world);
        world.addRigidBody(&ground);
        ground.setFriction(.5);
        carrier.setFriction(.4);
        world.addCollisionObject(&carrier, btBroadphaseProxy::DefaultFilter, btBroadphaseProxy::AllFilter);
        world.setGravity(-gravity * up);
        solver.enabled = true;
        solver.boundedRows = CoupledContactSolver::BoundedRows::PointContact;
        solver.stickingFriction = true;
        auto& info = world.getSolverInfo();
        info.m_numIterations = 20;
        info.m_solverMode |= SOLVER_USE_ARTICULATED_WARMSTARTING;
        world.setInternalTickCallback([](btDynamicsWorld* stepping, btScalar) {
            auto& scene = *static_cast<Scene*>(stepping->getWorldUserInfo());
            scene.geometry.refresh(scene.world);
        }, this, true);
        world.setInternalTickCallback([](btDynamicsWorld* stepping, btScalar) {
            auto& scene = *static_cast<Scene*>(stepping->getWorldUserInfo());
            scene.solved.reset();
            if (scene.dispatcher.getNumManifolds() == 1) {
                auto* manifold = scene.dispatcher.getManifoldByIndexInternal(0);
                if (manifold->getNumContacts() == 1) {
                    const auto* shape = static_cast<const btConvexHullShape*>(scene.carrier.getCollisionShape());
                    scene.solved = ContactReadback{manifold->getContactPoint(0),
                        manifold->getBody0() == &scene.carrier, manifold->getContactBreakingThreshold(),
                        shape->localGetSupportingVertex(along).x()};
                }
            }
            scene.geometry.refresh(scene.world);
        }, this, false);
    }

    ~Scene() {
        world.removeCollisionObject(&carrier);
        world.removeMultiBody(&tree);
        world.removeRigidBody(&ground);
    }
};

std::vector<btScalar> committedState(Scene& scene) {
    std::vector<btScalar> values;
    auto append = [&](const btVector3& vector) {
        values.insert(values.end(), {vector.x(), vector.y(), vector.z()});
    };
    const auto& tree = scene.tree;
    const auto* shape = static_cast<const btConvexHullShape*>(scene.carrier.getCollisionShape());
    for (int i = 0; i < shape->getNumPoints(); ++i) append(shape->getUnscaledPoints()[i]);
    append(scene.carrier.getBroadphaseHandle()->m_aabbMin);
    append(scene.carrier.getBroadphaseHandle()->m_aabbMax);
    for (int link = 0; link < tree.getNumLinks(); ++link) {
        values.push_back(tree.getJointPos(link));
        values.push_back(tree.getJointVel(link));
        values.push_back(tree.getLinkMass(link));
        append(tree.getLinkInertia(link));
        append(tree.getLink(link).m_appliedConstraintForce);
        append(tree.getLink(link).m_appliedConstraintTorque);
    }
    for (int i = 0; i < scene.dispatcher.getNumManifolds(); ++i) {
        auto* manifold = scene.dispatcher.getManifoldByIndexInternal(i);
        for (int j = 0; j < manifold->getNumContacts(); ++j) {
            const auto& point = manifold->getContactPoint(j);
            append(point.m_localPointA);
            append(point.m_localPointB);
            append(point.m_normalWorldOnB);
            values.insert(values.end(), {point.getDistance(), point.m_prevRHS, point.m_appliedImpulse,
                point.m_appliedImpulseLateral1, point.m_appliedImpulseLateral2, btScalar(point.getLifeTime())});
        }
    }
    return values;
}

bool rejectsLoadedCollapse(Scene& scene) {
    const auto before = committedState(scene);
    auto trial = articulation::inertiaSnapshot(scene.tree);
    trial->setJointPos(1, -2);
    btAlignedObjectArray<btQuaternion> rotations;
    btAlignedObjectArray<btVector3> origins;
    trial->forwardKinematics(rotations, origins);
    try {
        scene.geometry.preflight(scene.world, *trial);
    } catch (const std::domain_error& error) {
        const bool preserved = before == committedState(scene);
        std::printf("loaded_collapse rejected=%s snapshotValues=%zu preserved=%d\n", error.what(), before.size(), preserved);
        return preserved && std::string(error.what()) == "Loaded span collapse requires a coupled load transfer";
    }
    return false;
}

bool run(double speed) {
    Scene scene(speed);
    double oldNormal = 0;
    double previousPosition = 0;
    int lifetime = 0;
    for (int step = 0; step < 3; ++step) {
        const auto position = scene.tree.getJointPos(1);
        const auto velocity = scene.tree.getJointVel(1);
        if (scene.world.stepSimulation(dt, 1, dt) != 1 || !scene.solved) return false;
        const auto& point = scene.solved->point;
        const bool first = scene.solved->first;
        const auto local = first ? point.m_localPointA : point.m_localPointB;
        const auto impulse = (first ? 1 : -1) * (point.m_normalWorldOnB * point.m_appliedImpulse +
            point.m_lateralFrictionDir1 * point.m_appliedImpulseLateral1 +
            point.m_lateralFrictionDir2 * point.m_appliedImpulseLateral2);
        const auto* shape = static_cast<const btConvexHullShape*>(scene.carrier.getCollisionShape());
        const auto tip = scene.solved->tip;
        const auto committedTip = shape->localGetSupportingVertex(along).x();
        const auto rate = scene.tree.getJointVel(1);
        const auto work = impulse.x() * (rate + velocity) / 2;
        const bool retained = step > 0 && btFabs(position - previousPosition) <= scene.solved->threshold;
        const auto expectedWarm = retained ? oldNormal * scene.world.getSolverInfo().m_articulatedWarmstartingFactor : 0;
        // At the moving end all longitudinal friction acts on the 2 kg slider.
        // Both masses share the vertical DOF. The guide carries lateral reactions.
        std::printf("step=%d position=%.12g tip=%.12g contactX=%.12g age=%d warmNs=%.12g "
                    "loadNs=%.12g tractionNs=%.12g rate=%.12g updates=%d\n", step, position, tip,
                    local.x(), point.getLifeTime(), scene.solver.normalWarmStart, impulse.y(),
                    impulse.x(), rate, 1 + scene.solver.lastSweeps);
        if (btFabs(tip - (1 + position)) > tolerance || btFabs(local.x() - tip) > tolerance ||
            btFabs(committedTip - (1 + scene.tree.getJointPos(1))) > tolerance ||
            point.getLifeTime() != (retained ? lifetime + 1 : 1) ||
            btFabs(scene.solver.normalWarmStart - expectedWarm) > tolerance ||
            btFabs(impulse.y() - 6 * gravity * dt) > tolerance ||
            btFabs(2 * (rate - velocity) - impulse.x()) > tolerance ||
            work >= 0 || btFabs(rate * rate - velocity * velocity - work) > tolerance ||
            btFabs(impulse.x() + std::copysign(.2 * impulse.y(), speed)) > tolerance ||
            btFabs(scene.tree.getJointVel(0)) > tolerance || rate * velocity <= 0 ||
            1 + scene.solver.lastSweeps > 20) return false;
        oldNormal = impulse.y();
        previousPosition = position;
        lifetime = point.getLifeTime();
        if (step == 0 && btFabs(scene.tree.getJointPos(1) - position) <= scene.solved->threshold &&
            !rejectsLoadedCollapse(scene)) return false;
    }
    return true;
}

bool opensFromEmpty() {
    Scene scene(.65, -2, 1);
    auto& tree = scene.tree;
    const auto shapeType = [&] { return scene.carrier.getCollisionShape()->getShapeType(); };
    if (shapeType() != EMPTY_SHAPE_PROXYTYPE) return false;
    // Freshly authored coincident endpoints separate through integrated joint
    // velocity in free fall. Each committed pose needs its own finite hull.
    for (int step = 1; step <= 2; ++step) {
        if (scene.world.stepSimulation(dt, 1, dt) != 1) return false;
        const auto& slider = tree.getLink(1);
        if (btFabs(tree.getJointPos(1) + 2 - .65 * step * dt) > tolerance ||
            btFabs(tree.getJointVel(0) + gravity * step * dt) > tolerance ||
            btFabs(tree.getJointVel(1) - .65) > tolerance ||
            slider.m_mass != 2 || slider.m_inertiaLocal != btVector3(1, 1, 1)) return false;
        if (shapeType() != CONVEX_HULL_SHAPE_PROXYTYPE) return false;
        const auto* hull = static_cast<const btConvexHullShape*>(scene.carrier.getCollisionShape());
        const auto length = (hull->localGetSupportingVertex(along) -
                             hull->localGetSupportingVertex(-along)).x();
        if (btFabs(length - (2 + tree.getJointPos(1))) > tolerance) return false;
        std::printf("empty_to_hull lengthM=%.12g sliderKg=%.12g verticalMps=%.12g\n",
                    length, slider.m_mass, tree.getJointVel(0));
    }
    return true;
}
}

int main() {
    // Include material travel beyond the manifold breaking distance per step.
    return run(.65) && run(-.65) && run(3) && run(-3) && opensFromEmpty() ? 0 : 1;
}
