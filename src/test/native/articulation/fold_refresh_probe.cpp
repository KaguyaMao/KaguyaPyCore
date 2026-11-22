#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraintSolver.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "material_span_hull.h"
#include "fold_surface_state.h"
#include <cstdio>
#include <memory>

namespace {
using namespace material_surface;
const btVector3 zero(0, 0, 0);
const btVector3 up(0, 1, 0);
const btVector3 along(1, 0, 0);
const btVector3 axis(0, 0, 1);
constexpr double dt = 1.0 / 60;

struct Scene {
    btDefaultCollisionConfiguration configuration;
    btCollisionDispatcher dispatcher{&configuration};
    btDbvtBroadphase broadphase;
    btMultiBodyConstraintSolver solver;
    btMultiBodyDynamicsWorld world{&dispatcher, &broadphase, &solver, &configuration};
    btStaticPlaneShape plane{up, 0};
    btRigidBody ground{0, nullptr, &plane};
    btMultiBody tree{3, 1, btVector3(1, 1, 1), true, false};
    ContactCollider left{&tree, 0};
    ContactCollider right{&tree, 2};
    std::unique_ptr<SpanHull> first;
    std::unique_ptr<SpanHull> second;

    Scene() {
        const btVector3 inertia(1, 1, 1);
        const auto identity = btQuaternion::getIdentity();
        tree.setupPrismatic(0, 2, inertia, -1, identity, up, -along, zero, true);
        tree.setupPrismatic(1, 3, inertia, 0, identity, along, .75 * along, zero, true);
        tree.setupPrismatic(2, 4, inertia, -1, identity, up, along, zero, true);
        tree.finalizeMultiDof();
        tree.setBasePos(.125 * up);
        const OwnerPoint a{0, zero};
        const OwnerPoint fold{1, zero};
        const OwnerPoint b{2, zero};
        left.bind(a, fold, -1, axis, AdjacentSpan{b, false, 2});
        right.bind(fold, b, -1, axis, AdjacentSpan{a, true, 0});
        tree.getLink(0).m_collider = &left;
        tree.getLink(2).m_collider = &right;
        first = std::make_unique<SpanHull>(left, .125, .25);
        second = std::make_unique<SpanHull>(right, .125, .25);
        world.addMultiBody(&tree);
        world.forwardKinematics();
        left.setWorldTransform(spanCarrierPose(tree, 0));
        right.setWorldTransform(spanCarrierPose(tree, 2));
        first->refreshPair(world, *second);
        world.addRigidBody(&ground);
        world.addCollisionObject(&left, 1, btBroadphaseProxy::StaticFilter);
        world.addCollisionObject(&right, 1, btBroadphaseProxy::StaticFilter);
        world.setGravity(-10 * up);
        world.getSolverInfo().m_numIterations = 20;
        ground.setFriction(0);
    }

    ~Scene() {
        world.removeCollisionObject(&right);
        world.removeCollisionObject(&left);
        world.removeRigidBody(&ground);
        world.removeMultiBody(&tree);
    }


};

bool rejectsWithoutPartialInstall(bool collapseLeft, bool usePair) {
    Scene s;
    s.world.stepSimulation(dt, 0, dt);
    s.first->refreshPair(s.world, *s.second);
    const auto original = foldSurfaceState(s.dispatcher, s.left, s.right);
    const auto priorTravel = s.tree.getJointPos(1);
    const auto priorHeight = s.tree.getJointPos(2);
    // Author a proposed pose to isolate geometry installation. Exact endpoint
    // coincidence is required for collapse, including the suspension height.
    s.tree.setJointPos(1, collapseLeft ? -.75 : 1.25);
    s.tree.setJointPos(2, s.tree.getJointPos(0));
    s.world.forwardKinematics();
    bool rejected = false;
    auto& growing = collapseLeft ? *s.second : *s.first;
    auto& shrinking = collapseLeft ? *s.first : *s.second;
    try {
        if (usePair) {
            growing.refreshPair(s.world, shrinking);
        } else {
            growing.refresh(s.world);
            shrinking.refresh(s.world);
        }
    } catch (const std::domain_error& error) {
        rejected = std::string(error.what()) == "Loaded span collapse requires a coupled load transfer";
    }
    const bool preserved = original == foldSurfaceState(s.dispatcher, s.left, s.right);
    std::printf("collapse left=%d paired=%d rejected=%d preserved=%d fields=%zu\n",
                collapseLeft, usePair, rejected, preserved, original.size());
    if (!rejected || preserved != usePair) return false;
    if (!usePair) return true;
    s.tree.setJointPos(1, priorTravel);
    s.tree.setJointPos(2, priorHeight);
    s.world.forwardKinematics();
    growing.refreshPair(s.world, shrinking);
    s.world.stepSimulation(dt, 0, dt);
    growing.refreshPair(s.world, shrinking);
    return btFabs(s.tree.getJointVel(0)) < 1e-8 && btFabs(s.tree.getJointVel(2)) < 1e-8;
}
}

int main() {
    for (bool left : {false, true}) {
        if (!rejectsWithoutPartialInstall(left, false) || !rejectsWithoutPartialInstall(left, true)) return 1;
    }
    return 0;
}
