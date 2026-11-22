#pragma once

#include "planar_free_return.h"
#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraintSolver.h"
#include "finite_capture.h"

namespace release_bullet {

inline btTransform transform(const implicit_planar::Body& body) {
    return btTransform(btQuaternion(btVector3(1, 0, 0), body.q[2]), btVector3(0, body.q[0], body.q[1]));
}

inline implicit_planar::Body planarBody(const btTransform& pose, const btVector3& v, const btVector3& omega,
                                       double mass, double inertia) {
    if (pose.getBasis().getColumn(0).distance(btVector3(1, 0, 0)) > 1e-12 || pose.getOrigin().x() != 0 ||
        v.x() != 0 || omega.y() != 0 || omega.z() != 0) {
        throw std::invalid_argument("Unsupported out-of-plane release state");
    }
    const auto up = pose.getBasis().getColumn(1);
    return {mass, inertia, {pose.getOrigin().y(), pose.getOrigin().z(), std::atan2(up.z(), up.y())},
            {v.y(), v.z(), omega.x()}};
}

// Isolated Bullet adapter for the two-body release contract. The detached
// solver owns this whole physical step. It reads the registered bodies,
// horizontal plane and finite capture each time, including after rejection.
class World final : public btMultiBodyDynamicsWorld {
    btMultiBody& plate;
    btRigidBody& child;
    btRigidBody& ground;
    FiniteCapture& capture;

public:
    std::size_t installations = 0;
    std::optional<capture_separation::PlanarReleaseStep> accepted;

    std::optional<capture_separation::PlanarFreeReturn> flight;

    World(btDispatcher* dispatcher, btBroadphaseInterface* broadphase, btMultiBodyConstraintSolver* solver,
          btCollisionConfiguration* config, btMultiBody& plate, btRigidBody& child, btRigidBody& ground,
          FiniteCapture& capture)
        : btMultiBodyDynamicsWorld(dispatcher, broadphase, solver, config), plate(plate), child(child),
          ground(ground), capture(capture) {}

    implicit_planar::World input() const {
        const auto* box = dynamic_cast<const btBoxShape*>(plate.getBaseCollider()->getCollisionShape());
        const auto* plane = dynamic_cast<const btStaticPlaneShape*>(ground.getCollisionShape());
        const auto& floorTransform = ground.getWorldTransform();
        if (!box || !plane || floorTransform.getBasis() * plane->getPlaneNormal() != btVector3(0, 1, 0) ||
            box->getHalfExtentsWithMargin().y() != box->getHalfExtentsWithMargin().z() || plate.hasFixedBase() ||
            plate.getNumLinks() != 0 || child.getInvMass() <= 0 || child.getInvInertiaDiagLocal().x() <= 0 ||
            ground.getInvMass() != 0 || getGravity().x() != 0 || getGravity().z() != 0 ||
            capture.getMultiBodyA() != &plate || capture.getLinkA() != -1 || capture.rigidB() != &child ||
            !capture.compliant || capture.pivotA().x() != 0 || capture.getPivotInB().x() != 0) {
            throw std::invalid_argument("Unsupported two-body release binding");
        }
        implicit_planar::World result;
        result.supportBody = 0;
        result.gravity = getGravity().y();
        result.floor = floorTransform.getOrigin().y() + plane->getPlaneConstant();
        result.halfExtent = box->getHalfExtentsWithMargin().y();
        result.stiffness = capture.stiffness;
        result.damping = capture.damping;
        result.bodies = {planarBody(plate.getBaseWorldTransform(), plate.getBaseVel(), plate.getBaseOmega(),
                                    plate.getBaseMass(), plate.getBaseInertia().x()),
                         planarBody(child.getWorldTransform(), child.getLinearVelocity(), child.getAngularVelocity(),
                                    1 / child.getInvMass(), 1 / child.getInvInertiaDiagLocal().x())};
        const auto a = capture.pivotA();
        const auto b = capture.getPivotInB();
        result.captures = {{0, 1, {a.y(), a.z()}, {b.y(), b.z()}}};
        return result;
    }

    void applyGravity() override {} // gravity is integrated by solvePlanarReleaseStep

protected:
    void internalSingleStepSimulation(btScalar dt) override {
        if (getNumMultibodies() != 1 || getNumCollisionObjects() != 3 || getNumConstraints() != 0 ||
            getNumMultiBodyConstraints() != 1 || getMultiBodyConstraint(0) != &capture ||
            getSolverInfo().m_numIterations != 20) {
            throw std::invalid_argument("Unexpected participants or update budget in release fixture");
        }
        const auto definition = input();
        if (accepted || flight) {
            if (btManifoldResult::calculateCombinedRestitution(plate.getBaseCollider(), &ground) != 0) {
                throw std::invalid_argument("Coupled returning support requires inelastic contact");
            }
            const auto* previous = flight ? &*flight : (accepted->returned ? &*accepted->returned : nullptr);
            auto trial = previous && previous->supported
                             ? capture_separation::continueRetainedCorner(definition, dt, previous->corner)
                             : capture_separation::solvePlanarFreeReturn(definition, dt);
            install(trial.endpoint, trial.impulses.captures.at(0));
            flight = std::move(trial);
        } else {
            auto trial = capture_separation::solvePlanarReleaseStep(definition, dt);
            if (trial.returned && btManifoldResult::calculateCombinedRestitution(plate.getBaseCollider(), &ground) != 0) {
                throw std::invalid_argument("Coupled returning support requires inelastic contact");
            }
            install(trial.endpoint(), trial.impulses.captures.at(0));
            accepted = std::move(trial);
        }
    }

private:
    void install(const std::vector<implicit_planar::Body>& bodies, const capture_separation::Arm& impulse) {
        for (double component : impulse) {
            if (!(std::abs(component) <= capture.getMaxAppliedImpulse())) {
                throw std::runtime_error("Release exceeds authored capture impulse bound");
            }
        }
        const auto& supported = bodies.at(0);
        const auto& other = bodies.at(1);
        plate.setBaseWorldTransform(transform(supported));
        plate.setBaseVel(btVector3(0, supported.v[0], supported.v[1]));
        plate.setBaseOmega(btVector3(supported.v[2], 0, 0));
        child.setCenterOfMassTransform(transform(other));
        child.setLinearVelocity(btVector3(0, other.v[0], other.v[1]));
        child.setAngularVelocity(btVector3(other.v[2], 0, 0));
        capture.internalSetAppliedImpulse(0, 0);
        capture.internalSetAppliedImpulse(1, -impulse[0]);
        capture.internalSetAppliedImpulse(2, -impulse[1]);
        btAlignedObjectArray<btQuaternion> rotations;
        btAlignedObjectArray<btVector3> origins;
        plate.forwardKinematics(rotations, origins);
        plate.updateCollisionObjectWorldTransforms(rotations, origins);
        performDiscreteCollisionDetection();
        ++installations;
    }
};

} // namespace release_bullet
