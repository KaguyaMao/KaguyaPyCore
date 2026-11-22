// Standalone experiment on Libbulletjme 23.2.0's pinned Bullet sources.
// This is not a replacement of the library loaded by the game.
#include "btBulletDynamicsCommon.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

class MovingPoint final : public btPoint2PointConstraint {
public:
    btVector3 localRateA{0, 0, 0}, localRateB{0, 0, 0};
    btScalar maxCorrection = .2;
    MovingPoint(btRigidBody& a, btRigidBody& b) : btPoint2PointConstraint(a, b, {0, 0, 0}, {0, 0, 0}) {}
    void getInfo2(btConstraintInfo2* info) override {
        btPoint2PointConstraint::getInfo2(info);
        const auto prescribed = getRigidBodyB().getWorldTransform().getBasis() * localRateB
            - getRigidBodyA().getWorldTransform().getBasis() * localRateA;
        for (int axis = 0; axis != 3; ++axis) {
            auto& rhs = info->m_constraintError[axis * info->rowskip];
            rhs = btClamped(rhs, -maxCorrection, maxCorrection) + prescribed[axis];
        }
    }
};

struct Result { double gap = 0, velocityError = 0, energy = 0; };
Result run(bool moving) {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher(&config);
    btDbvtBroadphase broadphase;
    btSequentialImpulseConstraintSolver solver;
    btDiscreteDynamicsWorld world(&dispatcher, &broadphase, &solver, &config);
    world.setGravity({0, 0, 0});
    world.getSolverInfo().m_numIterations = 40;
    world.getSolverInfo().m_erp = .5;
    btBoxShape shape({.1, .1, .1});
    btVector3 inertia; shape.calculateLocalInertia(10, inertia);
    btRigidBody a(0, nullptr, &shape), b(10, nullptr, &shape, inertia);
    a.setWorldTransform(btTransform::getIdentity());
    b.setWorldTransform(btTransform::getIdentity());
    b.setActivationState(DISABLE_DEACTIVATION);
    world.addRigidBody(&a, 1, 0); world.addRigidBody(&b, 2, 0);
    btPoint2PointConstraint ordinary(a, b, {0, 0, 0}, {0, 0, 0});
    MovingPoint corrected(a, b);
    auto& joint = moving ? static_cast<btPoint2PointConstraint&>(corrected) : ordinary;
    joint.setParam(BT_CONSTRAINT_ERP, .5);
    joint.setParam(BT_CONSTRAINT_CFM, 0);
    world.addConstraint(&joint, true);
    constexpr btScalar dt = 1.f / 240;
    constexpr btScalar rate = .25;
    Result r;
    for (int i = 0; i != 240; ++i) {
        joint.setPivotA({rate * i * dt, 0, 0});
        corrected.localRateA.setValue(rate, 0, 0);
        world.stepSimulation(dt, 0, dt);
        if (i > 120) {
            r.gap = std::max(r.gap, std::abs(double(b.getWorldTransform().getOrigin().x() - rate * (i+1) * dt)));
            r.velocityError = std::max(r.velocityError, std::abs(double(b.getLinearVelocity().x() - rate)));
        }
        r.energy = .5 * b.getMass() * b.getLinearVelocity().length2();
    }
    world.removeConstraint(&joint); world.removeRigidBody(&b); world.removeRigidBody(&a);
    return r;
}

int main() {
    const auto old = run(false), moving = run(true);
    std::printf("pinned_source ordinary gap=%.9g velocityError=%.9g energy=%.9g\n", old.gap, old.velocityError, old.energy);
    std::printf("pinned_source moving   gap=%.9g velocityError=%.9g energy=%.9g\n", moving.gap, moving.velocityError, moving.energy);
    if (moving.gap > 1e-5 || moving.velocityError > 1e-5 || old.gap < .001)
        throw std::runtime_error("moving-endpoint velocity row failed its negative control");
    // A discontinuous bent resegmentation has no finite local rate. Adding a
    // prescribed velocity row cannot make it energy-neutral automatically.
    const double mismatch = .3 - .0333333333333333;
    const double erpBias = mismatch * 240 * .5;
    std::printf("bent_handoff fixed_direction_gap=%.9g nominal_erp_bias=%.9g (not measured body velocity)\n", mismatch, erpBias);
}
