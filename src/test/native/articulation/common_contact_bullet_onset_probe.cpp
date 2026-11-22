// The original loaded freefall, using actual double Bullet bodies and the
// common contact adapter. A failed nonlinear trial must not install anything.
#include "common_contact_bullet_world.h"
#include "root_cause_scenarios.h"

#include <cstdio>
#include <string>

namespace {

constexpr double dt = root_cause::timeStepSeconds;

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void append(std::vector<double>& state, const btVector3& value) {
    state.insert(state.end(), {value.x(), value.y(), value.z()});
}

void append(std::vector<double>& state, const btTransform& pose) {
    append(state, pose.getOrigin());
    for (int row = 0; row < 3; ++row) {
        append(state, pose.getBasis()[row]);
    }
}

struct Fixture {
    btDefaultCollisionConfiguration configuration;
    btCollisionDispatcher dispatcher{&configuration};
    btDbvtBroadphase broadphase;
    btMultiBodyConstraintSolver solver;
    btMultiBody tree{2, 1000, btVector3(200, 300, 400), false, false};
    btMultiBody other{0, 200, btVector3(20, 30, 40), false, false};
    btBoxShape box{btVector3(.1, .1, .1)};
    btBoxShape groundBox{btVector3(3, .1, 3)};
    btRigidBody plate{50, nullptr, &box, btVector3(1. / 3, 1. / 3, 1. / 3)};
    btRigidBody floor{0, nullptr, &groundBox};
    btMultiBodyLinkCollider base{&tree, -1};
    btMultiBodyLinkCollider left{&tree, 0};
    btMultiBodyLinkCollider right{&tree, 1};
    btMultiBodyLinkCollider otherBase{&other, -1};
    FiniteCapture closure{&tree, 0, &tree, 1, btVector3(0, 0, .7), btVector3(0, 0, -.7)};
    FiniteCapture crossTree{&tree, 0, &other, -1, btVector3(0, 0, .7), btVector3(0, 0, 0)};
    FiniteCapture mixed{&tree, 1, &plate, btVector3(0, 0, -.7), btVector3(0, 0, 0)};
    CommonContactBulletWorld world{&dispatcher, &broadphase, &solver, &configuration,
                                   tree, other, plate, floor, true};

    explicit Fixture(bool exponential = false) {
        if (exponential) {
            world.useExponentialOnset();
        }
        for (int link = 0; link < 2; ++link) {
            const int sign = link == 0 ? 1 : -1;
            tree.setupPlanar(link, 100, btVector3(10, 12, 15), -1, btQuaternion::getIdentity(),
                             btVector3(sign, 0, 0), btVector3(0, 0, -.7 * sign), true);
        }
        const btTransform initial(btQuaternion::getIdentity(), btVector3(0, .1, 0));
        const btVector3 downward(0, -1, 0);
        for (auto* body : {&tree, &other}) {
            body->finalizeMultiDof();
            body->setBaseWorldTransform(initial);
            body->setBaseVel(downward);
            body->setLinearDamping(0);
            body->setAngularDamping(0);
            body->setCanSleep(false);
            world.addMultiBody(body);
        }
        tree.setBaseCollider(&base);
        tree.getLink(0).m_collider = &left;
        tree.getLink(1).m_collider = &right;
        other.setBaseCollider(&otherBase);
        for (auto* collider : {&base, &left, &right, &otherBase}) {
            collider->setCollisionShape(&box);
            world.addCollisionObject(collider, 1, 0);
        }
        plate.setWorldTransform(initial);
        plate.setLinearVelocity(downward);
        plate.setActivationState(DISABLE_DEACTIVATION);
        plate.setDamping(0, 0);
        plate.setFriction(0);
        floor.setWorldTransform(btTransform(btQuaternion::getIdentity(), btVector3(0, -.2, 0)));
        floor.setFriction(0);
        world.addRigidBody(&plate, 1, 2);
        world.addRigidBody(&floor, 2, 1);
        world.setGravity(btVector3(0, -9.81, 0));
        world.getSolverInfo().m_numIterations = 20;
        world.forwardKinematics();
        for (auto* capture : {&closure, &crossTree, &mixed}) {
            capture->setMaxAppliedImpulse(1e6);
            world.addCapture(*capture);
        }
    }

    ~Fixture() {
        for (auto* capture : {&closure, &crossTree, &mixed}) {
            world.removeMultiBodyConstraint(capture);
        }
        world.removeRigidBody(&floor);
        world.removeRigidBody(&plate);
        for (auto* collider : {&base, &left, &right, &otherBase}) {
            world.removeCollisionObject(collider);
        }
        world.removeMultiBody(&other);
        world.removeMultiBody(&tree);
    }

    std::vector<double> snapshot() {
        std::vector<double> state;
        for (const auto* body : {&tree, &other}) {
            append(state, body->getBaseWorldTransform());
            append(state, body->getBaseVel());
            append(state, body->getBaseOmega());
            for (int link = 0; link < body->getNumLinks(); ++link) {
                const auto* position = body->getJointPosMultiDof(link);
                const auto* velocity = body->getJointVelMultiDof(link);
                state.insert(state.end(), position, position + 3);
                state.insert(state.end(), velocity, velocity + 3);
            }
        }
        for (const auto* collider : std::array<const btCollisionObject*, 6>{
                 &base, &left, &right, &otherBase, &plate, &floor}) {
            append(state, collider->getWorldTransform());
        }
        append(state, plate.getLinearVelocity());
        append(state, plate.getAngularVelocity());
        for (auto* capture : {&closure, &crossTree, &mixed}) {
            for (int row = 0; row < 3; ++row) {
                state.push_back(capture->getAppliedImpulse(row));
            }
        }
        const auto& audit = world.diagnostics();
        state.insert(state.end(), {audit.energy(), audit.residual, audit.normalImpulse, audit.workBalanceError,
                                   audit.angularBalanceError, audit.endpointAngularImpulse,
                                   double(audit.iterations), world.maxReadbackError});
        for (const auto& impulse : audit.captureImpulses) {
            state.insert(state.end(), impulse.begin(), impulse.end());
        }
        return state;
    }

    int step() {
        return world.stepSimulation(dt, 0, dt);
    }

    double captureGap() const {
        const auto leftEnd = tree.localPosToWorld(0, btVector3(0, 0, .7));
        const auto rightEnd = tree.localPosToWorld(1, btVector3(0, 0, -.7));
        return std::max({leftEnd.distance(rightEnd), leftEnd.distance(other.getBasePos()),
                         rightEnd.distance(plate.getWorldTransform().getOrigin())});
    }

    double reactionError() {
        const auto& impulses = world.diagnostics().captureImpulses;
        require(impulses.size() == 3, "Expected the original three integrated capture impulses");
        double error = 0;
        size_t index = 0;
        for (auto* capture : {&closure, &crossTree, &mixed}) {
            for (int axis = 0; axis < 2; ++axis) {
                error = std::max(error, std::abs(capture->getAppliedImpulse(axis + 1) + impulses[index][axis]));
            }
            ++index;
        }
        return error;
    }
};

void advanceToOnset(Fixture& fixture) {
    for (int step = 0; step < 4; ++step) {
        require(fixture.step() == 1, "Expected one physical 60 Hz step before onset");
    }
}

void rejectGaussOnset() {
    Fixture fixture;
    advanceToOnset(fixture);
    const auto before = fixture.snapshot();
    std::string reason;
    try {
        fixture.step();
    } catch (const std::runtime_error& error) {
        reason = error.what();
    }
    std::printf("common_bullet_onset_rejection step=5 unchanged=%d reason=%s\n",
                int(before == fixture.snapshot()), reason.c_str());
    require(reason == "Common onset physical audit rejected without commit",
            "Expected the original converged loaded Gauss onset work rejection");
    require(before == fixture.snapshot(), "Rejected onset changed installed state or observations");
}

void installExponentialOnset() {
    Fixture fixture(true);
    advanceToOnset(fixture);
    const double before = fixture.world.diagnostics().energy();
    require(fixture.step() == 1, "Expected exactly one accepted Bullet onset substep");
    const auto& audit = fixture.world.diagnostics();
    require(audit.iterations > 0 && audit.iterations <= 20 && audit.residual <= 1e-8 &&
                audit.workBalanceError <= 1e-6 && audit.angularBalanceError <= 1e-8 &&
                audit.normalImpulse > 0 && audit.energy() - before <= 1,
            "Installed exponential onset failed the original work, impulse or update gate");
    const double captureGap = fixture.captureGap();
    const double reactionError = fixture.reactionError();
    const double normalSpeed = std::abs(fixture.plate.getLinearVelocity().y());
    const double angularSpeed = std::abs(fixture.plate.getAngularVelocity().x());
    const double floorTop = fixture.floor.getWorldTransform().getOrigin().y() +
                            fixture.groundBox.getHalfExtentsWithMargin().y();
    double boundaryError = 0;
    for (double edge : {-1., 1.}) {
        const auto& extents = fixture.box.getHalfExtentsWithMargin();
        const auto point = fixture.plate.getWorldTransform() * btVector3(0, -extents.y(), edge * extents.z());
        boundaryError = std::max(boundaryError, std::abs(point.y() - floorTop));
    }
    fixture.world.performDiscreteCollisionDetection();
    int contacts = 0;
    double penetration = 0;
    for (int index = 0; index < fixture.dispatcher.getNumManifolds(); ++index) {
        const auto* manifold = fixture.dispatcher.getManifoldByIndexInternal(index);
        for (int point = 0; point < manifold->getNumContacts(); ++point) {
            const auto separation = manifold->getContactPoint(point).getDistance();
            penetration = std::max(penetration, -separation);
            contacts += separation <= 1e-9;
        }
    }
    std::printf("common_bullet_exponential_onset updates=%d gapM=%.17g reactionErrorNs=%.17g "
                "readbackError=%.17g boundaryErrorM=%.17g normalSpeedMps=%.17g angularSpeedRadps=%.17g "
                "contacts=%d penetrationM=%.17g supportNs=%.17g\n",
                audit.iterations, captureGap, reactionError, fixture.world.maxReadbackError,
                boundaryError, normalSpeed, angularSpeed, contacts, penetration, audit.normalImpulse);
    require(captureGap < .005 && reactionError <= 1e-8 && fixture.world.maxReadbackError < 1e-10 &&
                boundaryError <= 1e-9 && normalSpeed <= 1e-8 && angularSpeed <= 1e-8 &&
                contacts > 0 && penetration <= 1e-9,
            "Installed exponential onset failed physical geometry, velocity or reaction readback");
}

void rejectExponentialOnset() {
    Fixture fixture(true);
    advanceToOnset(fixture);
    const auto before = fixture.snapshot();
    const auto bound = fixture.mixed.getMaxAppliedImpulse();
    fixture.mixed.setMaxAppliedImpulse(1e-20);
    std::string reason;
    try {
        fixture.step();
    } catch (const std::runtime_error& error) {
        reason = error.what();
    }
    const auto after = fixture.snapshot();
    std::printf("common_bullet_exponential_bound step=5 unchanged=%d values=%zu reason=%s\n",
                int(before == after), before.size(), reason.c_str());
    require(reason == "implicit planar finite capture exceeds authored impulse bound",
            "Expected authored bound rejection after converged exponential solve");
    require(before == after, "Exponential bound rejection changed installed physical state or observations");
    fixture.mixed.setMaxAppliedImpulse(bound);
    require(fixture.step() == 1 && fixture.world.diagnostics().normalImpulse > 0,
            "Retried exponential onset did not install from the original state");
    require(fixture.reactionError() <= 1e-8, "Retried onset did not install the capture reactions");
}

void continueExponentialSupport() {
    Fixture fixture(true);
    advanceToOnset(fixture);
    require(fixture.step() == 1, "Expected one physical onset step before persistent support");
    for (int step = 6; step <= 12; ++step) {
        const auto before = fixture.snapshot();
        const double energy = fixture.world.diagnostics().energy();
        try {
            require(fixture.step() == 1, "Expected one physical persistent-support step");
        } catch (const std::exception& error) {
            std::fprintf(stderr, "common_bullet_persistence_rejected step=%d unchanged=%d reason=%s\n",
                         step, int(before == fixture.snapshot()), error.what());
            throw;
        }
        const auto& audit = fixture.world.diagnostics();
        const double speed = std::abs(fixture.plate.getLinearVelocity().y());
        const double tiltRate = std::abs(fixture.plate.getAngularVelocity().x());
        const double gap = fixture.captureGap();
        std::printf("common_bullet_persistent_support step=%d updates=%d supportNs=%.17g gapM=%.17g "
                    "workErrorJ=%.17g normalSpeedMps=%.17g tiltRateRadps=%.17g\n",
                    step, audit.iterations, audit.normalImpulse, gap, audit.workBalanceError, speed, tiltRate);
        require(audit.iterations > 0 && audit.iterations <= 20 && audit.residual <= 1e-8 &&
                    audit.normalImpulse > 0 && audit.workBalanceError <= 1e-6 &&
                    audit.angularBalanceError <= 1e-8 && audit.energy() - energy <= 1 &&
                    gap < .005 && speed <= 1e-8 && tiltRate <= 1e-8 && fixture.reactionError() <= 1e-8 &&
                    fixture.world.maxReadbackError <= 1e-10,
                "Persistent Bullet support failed an original physical gate");
    }
}

} // namespace

int main(int argc, char** argv) {
    static_assert(sizeof(btScalar) == sizeof(double), "Double Bullet required");
    try {
        const std::string mode = argc == 1 ? "gauss-rejection" : argv[1];
        if (mode == "gauss-rejection") {
            rejectGaussOnset();
        } else if (mode == "exponential-install") {
            installExponentialOnset();
        } else if (mode == "exponential-bound") {
            rejectExponentialOnset();
        } else if (mode == "exponential-persistent") {
            continueExponentialSupport();
        } else {
            throw std::invalid_argument("Unknown Bullet onset probe mode");
        }
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
