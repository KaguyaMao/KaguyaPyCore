#include "vertical_contact_step.h"
#include "btBulletDynamicsCommon.h"

#include <cstdio>

namespace {
void require(bool value, const char* message) {
    if (!value) {
        throw std::runtime_error(message);
    }
}

// This isolated world gives the detached vertical solver one Bullet step.
// Its accepted normal impulse includes impact and any remaining static support.
class World final : public btDiscreteDynamicsWorld {
public:
    using btDiscreteDynamicsWorld::btDiscreteDynamicsWorld;
    double impulseLimit = 1;
    unsigned installations = 0;
    vertical_contact::Step installed;

    void applyGravity() override {} // integrated by the detached trial

protected:
    void internalSingleStepSimulation(btScalar dt) override {
        require(getNumCollisionObjects() == 2 && getNumConstraints() == 0 && getSolverInfo().m_numIterations == 20,
                "Unexpected vertical world participants or iterations");
        auto* body = btRigidBody::upcast(getCollisionObjectArray()[0]);
        auto* floor = btRigidBody::upcast(getCollisionObjectArray()[1]);
        require(body && floor && body->getInvMass() > 0 && floor->isStaticObject(), "Invalid vertical body pair");
        const auto* sphere = dynamic_cast<const btSphereShape*>(body->getCollisionShape());
        const auto* plane = dynamic_cast<const btStaticPlaneShape*>(floor->getCollisionShape());
        const auto& base = floor->getWorldTransform();
        const auto velocity = body->getLinearVelocity();
        require(sphere && plane && base.getBasis() * plane->getPlaneNormal() == btVector3(0, 1, 0) &&
                    velocity.x() == 0 && velocity.z() == 0 && body->getAngularVelocity().isZero() &&
                    getGravity().x() == 0 && getGravity().z() == 0 && body->getTotalForce().isZero(),
                "Unsupported geometry or forcing in vertical world");
        auto pose = body->getWorldTransform();
        const double datum = base.getOrigin().y() + plane->getPlaneConstant() + sphere->getRadius();
        const double restitution = btManifoldResult::calculateCombinedRestitution(body, floor);
        auto trial = vertical_contact::solve(pose.getOrigin().y() - datum, velocity.y(), getGravity().y(),
                                             1 / body->getInvMass(), restitution, dt);
        if (!(trial.normalImpulse <= impulseLimit)) {
            throw std::range_error("Vertical step exceeds normal impulse limit");
        }
        pose.getOrigin().setY(datum + vertical_contact::center(trial.gap));
        body->setCenterOfMassTransform(pose);
        body->setLinearVelocity(btVector3(0, vertical_contact::center(trial.speed), 0));
        performDiscreteCollisionDetection();
        installed = std::move(trial);
        ++installations;
    }
};

struct Fixture {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broadphase;
    btSequentialImpulseConstraintSolver solver;
    btSphereShape sphere{.25};
    btStaticPlaneShape plane{btVector3(0, 1, 0), 0};
    btRigidBody body{1, nullptr, &sphere, btVector3(.025, .025, .025)};
    btRigidBody ground{0, nullptr, &plane};
    World world{&dispatcher, &broadphase, &solver, &config};

    explicit Fixture(double restitution) {
        constexpr double floorHeight = .5;
        ground.setCenterOfMassTransform(btTransform(btQuaternion::getIdentity(), btVector3(0, floorHeight, 0)));
        body.setCenterOfMassTransform(btTransform(btQuaternion::getIdentity(), btVector3(0, floorHeight + sphere.getRadius(), 0)));
        body.setLinearVelocity(btVector3(0, 1. / 16, 0));
        body.setRestitution(restitution);
        ground.setRestitution(1);
        world.setGravity(btVector3(0, -10, 0));
        world.getSolverInfo().m_numIterations = 20;
        world.addRigidBody(&body);
        world.addRigidBody(&ground);
        world.performDiscreteCollisionDetection();
    }
    ~Fixture() {
        world.removeRigidBody(&body);
        world.removeRigidBody(&ground);
    }
    std::vector<double> snapshot() {
        const auto* proxy = body.getBroadphaseHandle();
        std::vector<double> result{body.getWorldTransform().getOrigin().y(), body.getLinearVelocity().y(),
                                   body.getInterpolationWorldTransform().getOrigin().y(), proxy->m_aabbMin.y(),
                                   proxy->m_aabbMax.y(), world.installed.normalImpulse, double(world.installations),
                                   double(dispatcher.getNumManifolds())};
        for (int i = 0; i < dispatcher.getNumManifolds(); ++i) {
            const auto& manifold = *dispatcher.getManifoldByIndexInternal(i);
            result.push_back(manifold.getNumContacts());
            for (int j = 0; j < manifold.getNumContacts(); ++j) {
                const auto& contact = manifold.getContactPoint(j);
                result.push_back(contact.getDistance());
                result.push_back(contact.getAppliedImpulse());
            }
        }
        return result;
    }
};

void verify(double restitution, unsigned hits) {
    constexpr double dt = 1. / 60;
    constexpr double launch = 1. / 16;
    Fixture fixture(restitution);
    auto& world = fixture.world;
    const auto before = fixture.snapshot();
    world.impulseLimit = 0;
    bool rejected = false;
    try {
        world.stepSimulation(dt, 0, dt);
    } catch (const std::range_error&) {
        rejected = true;
    }
    require(rejected && before == fixture.snapshot(), "Impulse rejection changed vertical world");
    world.impulseLimit = 1;
    require(world.stepSimulation(dt, 0, dt) == 1 && world.installations == 1, "Expected one Bullet installation");
    const auto& trial = world.installed;
    require(trial.impacts.size() == hits && trial.updates <= 20, "Wrong event count or update budget");
    // Independent oracle: every flight between zeros lasts 2*v_launch/|g|.
    double time = 0;
    double speed = launch;
    for (const auto& hit : trial.impacts) {
        time += 2 * speed / 10;
        require(hit.seconds.lower <= time && hit.seconds.upper >= time && hit.incident.lower <= -speed &&
                    hit.incident.upper >= -speed && std::abs(hit.response.impulse[0] - (1 + restitution) * speed) < 1e-12 &&
                    std::abs(hit.response.work - .5 * (restitution * restitution - 1) * speed * speed) < 1e-12,
                "Installed impact disagrees with independent flight, impulse or work");
        speed *= restitution;
    }
    const double remainder = dt - time;
    const double expectedGap = restitution == 0 ? 0 : remainder * (speed - 5 * remainder);
    const double expectedSpeed = restitution == 0 ? 0 : speed - 10 * remainder;
    const double gap = fixture.body.getWorldTransform().getOrigin().y() - .75;
    require(expectedGap >= 0 && std::abs(gap - expectedGap) < 1e-12 &&
                std::abs(fixture.body.getLinearVelocity().y() - expectedSpeed) < 1e-12 &&
                std::abs(trial.supportImpulse - (restitution == 0 ? 10 * remainder : 0)) < 1e-12,
            "Installed endpoint or support impulse disagrees with analytic remainder");
    std::printf("vertical_return e=%.2f hits=%zu updates=%d installs=%u gapM=%.17g impulseNs=%.17g supportNs=%.17g\n",
                restitution, trial.impacts.size(), trial.updates, world.installations, gap, trial.normalImpulse, trial.supportImpulse);
}
} // namespace

int main() {
    try {
        validated_flow::requireArithmetic();
        verify(0, 1);
        verify(.5, 1);
        verify(1, 1);
        verify(.3, 2);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
