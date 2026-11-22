#include "release_bullet_world.h"
#include "support_release_fixture.h"

#include <cstdio>
#include <string>

namespace {

void require(bool value, const char* message) {
    if (!value) {
        throw std::runtime_error(message);
    }
}

struct Fixture {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broadphase;
    btMultiBodyConstraintSolver solver;
    btBoxShape box;
    btEmptyShape empty;
    btStaticPlaneShape plane;
    btMultiBody plate;
    btMultiBodyLinkCollider collider{&plate, -1};
    btRigidBody child;
    btRigidBody ground{0, nullptr, &plane};
    FiniteCapture capture;
    release_bullet::World world{&dispatcher, &broadphase, &solver, &config, plate, child, ground, capture};

    explicit Fixture(const implicit_planar::World& original)
        : box(btVector3(original.halfExtent, original.halfExtent, original.halfExtent)),
          plane(btVector3(0, 1, 0), original.floor),
          plate(0, original.bodies[0].mass, btVector3(1, 1, 1) * original.bodies[0].inertia, false, false),
          child(original.bodies[1].mass, nullptr, &empty, btVector3(1, 1, 1) * original.bodies[1].inertia),
          capture(&plate, -1, &child, btVector3(0, original.captures[0].pa[0], original.captures[0].pa[1]),
                  btVector3(0, original.captures[0].pb[0], original.captures[0].pb[1])) {
        const auto& a = original.bodies[0];
        const auto& b = original.bodies[1];
        plate.finalizeMultiDof();
        plate.setBaseWorldTransform(release_bullet::transform(a));
        plate.setBaseVel(btVector3(0, a.v[0], a.v[1]));
        plate.setBaseOmega(btVector3(a.v[2], 0, 0));
        plate.setCanSleep(false);
        plate.setLinearDamping(0);
        plate.setAngularDamping(0);
        plate.setBaseCollider(&collider);
        collider.setCollisionShape(&box);
        collider.setWorldTransform(plate.getBaseWorldTransform());
        collider.setFriction(0);
        ground.setFriction(0);
        child.setCenterOfMassTransform(release_bullet::transform(b));
        child.setLinearVelocity(btVector3(0, b.v[0], b.v[1]));
        child.setAngularVelocity(btVector3(b.v[2], 0, 0));
        child.setActivationState(DISABLE_DEACTIVATION);
        world.addMultiBody(&plate);
        world.addCollisionObject(&collider, 1, 2);
        world.addRigidBody(&child, 1, 0);
        world.addRigidBody(&ground, 2, 1);
        world.setGravity(btVector3(0, original.gravity, 0));
        world.getSolverInfo().m_numIterations = 20;
        capture.stiffness = original.stiffness;
        capture.damping = original.damping;
        for (int axis = 0; axis < 3; ++axis) {
            capture.internalSetAppliedImpulse(axis, 0);
        }
        world.addMultiBodyConstraint(&capture);
        world.forwardKinematics();
        world.performDiscreteCollisionDetection();
    }

    ~Fixture() {
        world.removeMultiBodyConstraint(&capture);
        world.removeRigidBody(&ground);
        world.removeRigidBody(&child);
        world.removeCollisionObject(&collider);
        world.removeMultiBody(&plate);
    }

    std::vector<double> snapshot() {
        std::vector<double> values;
        for (const auto& b : world.input().bodies) {
            values.insert(values.end(), b.q.begin(), b.q.end());
            values.insert(values.end(), b.v.begin(), b.v.end());
        }
        for (const auto* object : std::array<const btCollisionObject*, 3>{&collider, &child, &ground}) {
            const auto& transform = object->getWorldTransform();
            for (int i = 0; i < 3; ++i) {
                values.push_back(transform.getOrigin()[i]);
                for (int j = 0; j < 3; ++j) {
                    values.push_back(transform.getBasis()[i][j]);
                }
                values.push_back(object->getBroadphaseHandle()->m_aabbMin[i]);
                values.push_back(object->getBroadphaseHandle()->m_aabbMax[i]);
            }
        }
        for (int i = 0; i < 3; ++i) {
            values.push_back(capture.getAppliedImpulse(i));
        }
        values.push_back(dispatcher.getNumManifolds());
        for (int i = 0; i < dispatcher.getNumManifolds(); ++i) {
            const auto* manifold = dispatcher.getManifoldByIndexInternal(i);
            values.push_back(manifold->getNumContacts());
            for (int j = 0; j < manifold->getNumContacts(); ++j) {
                const auto& p = manifold->getContactPoint(j);
                values.push_back(p.getDistance());
                values.push_back(p.getAppliedImpulse());
                values.push_back(p.getLifeTime());
            }
        }
        values.push_back(world.installations);
        values.push_back(world.accepted.has_value());
        return values;
    }
};

void checkMirror(int direction) {
    constexpr double dt = 1. / 60;
    auto original = support_release_fixture::definition();
    const double offset = direction * original.halfExtent / 2;
    original.captures.front().pa[1] = offset;
    original.bodies[1].q[1] = offset;
    const auto expected = capture_separation::solvePlanarReleaseStep(original, dt);
    Fixture fixture(original);
    fixture.capture.setMaxAppliedImpulse(0);
    const auto before = fixture.snapshot();
    std::string reason;
    try {
        fixture.world.stepSimulation(dt, 0, dt);
    } catch (const std::runtime_error& error) {
        reason = error.what();
    }
    require(reason == "Release exceeds authored capture impulse bound", "Expected rejection after converged release");
    require(before == fixture.snapshot(), "Rejected release changed installed state or contact observations");
    fixture.capture.setMaxAppliedImpulse(1e6);
    require(fixture.world.stepSimulation(dt, 0, dt) == 1 && fixture.world.installations == 1 && fixture.world.accepted,
            "Retry did not install exactly one accepted physical step");
    const auto actual = fixture.world.input();
    double error = 0;
    for (std::size_t i = 0; i < actual.bodies.size(); ++i) {
        for (int j = 0; j < 3; ++j) {
            const auto& body = expected.free.physicalEndpoint.at(i);
            error = std::max(error, std::abs(actual.bodies[i].q[j] - body.q[j]));
            error = std::max(error, std::abs(actual.bodies[i].v[j] - body.v[j]));
        }
    }
    const auto& report = *fixture.world.accepted;
    require(error <= 1e-10 && report.free.updates == expected.free.updates && report.free.updates <= 20,
            "Bullet readback disagrees with the original mirrored trial");
    const auto& impulse = expected.impulses.captures.front();
    require(fixture.capture.getAppliedImpulse(0) == 0 && fixture.capture.getAppliedImpulse(1) == -impulse[0] &&
                fixture.capture.getAppliedImpulse(2) == -impulse[1], "Bullet capture impulse changed at installation");
    double minGap = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 4; ++i) {
        const auto local = actual.corner(i);
        const auto point = fixture.collider.getWorldTransform() * btVector3(0, local[0], local[1]);
        minGap = std::min(minGap, double(point.y()) - actual.floor);
    }
    require(minGap >= expected.free.gapLower, "Installed collision box violates the certified endpoint gap");
    std::printf("release_bullet direction=%d updates=%zu installs=%zu readback=%.17g minGapM=%.17g rollbackValues=%zu\n",
                direction, report.free.updates, fixture.world.installations, error, minGap, before.size());
    for (int physicalStep = 2; physicalStep <= 9; ++physicalStep) {
        const auto prior = fixture.snapshot();
        fixture.capture.setMaxAppliedImpulse(0);
        std::string rejection;
        try {
            fixture.world.stepSimulation(dt, 0, dt);
        } catch (const std::runtime_error& error) {
            rejection = error.what();
        }
        if (rejection != "Release exceeds authored capture impulse bound") {
            throw std::runtime_error("Step " + std::to_string(physicalStep) + " failed before impulse limit: " + rejection);
        }
        require(prior == fixture.snapshot(), "Rejected airborne step changed Bullet observations");
        fixture.capture.setMaxAppliedImpulse(1e6);
        require(fixture.world.stepSimulation(dt, 0, dt) == 1 && fixture.world.installations == std::size_t(physicalStep),
                "Airborne step retry failed installation");
        const auto& flight = fixture.world.flight.value();
        require(bool(flight.hitTime) == (physicalStep == 8), "Wrong physical step for first coupled return");
        const auto readback = fixture.world.input();
        for (std::size_t i = 0; i < readback.bodies.size(); ++i) {
            for (int axis = 0; axis < 3; ++axis) {
                require(std::abs(readback.bodies[i].q[axis] - flight.endpoint[i].q[axis]) <= 1e-10 &&
                            std::abs(readback.bodies[i].v[axis] - flight.endpoint[i].v[axis]) <= 1e-10,
                        "Installed airborne body disagrees with detached endpoint");
            }
        }
        const auto& applied = flight.impulses.captures.at(0);
        require(fixture.capture.getAppliedImpulse(1) == -applied[0] && fixture.capture.getAppliedImpulse(2) == -applied[1],
                "Installed airborne capture impulse disagrees with trial");
        for (int index = 0; index < 4; ++index) {
            const auto local = readback.corner(index);
            const auto vertex = fixture.collider.getWorldTransform() * btVector3(0, local[0], local[1]);
            const double gap = vertex.y() - readback.floor;
            require(flight.supported && index == flight.corner ? std::abs(gap) <= 1e-10 : gap > 0,
                    "Unexpected separation of installed collision vertex");
        }
        if (physicalStep == 9) {
            require(flight.supported && flight.impact.impulse.empty() && flight.impulses.normal > 0 && flight.updates <= 20,
                    "Ninth step failed persistent support or repeated the impact");
            std::printf("continued_corner mirror=%d supportImpulseNs=%.17g updates=%d\n", direction,
                        flight.impulses.normal, flight.updates);
        }
        if (flight.hitTime) {
            double maxWidth = 0;
            for (std::size_t i = 0; i < 3 * readback.bodies.size(); ++i) {
                const auto& body = readback.bodies[i / 3];
                const auto q = flight.endpointWindow.at(i);
                const auto v = flight.endpointWindow.at(3 * readback.bodies.size() + i);
                require(q.lower <= body.q[i % 3] && body.q[i % 3] <= q.upper &&
                            v.lower <= body.v[i % 3] && body.v[i % 3] <= v.upper,
                        "Installed state outside full return window");
                maxWidth = std::max({maxWidth, q.upper - q.lower, v.upper - v.lower});
            }
            std::printf("coupled_return_endpoint mirror=%d enclosedComponents=%zu maxComponentWidth=%.17g\n",
                        direction, flight.endpointWindow.size(), maxWidth);
            const auto elapsed = validated_flow::Interval(physicalStep - 2) * dt + *flight.hitTime;
            require(elapsed.lower >= .116180419921875 && elapsed.upper <= .1163330078125 &&
                        flight.corner == (direction < 0 ? 1 : 0) && flight.impact.normalBefore[0] <= -1.0137975500803895,
                    "Coupled event disagrees with independent Cartesian oracle");
            std::printf("coupled_return mirror=%d step=%d time=%.17g,%.17g impulseNs=%.17g workJ=%.17g updates=%d\n",
                        direction, physicalStep, elapsed.lower, elapsed.upper, flight.impact.impulse[0], flight.impact.work,
                        flight.updates);
        }
    }

}

// If q(t) solves the original undamped problem then q(S*t) solves the
// scaled problem with S*v, S²*g and S²*k. Collision times divide by S.
// The original independent oracle brackets the return inside its eighth step.
void checkSameStepSimilarity(int direction) {
    constexpr double dt = 1. / 60;
    constexpr int scale = 8;
    auto original = support_release_fixture::definition();
    const double offset = direction * original.halfExtent / 2;
    original.captures[0].pa[1] = offset;
    original.bodies[1].q[1] = offset;
    Fixture reference(original);
    reference.capture.setMaxAppliedImpulse(1e6);
    for (int i = 0; i < scale; ++i) {
        require(reference.world.stepSimulation(dt, 0, dt) == 1, "Incomplete reference step");
    }
    require(reference.world.flight && reference.world.flight->hitTime, "Missing reference impact");
    original.stiffness *= scale * scale;
    original.gravity *= scale * scale;
    for (auto& body : original.bodies) {
        for (auto& v : body.v) {
            v *= scale;
        }
    }
    Fixture scaled(original);
    scaled.capture.setMaxAppliedImpulse(0);
    const auto prior = scaled.snapshot();
    std::string rejection;
    try {
        scaled.world.stepSimulation(dt, 0, dt);
    } catch (const std::runtime_error& error) {
        rejection = error.what();
    }
    require(rejection == "Release exceeds authored capture impulse bound" && prior == scaled.snapshot(),
            "Same-step release-return limit failed to preserve the original world");
    scaled.capture.setMaxAppliedImpulse(1e6);
    require(scaled.world.stepSimulation(dt, 0, dt) == 1 && scaled.world.installations == 1,
            "Expected a complete scaled release and impact in one installation");
    const auto& outcome = scaled.world.accepted.value().returned.value();
    const auto& baseline = reference.world.flight.value();
    const auto originalTime = validated_flow::Interval(scale - 1) * dt + *baseline.hitTime;
    const auto eventTime = *outcome.hitTime * scale;
    const double delta = capture_separation::intervalCenter(eventTime) - capture_separation::intervalCenter(originalTime);
    require(std::abs(delta) <= 1e-8 && outcome.corner == baseline.corner &&
                std::abs(outcome.impact.impulse.at(0) / scale - baseline.impact.impulse.at(0)) <= 1e-8 &&
                std::abs(outcome.impact.work / (scale * scale) - baseline.impact.work) <= 1e-6 &&
                outcome.supported && outcome.updates <= 20,
            "Scaled impact time, impulse, energy or active corner disagrees with original return");
    std::printf("same_step_return mirror=%d totalUpdates=%d eventSeconds=%.17g,%.17g "
                "impactNs=%.17g impactWorkJ=%.17g installations=%zu rollbackValues=%zu\n",
                direction, outcome.updates, outcome.hitTime->lower, outcome.hitTime->upper,
                outcome.impact.impulse[0], outcome.impact.work, scaled.world.installations, prior.size());
    const auto result = scaled.world.input();
    const auto expected = reference.world.input();
    for (std::size_t i = 0; i < result.bodies.size(); ++i) {
        for (int j = 0; j < 3; ++j) {
            require(std::abs(result.bodies[i].q[j] - expected.bodies[i].q[j]) <= 1e-8 &&
                        std::abs(result.bodies[i].v[j] / scale - expected.bodies[i].v[j]) <= 1e-8,
                    "Single-step coupled return disagrees with similarity law");
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "same-step") {
            checkSameStepSimilarity(-1);
            checkSameStepSimilarity(1);
            return 0;
        }
        checkMirror(-1);
        checkMirror(1);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
