// Contracts of a fold pair whose crease is interpolated between the pair's outer points.
//
// Fixture: a fixed base with two wheels on vertical prismatic joints, 1 m apart along -z, and one
// FIXED belt link under each wheel. The pair runs from the front belt point a (link 2) to the
// rear belt point b (link 3) with the lateral director x, so the chord normal n = x × (b - a)
// points up. The crease is p = (1 - s) a + s b + h n and has no link of its own.
//
// Checked, all independently of ContactMap's own arithmetic:
//   1. The crease and both spans' shared end follow the formula for any wheel heights; with h = 0
//      the two spans are collinear (straight lay without a constraint).
//   2. A contact row at fixed material coordinates equals the central finite difference of that
//      material point's position along the row direction.
//   3. A force on the crease reaches only the two belt links, split as F_a = (1 - s)F + (h/L)(t·F)n,
//      F_b = sF - (h/L)(t·F)n, and summing to F.
//   4. The installed hulls follow the crease: a probe above the crease reports its clearance.
//   5. Invalid crease coordinates are rejected, and a link-owned fold cannot be moved this way.
//   6. Moving the crease changes no tree coordinate, velocity or kinetic energy: it has no mass.
//   7. Stepped through the material world (60 Hz, one substep, 20 iterations), a narrow terrain
//      ridge under the crease carries both free wheels through the two hulls: the wheels come
//      to rest symmetrically and the ridge's vertical impulse per step equals their weight.
// Units: m, kg, N, s.
#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Featherstone/btMultiBody.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraintSolver.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "material_span_hull.h"
#include "guided_fold_world.h"
#include "../../../main/native/articulation/material_span_shape.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <vector>

namespace {
using namespace material_surface;

const btVector3 zero(0, 0, 0);
const btVector3 lateral(1, 0, 0);
const btVector3 up(0, 1, 0);
constexpr double halfHeight = 0.05;
constexpr double halfWidth = 0.3;

bool check(bool condition, const char* name, double value) {
    std::printf("%-44s %s %.17g\n", name, condition ? "ok  " : "FAIL", value);
    return condition;
}

struct Fixture {
    btMultiBody tree{4, 1, btVector3(1, 1, 1), true, false};

    Fixture() {
        const btVector3 inertia(0.1, 0.1, 0.1);
        // Wheels at z = +0.5 and z = -0.5, 0.5 m above the base; belt points 0.4 m below them.
        tree.setupPrismatic(0, 50, inertia, -1, btQuaternion::getIdentity(), up, btVector3(0, 0.5, 0.5), zero, true);
        tree.setupPrismatic(1, 50, inertia, -1, btQuaternion::getIdentity(), up, btVector3(0, 0.5, -0.5), zero, true);
        tree.setupFixed(2, 5, inertia, 0, btQuaternion::getIdentity(), btVector3(0, -0.4, 0), zero, true);
        tree.setupFixed(3, 5, inertia, 1, btQuaternion::getIdentity(), btVector3(0, -0.4, 0), zero, true);
        tree.finalizeMultiDof();
        pose(0, 0);
    }

    void pose(double front, double rear) {
        tree.setJointPos(0, front);
        tree.setJointPos(1, rear);
        btAlignedObjectArray<btQuaternion> rotations;
        btAlignedObjectArray<btVector3> offsets;
        tree.forwardKinematics(rotations, offsets);
    }

    btVector3 world(int link) const { return tree.localPosToWorld(link, zero); }
};

// The pair start is link 2, the end link 3; the crease slot holds a placeholder (normalized inside).
ContactMap firstSpan(btMultiBody& tree, CreaseCoordinates crease) {
    return ContactMap(tree, 2, OwnerPoint{2, zero}, OwnerPoint{3, zero}, -1, lateral,
                      AdjacentSpan{OwnerPoint{3, zero}, false, 3}, crease);
}

ContactMap secondSpan(btMultiBody& tree, CreaseCoordinates crease) {
    return ContactMap(tree, 3, OwnerPoint{2, zero}, OwnerPoint{3, zero}, -1, lateral,
                      AdjacentSpan{OwnerPoint{2, zero}, true, 2}, crease);
}

btVector3 expectedCrease(const btVector3& a, const btVector3& b, CreaseCoordinates crease) {
    const auto normal = lateral.cross(b - a).normalized();
    return (1 - crease.fraction) * a + crease.fraction * b + crease.height * normal;
}

bool geometry() {
    bool passed = true;
    Fixture fixture;
    const CreaseCoordinates straight{0.3, 0};
    const CreaseCoordinates bent{0.6, 0.08};
    for (const auto& heights : {std::pair{0.0, 0.0}, std::pair{0.05, -0.07}, std::pair{-0.12, 0.09}}) {
        fixture.pose(heights.first, heights.second);
        const auto a = fixture.world(2);
        const auto b = fixture.world(3);
        for (const auto crease : {straight, bent}) {
            auto one = firstSpan(fixture.tree, crease);
            auto two = secondSpan(fixture.tree, crease);
            const auto expected = expectedCrease(a, b, crease);
            const auto [startOne, endOne] = one.endpoints(fixture.tree);
            const auto [startTwo, endTwo] = two.endpoints(fixture.tree);
            passed &= check(one.creasePoint(fixture.tree).distance(expected) <= 1e-14, "crease point formula",
                            one.creasePoint(fixture.tree).distance(expected));
            passed &= check(endOne.distance(expected) <= 1e-14 && startTwo.distance(expected) <= 1e-14,
                            "both spans end on the crease", std::max(endOne.distance(expected),
                                                                      startTwo.distance(expected)));
            passed &= check(startOne.distance(a) <= 1e-14 && endTwo.distance(b) <= 1e-14,
                            "outer ends stay on the belt points", std::max(startOne.distance(a), endTwo.distance(b)));
            if (crease.height == 0) {
                const auto bend = (endOne - startOne).normalized().cross((endTwo - startTwo).normalized()).length();
                passed &= check(bend <= 1e-14, "h = 0 lays straight at any wheel heights", bend);
            }
        }
    }
    return passed;
}

bool jacobian() {
    bool passed = true;
    Fixture fixture;
    fixture.pose(0.03, -0.04);
    const CreaseCoordinates crease{0.45, 0.06};
    const int count = 6 + fixture.tree.getNumDofs();
    btAlignedObjectArray<btScalar> scalars;
    btAlignedObjectArray<btVector3> vectors;
    btAlignedObjectArray<btMatrix3x3> matrices;
    const auto directions = {btVector3(0, 1, 0), btVector3(0, 0.6, -0.8), btVector3(0.3, 0.4, 0.866)};
    for (const bool secondHull : {false, true}) {
        for (const double fraction : {0.15, 0.85}) {
            const Coordinates coordinate{fraction, -halfHeight, 0.1};
            for (const auto& raw : directions) {
                const auto direction = raw.normalized();
                auto map = secondHull ? secondSpan(fixture.tree, crease) : firstSpan(fixture.tree, crease);
                std::vector<btScalar> row(count);
                const auto geometry = map.frame(fixture.tree, btTransform::getIdentity());
                map.fillAtCoordinates(geometry, coordinate, direction, row.data(), scalars, vectors, matrices);
                double worst = 0;
                for (int joint = 0; joint < 2; ++joint) {
                    const double step = 1e-6;
                    const double q[2] = {fixture.tree.getJointPos(0), fixture.tree.getJointPos(1)};
                    auto sample = [&](double delta) {
                        double moved[2] = {q[0], q[1]};
                        moved[joint] += delta;
                        fixture.pose(moved[0], moved[1]);
                        const auto point = map.frame(fixture.tree, btTransform::getIdentity()).point(coordinate);
                        fixture.pose(q[0], q[1]);
                        return point.dot(direction);
                    };
                    const double numeric = (sample(step) - sample(-step)) / (2 * step);
                    worst = std::max(worst, std::abs(numeric - double(row[6 + joint])));
                }
                passed &= check(worst <= 1e-8, secondHull ? "second hull row = finite difference"
                                                          : "first hull row = finite difference", worst);
            }
        }
    }
    return passed;
}

bool loads() {
    bool passed = true;
    Fixture fixture;
    fixture.pose(0.02, -0.03);
    const auto a = fixture.world(2);
    const auto b = fixture.world(3);
    const auto chord = b - a;
    const double length = chord.length();
    const auto tangent = chord / length;
    const auto normal = lateral.cross(chord).normalized();
    for (const auto crease : {CreaseCoordinates{0.5, 0}, CreaseCoordinates{0.3, 0.07}}) {
        const auto map = firstSpan(fixture.tree, crease);
        // A force applied on the hull's centre surface at the crease end.
        const auto point = map.creasePoint(fixture.tree);
        const btVector3 force(0, 700, -300);
        for (int link = 0; link < fixture.tree.getNumLinks(); ++link) {
            fixture.tree.getLink(link).m_appliedConstraintForce.setZero();
            fixture.tree.getLink(link).m_appliedConstraintTorque.setZero();
        }
        map.recordForce(point, force);
        const auto onStart = fixture.tree.getLink(2).m_appliedConstraintForce;
        const auto onEnd = fixture.tree.getLink(3).m_appliedConstraintForce;
        const double lever = crease.height / length * tangent.dot(force);
        const auto expectedStart = (1 - crease.fraction) * force + lever * normal;
        const auto expectedEnd = crease.fraction * force - lever * normal;
        double elsewhere = 0;
        for (int link : {0, 1}) {
            elsewhere = std::max(elsewhere, double(fixture.tree.getLink(link).m_appliedConstraintForce.length()));
        }
        const double error = std::max(onStart.distance(expectedStart), onEnd.distance(expectedEnd));
        passed &= check(error <= 1e-9, "crease force split to the belt points", error);
        passed &= check((onStart + onEnd).distance(force) <= 1e-9, "split forces sum to the applied force",
                        (onStart + onEnd).distance(force));
        passed &= check(elsewhere == 0, "no force on the wheel links themselves", elsewhere);
    }
    return passed;
}

bool installedHulls() {
    Fixture fixture;
    btDefaultCollisionConfiguration configuration;
    btCollisionDispatcher dispatcher(&configuration);
    btDbvtBroadphase broadphase;
    btMultiBodyConstraintSolver solver;
    btMultiBodyDynamicsWorld world(&dispatcher, &broadphase, &solver, &configuration);
    fixture.pose(0.04, -0.02);
    ContactCollider front(&fixture.tree, 2);
    ContactCollider rear(&fixture.tree, 3);
    fixture.tree.getLink(2).m_collider = &front;
    fixture.tree.getLink(3).m_collider = &rear;
    const CreaseCoordinates crease{0.35, 0.05};
    MaterialShape one(front, OwnerPoint{2, zero}, OwnerPoint{3, zero}, -1, lateral, halfHeight, halfWidth,
                      AdjacentSpan{OwnerPoint{3, zero}, false, 3}, crease);
    MaterialShape two(rear, OwnerPoint{2, zero}, OwnerPoint{3, zero}, -1, lateral, halfHeight, halfWidth,
                      AdjacentSpan{OwnerPoint{2, zero}, true, 2}, crease);
    front.setCollisionShape(&one);
    rear.setCollisionShape(&two);
    world.addMultiBody(&fixture.tree);
    world.forwardKinematics();
    front.setWorldTransform(spanCarrierPose(fixture.tree, 2));
    rear.setWorldTransform(spanCarrierPose(fixture.tree, 3));
    one.spanHull().refreshPair(world, two.spanHull());
    const auto normal = lateral.cross(fixture.world(3) - fixture.world(2)).normalized();
    const double clearance = 0.1;
    // Probe just past the crease on each side, above the upper material face.
    bool passed = true;
    for (int span = 0; span < 2; ++span) {
        auto& hull = span == 0 ? one.spanHull() : two.spanHull();
        const auto along = (fixture.world(3) - fixture.world(2)).normalized() * (span == 0 ? -0.05 : 0.05);
        const auto probe = one.creasePoint(fixture.tree) + along + (halfHeight + clearance) * normal;
        const auto separation = hull.pointSeparation(probe, 0);
        passed &= check(separation && std::abs(*separation - clearance) <= 2e-2,
                        span == 0 ? "first hull reaches the crease" : "second hull starts at the crease",
                        separation.value_or(std::numeric_limits<double>::infinity()));
    }
    world.removeMultiBody(&fixture.tree);
    return passed;
}

bool validation() {
    bool passed = true;
    Fixture fixture;
    for (const auto bad : {CreaseCoordinates{0, 0}, CreaseCoordinates{1, 0}, CreaseCoordinates{0.5, NAN}}) {
        bool rejected = false;
        try {
            firstSpan(fixture.tree, bad);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        passed &= check(rejected, "invalid crease rejected at creation", bad.fraction);
    }
    auto map = firstSpan(fixture.tree, CreaseCoordinates{0.5, 0});
    bool rejected = false;
    try {
        map.setCrease(CreaseCoordinates{1.2, 0});
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    passed &= check(rejected, "invalid crease rejected on update", 1.2);
    ContactMap linked(fixture.tree, 2, OwnerPoint{2, zero}, OwnerPoint{3, zero}, -1, lateral);
    rejected = false;
    try {
        linked.setCrease(CreaseCoordinates{0.5, 0});
    } catch (const std::logic_error&) {
        rejected = true;
    }
    passed &= check(rejected, "link-owned fold is not moved by setCrease", 0);
    return passed;
}
bool massless() {
    Fixture fixture;
    fixture.pose(0.02, -0.06);
    fixture.tree.setJointVel(0, 0.3);
    fixture.tree.setJointVel(1, -0.2);
    auto one = firstSpan(fixture.tree, CreaseCoordinates{0.5, 0});
    auto two = secondSpan(fixture.tree, CreaseCoordinates{0.5, 0});
    btAlignedObjectArray<btScalar> scratch;
    btAlignedObjectArray<btVector3> vectors;
    btAlignedObjectArray<btMatrix3x3> matrices;
    const auto energy = [&] {
        double total = 0;
        for (int link = 0; link < fixture.tree.getNumLinks(); ++link) {
            const double rate = fixture.tree.getLink(link).m_dofCount ? fixture.tree.getJointVel(link) : 0.0;
            // Prismatic wheels carry their FIXED belt links; the base is fixed.
            const double mass = link < 2 ? fixture.tree.getLinkMass(link) + fixture.tree.getLinkMass(link + 2) : 0;
            total += 0.5 * mass * rate * rate;
        }
        return total;
    };
    const double before = energy();
    const double q[2] = {fixture.tree.getJointPos(0), fixture.tree.getJointPos(1)};
    const double v[2] = {fixture.tree.getJointVel(0), fixture.tree.getJointVel(1)};
    const auto creaseBefore = one.creasePoint(fixture.tree);
    one.setCrease(CreaseCoordinates{0.2, 0.06});
    two.setCrease(CreaseCoordinates{0.2, 0.06});
    bool unchanged = fixture.tree.getJointPos(0) == q[0] && fixture.tree.getJointPos(1) == q[1] &&
                     fixture.tree.getJointVel(0) == v[0] && fixture.tree.getJointVel(1) == v[1];
    const double moved = one.creasePoint(fixture.tree).distance(creaseBefore);
    bool passed = check(unchanged, "crease move leaves coordinates and rates", 0);
    passed &= check(energy() == before, "crease move leaves kinetic energy", energy() - before);
    passed &= check(moved > 0.2, "the crease itself moved", moved);
    return passed;
}

bool ridgeCarriesBothWheels() {
    constexpr double dt = 1.0 / 60;
    constexpr double gravity = 9.81;
    Fixture fixture;
    btDefaultCollisionConfiguration configuration;
    btCollisionDispatcher dispatcher(&configuration);
    btDbvtBroadphase broadphase;
    btMultiBodyConstraintSolver solver;
    GuidedFoldWorld world(&dispatcher, &broadphase, &solver, &configuration);
    world.setGravity(btVector3(0, -gravity, 0));
    world.getSolverInfo().m_numIterations = 20;
    world.getSolverInfo().m_solverMode |= SOLVER_USE_2_FRICTION_DIRECTIONS;
    fixture.tree.setLinearDamping(0);
    fixture.tree.setAngularDamping(0);
    ContactCollider front(&fixture.tree, 2);
    ContactCollider rear(&fixture.tree, 3);
    fixture.tree.getLink(2).m_collider = &front;
    fixture.tree.getLink(3).m_collider = &rear;
    const CreaseCoordinates crease{0.5, 0};
    MaterialShape one(front, OwnerPoint{2, zero}, OwnerPoint{3, zero}, -1, lateral, halfHeight, halfWidth,
                      AdjacentSpan{OwnerPoint{3, zero}, false, 3}, crease);
    MaterialShape two(rear, OwnerPoint{2, zero}, OwnerPoint{3, zero}, -1, lateral, halfHeight, halfWidth,
                      AdjacentSpan{OwnerPoint{2, zero}, true, 2}, crease);
    front.setCollisionShape(&one);
    rear.setCollisionShape(&two);
    front.setFriction(0.8);
    rear.setFriction(0.8);
    world.addMultiBody(&fixture.tree);
    world.forwardKinematics();
    front.setWorldTransform(spanCarrierPose(fixture.tree, 2));
    rear.setWorldTransform(spanCarrierPose(fixture.tree, 3));
    one.spanHull().refreshPair(world, two.spanHull());
    const int external = btBroadphaseProxy::StaticFilter | btBroadphaseProxy::DefaultFilter;
    world.addCollisionObject(&front, btBroadphaseProxy::CharacterFilter, external);
    world.addCollisionObject(&rear, btBroadphaseProxy::CharacterFilter, external);
    // The belt centre line is 0.1 m above the base, so its lower face is at 0.05 m. The ridge
    // top starts 5 mm below it, under the crease only (6 cm wide along the 1 m chord).
    btBoxShape box(btVector3(1, 0.05, 0.03));
    box.setMargin(0);
    const btTransform ridgePose(btQuaternion::getIdentity(), btVector3(0, 0.045 - 0.05, 0));
    btRigidBody ridge(0, nullptr, &box);
    ridge.setWorldTransform(ridgePose);
    ridge.setFriction(0.8);
    world.addRigidBody(&ridge);

    const double wheelsKg = 2 * (50 + 5);
    double lastImpulse = 0;
    for (int step = 0; step < 120; ++step) {
        world.stepSimulation(dt, 0, dt);
        lastImpulse = 0;
        for (int index = 0; index < dispatcher.getNumManifolds(); ++index) {
            const auto* manifold = dispatcher.getManifoldByIndexInternal(index);
            for (int point = 0; point < manifold->getNumContacts(); ++point) {
                const auto& contact = manifold->getContactPoint(point);
                const double sign = manifold->getBody0() == &ridge ? -1 : 1;
                lastImpulse += sign * contact.m_normalWorldOnB.y() * contact.getAppliedImpulse();
            }
        }
    }
    const double expected = wheelsKg * gravity * dt;
    const double speed = std::max(std::abs(fixture.tree.getJointVel(0)), std::abs(fixture.tree.getJointVel(1)));
    const double asymmetry = std::abs(fixture.tree.getJointPos(0) - fixture.tree.getJointPos(1));
    const double sink = -fixture.tree.getJointPos(0);
    bool passed = check(speed <= 1e-3, "wheels at rest on the ridge", speed);
    passed &= check(asymmetry <= 1e-6, "both wheels carried alike", asymmetry);
    passed &= check(sink > 0.004 && sink < 0.02, "wheels settle onto the ridge (m)", sink);
    passed &= check(std::abs(lastImpulse - expected) <= 1e-3 * expected, "ridge impulse = wheel weight x dt",
                    lastImpulse - expected);
    world.removeRigidBody(&ridge);
    world.removeCollisionObject(&front);
    world.removeCollisionObject(&rear);
    world.removeMultiBody(&fixture.tree);
    return passed;
}

// Removing a shared-face contact can move the other witness into its slot.
// The surviving row must use its own material coordinates on either body side.
using ContactRow = std::array<btScalar, 8>;

class InspectingSolver final : public btMultiBodyConstraintSolver {
public:
    int rows = 0;
    ContactRow observed{};

    btScalar solveGroupCacheFriendlyFinish(btCollisionObject** bodies, int bodyCount,
                                           const btContactSolverInfo& settings) override {
        rows = m_multiBodyNormalContactConstraints.size();
        if (rows == 1) {
            const auto& row = m_multiBodyNormalContactConstraints[0];
            const int offset = row.m_multiBodyA ? row.m_jacAindex : row.m_jacBindex;
            std::copy_n(&m_data.m_jacobians[offset], observed.size(), observed.begin());
        }
        return btMultiBodyConstraintSolver::solveGroupCacheFriendlyFinish(bodies, bodyCount, settings);
    }
};

bool witnessSlotAfterFiltering(bool materialOnA, bool removedFirst) {
    Fixture fixture;
    btDefaultCollisionConfiguration configuration;
    btCollisionDispatcher dispatcher(&configuration);
    btDbvtBroadphase broadphase;
    InspectingSolver solver;
    btMultiBodyDynamicsWorld world(&dispatcher, &broadphase, &solver, &configuration);

    constexpr CreaseCoordinates crease{0.35, 0};
    ContactCollider front(&fixture.tree, 2);
    ContactCollider rear(&fixture.tree, 3);
    fixture.tree.getLink(2).m_collider = &front;
    fixture.tree.getLink(3).m_collider = &rear;
    MaterialShape one(front, OwnerPoint{2, zero}, OwnerPoint{3, zero}, -1, lateral, halfHeight, halfWidth,
                      AdjacentSpan{OwnerPoint{3, zero}, false, 3}, crease);
    MaterialShape two(rear, OwnerPoint{2, zero}, OwnerPoint{3, zero}, -1, lateral, halfHeight, halfWidth,
                      AdjacentSpan{OwnerPoint{2, zero}, true, 2}, crease);
    front.setCollisionShape(&one);
    rear.setCollisionShape(&two);
    world.addMultiBody(&fixture.tree);
    world.forwardKinematics();
    front.setWorldTransform(spanCarrierPose(fixture.tree, 2));
    rear.setWorldTransform(spanCarrierPose(fixture.tree, 3));
    one.spanHull().refreshPair(world, two.spanHull());
    world.addCollisionObject(&front);
    world.addCollisionObject(&rear);

    btBoxShape box(btVector3(1, 0.05, 1));
    btRigidBody ground(0, nullptr, &box);
    ground.setWorldTransform(btTransform(btQuaternion::getIdentity(), btVector3(0, 0, 0)));
    world.addRigidBody(&ground);
    btCollisionObject* bodies[] = {&front, &ground};
    if (!materialOnA) {
        std::swap(bodies[0], bodies[1]);
    }
    auto* manifold = dispatcher.getNewManifold(bodies[0], bodies[1]);

    const auto& map = ContactCollider::installedMap(front);
    const auto frame = map.frame(fixture.tree, btTransform::getIdentity());
    constexpr Coordinates usable{0.26, 0, -halfHeight};
    constexpr Coordinates removed{1, 0, 0};
    const btVector3 usablePoint = frame.point(usable);
    const btVector3 removedPoint = frame.point(removed);
    const btVector3 endOutward(0, 0, -1);

    const auto addPoint = [&](const btVector3& point, const btVector3& normalTowardMaterial) {
        const auto normalOnB = materialOnA ? normalTowardMaterial : -normalTowardMaterial;
        btManifoldPoint contact(bodies[0]->getWorldTransform().invXform(point),
                               bodies[1]->getWorldTransform().invXform(point), normalOnB, 0, false, false);
        contact.m_positionWorldOnA = point;
        contact.m_positionWorldOnB = point;
        manifold->addManifoldPoint(contact);
    };
    if (removedFirst) {
        addPoint(removedPoint, -endOutward);
    }
    addPoint(usablePoint, up);
    if (!removedFirst) {
        addPoint(removedPoint, -endOutward);
    }

    btAlignedObjectArray<btScalar> scalars;
    btAlignedObjectArray<btVector3> vectors;
    btAlignedObjectArray<btMatrix3x3> matrices;
    fixture.tree.computeAccelerationsArticulatedBodyAlgorithmMultiDof(0, scalars, vectors, matrices,
                                                                     false, false, false);
    ContactRow expected{};
    map.fillAtCoordinates(frame, usable, up, expected.data(), scalars, vectors, matrices);

    constexpr btScalar tolerance = 1e-13;
    const bool geometryMatches = insideSharedFace(&front, removedPoint, endOutward) &&
                                 !insideSharedFace(&front, usablePoint, -up) &&
                                 btFabs(expected[6] - (1 - crease.fraction * usable.fraction)) < tolerance &&
                                 btFabs(expected[7] - crease.fraction * usable.fraction) < tolerance;
    auto& settings = world.getSolverInfo();
    settings.m_timeStep = btScalar(1) / 60;
    settings.m_numIterations = 20;
    solver.solveMultiBodyGroup(bodies, 2, &manifold, 1, nullptr, 0, nullptr, 0, settings, nullptr, &dispatcher);
    const bool survived = manifold->getNumContacts() == 1 &&
                          manifold->getContactPoint(0).getPositionWorldOnA() == usablePoint;

    double rowError = 0;
    for (size_t index = 0; index < expected.size(); ++index) {
        rowError = std::max(rowError, btFabs(solver.observed[index] - expected[index]));
    }
    const bool passed = geometryMatches && survived && solver.rows == 1 && rowError < tolerance;
    std::printf("witness rows side=%c removed slot=%d max row error=%.3g %s\n",
                materialOnA ? 'A' : 'B', removedFirst ? 0 : 1, rowError, passed ? "ok" : "FAIL");

    dispatcher.releaseManifold(manifold);
    world.removeRigidBody(&ground);
    world.removeCollisionObject(&rear);
    world.removeCollisionObject(&front);
    world.removeMultiBody(&fixture.tree);
    return passed;
}
} // namespace

int main() {
    bool passed = geometry();
    passed &= jacobian();
    passed &= loads();
    passed &= installedHulls();
    passed &= validation();
    passed &= massless();
    passed &= ridgeCarriesBothWheels();
    for (const bool materialOnA : {true, false}) {
        for (const bool removedFirst : {false, true}) {
            passed &= witnessSlotAfterFiltering(materialOnA, removedFirst);
        }
    }
    std::printf("interpolated_crease %s\n", passed ? "passed" : "FAILED");
    return passed ? 0 : 1;
}
