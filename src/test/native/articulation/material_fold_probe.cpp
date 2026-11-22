#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraintSolver.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "material_span_hull.h"
#include <array>
#include <cstdio>

namespace {
using namespace material_surface;
const btVector3 zero(0, 0, 0);
const btVector3 director(0, 0, 1);
const OwnerPoint left{-1, {-1, 0, 0}};
const OwnerPoint fold{0, {0, 0, 0}};
const OwnerPoint right{-1, {1, 0, 0}};
constexpr double halfHeight = .125;
constexpr double halfWidth = .25;
constexpr double dt = 1.0 / 60;

// Intersect the two offset planes in the section transverse to the director
// by Cramer's rule. This also gives an independent material point to perturb.
btVector3 reference(const std::array<btVector3, 3>& points, const btVector3& axis,
                    bool second, Coordinates c) {
    const auto n = axis.cross(points[1] - points[0]).normalized();
    const auto m = axis.cross(points[2] - points[1]).normalized();
    const auto shared = (m.cross(axis) + axis.cross(n)) / n.dot(m.cross(axis));
    const auto a = second ? points[1] + c.height * shared : points[0] + c.height * n;
    const auto b = second ? points[2] + c.height * m : points[1] + c.height * shared;
    return a.lerp(b, c.fraction) + c.width * axis;
}

bool checkVirtualWork() {
    const std::array<btVector3, 3> points{left.local, btVector3(-.25, .375, .14), right.local};
    const auto axis = btVector3(.07, -.13, 1).normalized();
    const btVector3 load(.31, -.24, .47);
    constexpr double delta = 1e-6;
    double maxWorkError = 0;
    double maxCoordinateError = 0;
    for (int side = 0; side < 2; ++side) {
        auto frame = SpanFrame::between(points[side], points[side + 1], axis);
        frame.shareFace(side == 1, side == 1 ? points[1] - points[0] : points[2] - points[1]);
        for (double s : {0., .37, 1.}) {
            for (double h : {-halfHeight, halfHeight}) {
                const Coordinates c{s, h, halfWidth};
                const auto location = reference(points, axis, side, c);
                const auto read = frame.locate(location);
                maxCoordinateError = std::max({maxCoordinateError, frame.point(c).distance(location),
                        btFabs(read.fraction - s), btFabs(read.height - h), btFabs(read.width - halfWidth)});
                const auto forces = frame.reaction(c, load);
                const std::array<btVector3, 3> ordered = side == 0
                        ? std::array<btVector3, 3>{forces.first, forces.second, forces.neighbor}
                        : std::array<btVector3, 3>{forces.neighbor, forces.first, forces.second};
                for (int component = 0; component < 3; ++component) {
                    for (int owner = 0; owner < 3; ++owner) {
                        auto plus = points;
                        auto minus = points;
                        plus[owner][component] += delta;
                        minus[owner][component] -= delta;
                        const auto derivative = (reference(plus, axis, side, c) - reference(minus, axis, side, c)) / (2 * delta);
                        maxWorkError = std::max(maxWorkError, btFabs(ordered[owner][component] - load.dot(derivative)));
                    }
                    btVector3 rotation(0, 0, 0);
                    rotation[component] = 1;
                    const auto plus = axis.rotate(rotation, delta);
                    const auto minus = axis.rotate(rotation, -delta);
                    const auto derivative = (reference(points, plus, side, c) - reference(points, minus, side, c)) / (2 * delta);
                    maxWorkError = std::max(maxWorkError, btFabs(forces.torque[component] - load.dot(derivative)));
                }
            }
        }
    }
    std::printf("fold virtualWorkError=%.12g coordinateError=%.12g\n", maxWorkError, maxCoordinateError);
    return maxWorkError < 1e-8 && maxCoordinateError < 1e-12;
}

bool checkCachedEndWitness() {
    // Replay the crease geometry immediately before the original exception.
    const double spanLengthX = .70043418909235999;
    const std::array<btVector3, 3> points{btVector3(spanLengthX - 2, -.375, 0), zero,
                                        btVector3(spanLengthX, -.375, 0)};
    auto frame = SpanFrame::between(points[1], points[2], director);
    frame.shareFace(true, points[1] - points[0]);
    const btTransform pose(btQuaternion::getIdentity(), btVector3(66.5 - spanLengthX, -54, .5));
    const auto crease = reference(points, director, true, {0, halfHeight, -halfWidth});
    const auto world = pose * crease;
    const auto local = pose.invXform(world);
    const auto coordinates = frame.locateCachedWitness(local, world);
    const auto reconstructed = pose * frame.point(coordinates);
    std::printf("cached fold fraction=%.12g world point error M=%.12g\n",
                coordinates.fraction, reconstructed.distance(world));

    auto rejected = false;
    try {
        // This point is genuinely outside the span, even at this world scale.
        const auto beyond = pose * (crease - btVector3(1e-8, 0, 0));
        frame.locateCachedWitness(pose.invXform(beyond), beyond);
    } catch (const std::domain_error&) {
        rejected = true;
    }
    return coordinates.fraction == 0 && reconstructed.distance(world) < 1e-14 && rejected;
}

btVector3 hullCorner(const ContactCollider& carrier, int index) {
    const auto* shape = static_cast<const btConvexHullShape*>(carrier.getCollisionShape());
    return carrier.getWorldTransform() * shape->getUnscaledPoints()[index];
}

bool inspect(double initialSpeed) {
    btDefaultCollisionConfiguration configuration;
    btCollisionDispatcher dispatcher(&configuration);
    btDbvtBroadphase broadphase;
    btMultiBodyConstraintSolver solver;
    btMultiBodyDynamicsWorld world(&dispatcher, &broadphase, &solver, &configuration);
    btMultiBody tree(1, 5, btVector3(1, 1, 1), true, false);
    tree.setupPrismatic(0, 3, btVector3(1, 1, 1), -1, btQuaternion::getIdentity(),
                        btVector3(1, 0, 0), btVector3(-.25, .375, 0), zero, true);
    tree.finalizeMultiDof();
    tree.setLinearDamping(0);
    tree.setAngularDamping(0);
    tree.setJointVel(0, initialSpeed);
    ContactCollider a(&tree, -1);
    ContactCollider b(&tree, 0);
    a.bind(left, fold, -1, director, AdjacentSpan{right, false, 0});
    b.bind(fold, right, -1, director, AdjacentSpan{left, true, -1});
    tree.setBaseCollider(&a);
    tree.getLink(0).m_collider = &b;
    SpanHull first(a, halfHeight, halfWidth);
    SpanHull second(b, halfHeight, halfWidth);
    world.setGravity(zero);
    world.getSolverInfo().m_numIterations = 20;
    world.addMultiBody(&tree);
    world.forwardKinematics();
    b.setWorldTransform(spanCarrierPose(tree, 0));
    first.refresh(world);
    second.refresh(world);
    world.addCollisionObject(&a, 1, 0);
    world.addCollisionObject(&b, 1, 0);
    double maxGap = 0;
    double maxOffsetError = 0;
    double maxTravelError = 0;
    for (int step = 0; step <= 3; ++step) {
        if (step > 0) {
            world.stepSimulation(dt, 0, dt);
            first.refresh(world);
            second.refresh(world);
        }
        const auto pin = tree.localPosToWorld(0, zero);
        maxTravelError = std::max(maxTravelError, btFabs(pin.x() - (-.25 + initialSpeed * dt * step)));
        const auto leftNormal = director.cross(pin - left.local).normalized();
        const auto rightNormal = director.cross(right.local - pin).normalized();
        for (int i = 0; i < 4; ++i) {
            const auto p = hullCorner(a, i);
            const auto q = hullCorner(b, 4 + i);
            maxGap = std::max(maxGap, p.distance(q));
            const auto expected = i < 2 ? -halfHeight : halfHeight;
            for (const auto& normal : {leftNormal, rightNormal}) {
                maxOffsetError = std::max(maxOffsetError, btFabs((p - pin).dot(normal) - expected));
            }
        }
    }
    world.removeCollisionObject(&b);
    world.removeCollisionObject(&a);
    world.removeMultiBody(&tree);
    std::printf("fold speed=%.3g gapM=%.12g offsetErrorM=%.12g travelErrorM=%.12g\n",
                initialSpeed, maxGap, maxOffsetError, maxTravelError);
    return maxGap < 1e-12 && maxOffsetError < 1e-12 && maxTravelError < 1e-12;
}
}

int main() {
    const bool advancing = inspect(.6);
    const bool retreating = inspect(-.6);
    const bool virtualWork = checkVirtualWork();
    const bool cachedWitness = checkCachedEndWitness();
    return advancing && retreating && virtualWork && cachedWitness ? 0 : 1;
}
