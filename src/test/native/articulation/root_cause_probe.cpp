// Read-only diagnostics for frozen finite-step candidates. Solver policy,
// physical inputs, tolerances and existing regression assertions stay unchanged.
// Build and evidence scope: ROOT_CAUSE_DIAGNOSTICS.md.
#include "root_cause_scenarios.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {

using implicit_planar::Body;
using implicit_planar::Capture;
using implicit_planar::linear;
using implicit_planar::norm;
using implicit_planar::Vec;
using implicit_planar::World;
using root_cause::Scheme;
using root_cause::timeStepSeconds;
using root_cause::traceStepCount;

double planarCross(double y, double z, double otherY, double otherZ) {
    return y * otherZ - z * otherY;
}

Vec totalMomentum(const std::vector<Body>& bodies) {
    Vec result{};
    for (const auto& body : bodies) {
        result[0] += body.mass * body.v[0];
        result[1] += body.mass * body.v[1];
        result[2] += body.inertia * body.v[2] +
                     body.mass * planarCross(body.q[0], body.q[1], body.v[0], body.v[1]);
    }
    return result;
}

std::vector<double> bodyVelocities(const std::vector<Body>& bodies) {
    std::vector<double> result(3 * bodies.size());
    for (size_t body = 0; body < bodies.size(); ++body) {
        for (int axis = 0; axis < 3; ++axis) {
            result[3 * body + axis] = bodies[body].v[axis];
        }
    }
    return result;
}

void traceStaticStartup(Scheme scheme) {
    auto world = root_cause::makeStaticWorld(scheme);
    for (int step = 0; step < traceStepCount; ++step) {
        world.step(timeStepSeconds);

        std::printf("{\"kind\":\"static\",\"scheme\":\"%s\",\"step\":%d,"
                    "\"y\":%.17g,\"v\":%.17g,\"plateY\":%.17g,\"plateV\":%.17g,"
                    "\"support\":%.17g,\"residual\":%.17g}\n",
                    root_cause::schemeName(scheme),
                    step + 1,
                    world.bodies[0].q[0],
                    world.bodies[0].v[0],
                    world.bodies[1].q[0],
                    world.bodies[1].v[0],
                    world.normalImpulse,
                    world.residual);
    }
}

double forceArmMismatch(const World& world, const std::vector<Body>& before) {
    double result = 0;
    for (size_t index = 0; index < world.captures.size(); ++index) {
        const auto& capture = world.captures[index];
        const auto endA = point(world.bodies[capture.a], capture.pa);
        const auto endB = point(world.bodies[capture.b], capture.pb);
        const auto forceA =
            world.forcePoint(before[capture.a], world.bodies[capture.a], capture.pa);
        const auto forceB =
            world.forcePoint(before[capture.b], world.bodies[capture.b], capture.pb);
        const auto referenceA = world.momentum ? forceA : endA;
        const auto referenceB = world.momentum ? forceB : endB;
        const auto impulse = world.captureImpulses[index];

        result += planarCross(forceA.ry - referenceA.ry - (forceB.ry - referenceB.ry),
                              forceA.rz - referenceA.rz - (forceB.rz - referenceB.rz),
                              impulse[0],
                              impulse[1]);
    }
    return result;
}

double orbitalUpdateMismatch(const World& world, const std::vector<Body>& before) {
    double result = 0;
    if (!world.momentum) {
        // Backward COM integration uses q1=q0+h*v1. Relative to a couple at the
        // final endpoints, orbital momentum adds -h*m*cross(v1, v1-v0).
        for (size_t index = 0; index < before.size(); ++index) {
            const auto& oldBody = before[index];
            const auto& newBody = world.bodies[index];
            result -= timeStepSeconds * oldBody.mass *
                      planarCross(newBody.v[0],
                                  newBody.v[1],
                                  newBody.v[0] - oldBody.v[0],
                                  newBody.v[1] - oldBody.v[1]);
        }
    }
    return result;
}

double residualAngularImpulse(const World& world, const std::vector<Body>& before) {
    const auto velocities = bodyVelocities(world.bodies);
    const auto residual = world.equations(before, velocities, timeStepSeconds);
    double result = 0;

    // Translational residuals have units m/s, rotational residuals rad/s.
    // Mass/inertia and the scheme's COM turn them into angular impulse.
    for (size_t index = 0; index < before.size(); ++index) {
        const auto& oldBody = before[index];
        const auto& newBody = world.bodies[index];
        const double y = world.momentum ? .5 * (oldBody.q[0] + newBody.q[0]) : newBody.q[0];
        const double z = world.momentum ? .5 * (oldBody.q[1] + newBody.q[1]) : newBody.q[1];

        result += newBody.inertia * residual[3 * index + 2] +
                  newBody.mass * planarCross(y, z, residual[3 * index], residual[3 * index + 1]);
    }
    return result;
}

void auditAngularBalance(Scheme scheme) {
    auto world = root_cause::makePulseWorld(scheme);
    double totalDefect = 0;
    double totalPrediction = 0;
    double maxIdentityError = 0;
    double totalOrbitalMismatch = 0;
    double totalArmMismatch = 0;
    double totalResidualImpulse = 0;

    for (int step = 0; step < traceStepCount; ++step) {
        const auto before = world.bodies;
        const auto oldMomentum = totalMomentum(before);
        world.step(timeStepSeconds);
        const auto newMomentum = totalMomentum(world.bodies);

        const double armMismatch = forceArmMismatch(world, before);
        const double orbitalMismatch = orbitalUpdateMismatch(world, before);
        const double residualImpulse = residualAngularImpulse(world, before);
        const double actual = newMomentum[2] - oldMomentum[2] - world.endpointAngularImpulse;
        const double predicted = armMismatch + orbitalMismatch + residualImpulse;

        maxIdentityError = std::max(maxIdentityError, std::abs(actual - predicted));
        totalDefect += actual;
        totalPrediction += predicted;
        totalOrbitalMismatch += orbitalMismatch;
        totalArmMismatch += armMismatch;
        totalResidualImpulse += residualImpulse;
    }

    std::printf("{\"kind\":\"angular\",\"scheme\":\"%s\",\"actualDefect\":%.17g,"
                "\"predictedDefect\":%.17g,\"maxIdentityError\":%.17g,\"forceArmMismatch\":%.17g,"
                "\"orbitalUpdateMismatch\":%.17g,\"residualTorque\":%.17g}\n",
                root_cause::schemeName(scheme),
                totalDefect,
                totalPrediction,
                maxIdentityError,
                totalArmMismatch,
                totalOrbitalMismatch,
                totalResidualImpulse);
}

void auditDampingWork(Scheme scheme) {
    auto world = root_cause::makePulseWorld(scheme);
    const auto before = world.bodies;
    const double initialEnergy = world.energy();
    world.step(timeStepSeconds);

    double dampingWork = 0;
    double springWork = 0;
    for (const auto& capture : world.captures) {
        const auto forceA =
            world.forcePoint(before[capture.a], world.bodies[capture.a], capture.pa);
        const auto forceB =
            world.forcePoint(before[capture.b], world.bodies[capture.b], capture.pb);
        const auto middleVelocityA =
            speed(world.forceBody(before[capture.a], world.bodies[capture.a]), forceA);
        const auto middleVelocityB =
            speed(world.forceBody(before[capture.b], world.bodies[capture.b]), forceB);
        const auto dampingVelocityA = speed(
            world.endpointDamping ? world.bodies[capture.a]
                                  : world.forceBody(before[capture.a], world.bodies[capture.a]),
            forceA);
        const auto dampingVelocityB = speed(
            world.endpointDamping ? world.bodies[capture.b]
                                  : world.forceBody(before[capture.b], world.bodies[capture.b]),
            forceB);

        // Work uses the velocity conjugate to displacement. Mixing midpoint
        // displacement with endpoint damping makes this dot product indefinite.
        dampingWork -= timeStepSeconds * world.damping *
                       ((middleVelocityA[0] - middleVelocityB[0]) *
                            (dampingVelocityA[0] - dampingVelocityB[0]) +
                        (middleVelocityA[1] - middleVelocityB[1]) *
                            (dampingVelocityA[1] - dampingVelocityB[1]));

        const auto oldA = point(before[capture.a], capture.pa);
        const auto oldB = point(before[capture.b], capture.pb);
        const auto newA = point(world.bodies[capture.a], capture.pa);
        const auto newB = point(world.bodies[capture.b], capture.pb);
        springWork -=
            .5 * world.stiffness *
            ((newA.y - newB.y) * (newA.y - newB.y) + (newA.z - newB.z) * (newA.z - newB.z) -
             (oldA.y - oldB.y) * (oldA.y - oldB.y) - (oldA.z - oldB.z) * (oldA.z - oldB.z));
    }

    std::printf("{\"kind\":\"damping\",\"scheme\":\"%s\",\"stepEnergyChange\":%.17g,"
                "\"dampingWork\":%.17g,\"springWork\":%.17g,\"identityError\":%.17g}\n",
                root_cause::schemeName(scheme),
                world.energy() - initialEnergy,
                dampingWork,
                springWork,
                std::abs(world.energy() - initialEnergy - dampingWork));
}

void printRadialImpulseDifference(const char* kind,
                                  const World& world,
                                  const std::vector<Body>& before,
                                  const std::vector<Body>& after,
                                  const Capture& capture,
                                  double epsilon,
                                  int axis) {
    const auto impulse = world.captureImpulse(before, after, capture, timeStepSeconds);
    auto baseline = world;
    baseline.radialDissipation = false;
    const auto original = baseline.captureImpulse(before, after, capture, timeStepSeconds);

    std::printf("{\"kind\":\"%s\",\"epsilon\":%.17g,\"axis\":%d,"
                "\"addedYImpulse\":%.17g,\"addedZImpulse\":%.17g}\n",
                kind,
                epsilon,
                axis,
                impulse[0] - original[0],
                impulse[1] - original[1]);
}

void auditRadialLimits() {
    auto world = root_cause::makeRadialLimitWorld();
    const Capture capture{0, 1, {0, 0}, {0, 0}};
    const auto before = world.bodies;

    // Evaluate the frozen constitutive mapping directly. At zero separation,
    // its added normalized radial term has direction-dependent limits.
    for (double epsilon : {1e-4, 1e-8, 1e-12}) {
        for (int axis = 0; axis < 2; ++axis) {
            auto after = before;
            after[0].q[axis] = epsilon;
            printRadialImpulseDifference(
                "radial-limit", world, before, after, capture, epsilon, axis);
        }
    }

    // Confirm the ambiguity on reachable midpoint states as well:
    // eMid=e0+h*(u0+u1)/4. Fix e0 and u0, then vary only trial u1.
    world.bodies[0].q[0] = .0001;
    const auto reachableBefore = world.bodies;
    for (double epsilon : {1e-8, 1e-12}) {
        for (int axis = 0; axis < 2; ++axis) {
            std::vector<double> trialVelocity(6, 0);
            for (int dimension = 0; dimension < 2; ++dimension) {
                trialVelocity[dimension] =
                    4 * 60 * ((axis == dimension ? epsilon : 0) - reachableBefore[0].q[dimension]) -
                    reachableBefore[0].v[dimension];
            }

            const auto after = world.state(reachableBefore, trialVelocity, timeStepSeconds);
            printRadialImpulseDifference(
                "radial-reachable-limit", world, reachableBefore, after, capture, epsilon, axis);
        }
    }
}

std::vector<double> replayNewtonJacobian(const World& world,
                                         const std::vector<Body>& before,
                                         const std::vector<double>& trialVelocity) {
    const int dimension = trialVelocity.size();
    std::vector<double> jacobian(dimension * dimension);

    // Deliberately replay the frozen solver's central difference, rather than
    // changing its derivative or choosing a step that improves convergence.
    for (int column = 0; column < dimension; ++column) {
        auto plus = trialVelocity;
        auto minus = trialVelocity;
        const double increment = root_cause::finiteDifferenceVelocityIncrement *
                                 std::max(1., std::abs(trialVelocity[column]));
        plus[column] += increment;
        minus[column] -= increment;

        const auto plusResidual = world.equations(before, plus, timeStepSeconds);
        const auto minusResidual = world.equations(before, minus, timeStepSeconds);
        for (int row = 0; row < dimension; ++row) {
            jacobian[row * dimension + column] =
                (plusResidual[row] - minusResidual[row]) / (2 * increment);
        }
    }
    return jacobian;
}

double minimumCaptureSeparation(const World& world,
                                const std::vector<Body>& before,
                                const std::vector<double>& trialVelocity) {
    const auto trialState = world.state(before, trialVelocity, timeStepSeconds);
    double result = std::numeric_limits<double>::infinity();
    for (const auto& capture : world.captures) {
        const auto a = world.forcePoint(before[capture.a], trialState[capture.a], capture.pa);
        const auto b = world.forcePoint(before[capture.b], trialState[capture.b], capture.pb);
        result = std::min(result, std::hypot(a.y - b.y, a.z - b.z));
    }
    return result;
}

void auditRadialNewtonFailure() {
    auto world = root_cause::makePulseWorld(Scheme::Radial);
    int failedStep = 0;
    for (; failedStep < traceStepCount; ++failedStep) {
        try {
            world.step(timeStepSeconds);
        } catch (const std::runtime_error&) {
            break;
        }
    }
    if (failedStep == traceStepCount) {
        throw std::runtime_error("radial frozen failure did not reproduce");
    }
    std::printf("{\"kind\":\"radial-rejected-step\",\"step\":%d}\n", failedStep + 1);

    // Retain the failed input and replay exactly 20 uncommitted Newton updates.
    const auto before = world.bodies;
    auto trialVelocity = bodyVelocities(before);
    const int dimension = trialVelocity.size();
    for (int iteration = 0; iteration < root_cause::newtonUpdateLimit; ++iteration) {
        const auto residual = world.equations(before, trialVelocity, timeStepSeconds);
        const auto jacobian = replayNewtonJacobian(world, before, trialVelocity);
        auto rightHandSide = residual;
        for (auto& value : rightHandSide) {
            value = -value;
        }
        const auto update = linear(jacobian, rightHandSide);
        const double minSeparation = minimumCaptureSeparation(world, before, trialVelocity);

        std::printf("{\"kind\":\"radial-newton\",\"iteration\":%d,\"residual\":%.17g,"
                    "\"updateNorm\":%.17g,\"minSeparation\":%.17g}\n",
                    iteration,
                    norm(residual),
                    norm(update),
                    minSeparation);

        for (int index = 0; index < dimension; ++index) {
            trialVelocity[index] += update[index];
        }
    }
    std::printf("{\"kind\":\"radial-final\",\"residual\":%.17g}\n",
                norm(world.equations(before, trialVelocity, timeStepSeconds)));
}

void auditContactVelocity() {
    auto world = root_cause::makeContactWorld();
    for (int step = 0; step < 8; ++step) {
        world.step(timeStepSeconds);
        const auto& body = world.bodies[0];

        std::printf("{\"kind\":\"contact-alias\",\"step\":%d,\"y\":%.17g,\"v\":%.17g,"
                    "\"support\":%.17g,\"kineticJ\":%.17g}\n",
                    step + 1,
                    body.q[0],
                    body.v[0],
                    world.normalImpulse,
                    .5 * 50 * body.v[0] * body.v[0]);
    }
}

} // namespace

int main() {
    try {
        for (const auto scheme : root_cause::schemes) {
            traceStaticStartup(scheme);
        }
        for (const auto scheme : {Scheme::Backward, Scheme::Midpoint}) {
            auditAngularBalance(scheme);
        }
        for (const auto scheme : {Scheme::Midpoint, Scheme::EndpointDamping}) {
            auditDampingWork(scheme);
        }
        auditRadialLimits();
        auditRadialNewtonFailure();
        auditContactVelocity();
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "root cause diagnostic failed: %s\n", error.what());
        return 1;
    }
}
