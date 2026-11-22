// Isolated double-precision planar finite-step candidates. World COM/angle
// coordinates are an oracle for unconstrained planar links, not a general
// articulated solver. Scheme variants remain explicit executable candidates.
#pragma once
#include "../../../main/native/articulation/dense_linear_solve.h"
#include <array>
#include <vector>
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <cstdio>
#include <utility>

namespace implicit_planar {
using Vec = std::array<double, 3>; // world Y, Z, rotation about X

struct Body {
    double mass;
    double inertia;
    Vec q{};
    Vec v{};
};

struct Capture {
    int a;
    int b;
    std::array<double, 2> pa;
    std::array<double, 2> pb;
};

struct Point {
    double y;
    double z;
    double ry;
    double rz;
};

inline Point point(const Body& body, const std::array<double, 2>& local) {
    const double cosine = std::cos(body.q[2]);
    const double sine = std::sin(body.q[2]);
    const double y = cosine * local[0] - sine * local[1];
    const double z = sine * local[0] + cosine * local[1];
    return {body.q[0] + y, body.q[1] + z, y, z};
}
// Integral of the point Jacobian along the uncommitted full-step path. This
// satisfies Jbar*(q1-q0) = point(q1)-point(q0), including large rotations.
inline Point
discretePoint(const Body& before, const Body& after, const std::array<double, 2>& local) {
    Body middle = after;
    middle.q[2] = .5 * (before.q[2] + after.q[2]);
    auto result = point(middle, local);
    const double halfAngle = .5 * (after.q[2] - before.q[2]);
    const double sinc =
        std::abs(halfAngle) < 1e-4
            ? 1 - halfAngle * halfAngle / 6 + halfAngle * halfAngle * halfAngle * halfAngle / 120
            : std::sin(halfAngle) / halfAngle;
    result.ry *= sinc;
    result.rz *= sinc;
    return result;
}

inline std::array<double, 2> speed(const Body& body, const Point& point) {
    return {body.v[0] - body.v[2] * point.rz, body.v[1] + body.v[2] * point.ry};
}

inline void add(std::vector<Vec>& impulses, int owner, const Point& point, double y, double z) {
    impulses[owner][0] += y;
    impulses[owner][1] += z;
    impulses[owner][2] += point.ry * z - point.rz * y;
}

inline double norm(const std::vector<double>& values) {
    double result = 0;
    for (double value : values) {
        if (!std::isfinite(value)) {
            return INFINITY;
        }
        result = std::max(result, std::abs(value));
    }
    return result;
}

inline std::vector<double> linear(std::vector<double> matrix, std::vector<double> rhs) {
    std::vector<double> result;
    if (!articulation::solveDenseLinear(std::move(matrix), std::move(rhs), result)) {
        throw std::runtime_error("implicit planar singular Newton system");
    }
    return result;
}
struct World {
    std::vector<Body> bodies;
    std::vector<Capture> captures;

    // SI constitutive parameters. These remain identical in every candidate.
    double stiffness = 1152000000.;
    double damping = 19200000.;
    double gravity = -9.81;

    bool support = true;
    bool discrete = true;
    bool momentum = false;
    bool radialDissipation = false;
    bool endpointDamping = false;
    // Select an exact active derivative for the support complementarity rows.
    // Historical candidates retain their central-difference path by default.
    bool activeContactDerivative = false;
    int supportBody = 4;
    double floor = -.1;
    double halfExtent = .1;

    // The legacy residual is a mixed infinity norm: linear m/s, angular rad/s,
    // and contact impulse/mass or gap/dt. It is not a uniform physical unit.
    double residual = 0;
    double normalImpulse = 0;
    double workBalanceError = 0;
    double constitutiveError = 0;
    double displacementError = 0;
    double endpointAngularImpulse = 0;
    double angularBalanceError = 0;
    int iterations = 0;
    std::vector<std::array<double, 2>> captureImpulses;

    Point
    forcePoint(const Body& before, const Body& after, const std::array<double, 2>& local) const {
        if (momentum) {
            const auto oldPoint = point(before, local);
            const auto newPoint = point(after, local);
            return {.5 * (oldPoint.y + newPoint.y),
                    .5 * (oldPoint.z + newPoint.z),
                    .5 * (oldPoint.ry + newPoint.ry),
                    .5 * (oldPoint.rz + newPoint.rz)};
        }
        return discrete ? discretePoint(before, after, local) : point(after, local);
    }

    Body forceBody(const Body& before, const Body& after) const {
        auto result = after;
        if (momentum) {
            for (int axis = 0; axis < 3; ++axis) {
                result.v[axis] = .5 * (before.v[axis] + after.v[axis]);
            }
        }
        return result;
    }

    std::array<double, 2> captureImpulse(const std::vector<Body>& before,
                                         const std::vector<Body>& after,
                                         const Capture& capture,
                                         double dt) const {
        const auto forceA = forcePoint(before[capture.a], after[capture.a], capture.pa);
        const auto forceB = forcePoint(before[capture.b], after[capture.b], capture.pb);
        const auto errorPointA = momentum ? forceA : point(after[capture.a], capture.pa);
        const auto errorPointB = momentum ? forceB : point(after[capture.b], capture.pb);
        const auto velocityA = speed(
            endpointDamping ? after[capture.a] : forceBody(before[capture.a], after[capture.a]),
            forceA);
        const auto velocityB = speed(
            endpointDamping ? after[capture.b] : forceBody(before[capture.b], after[capture.b]),
            forceB);
        std::array<double, 2> impulse = {
            -dt * (stiffness * (errorPointA.y - errorPointB.y) +
                   damping * (velocityA[0] - velocityB[0])),
            -dt * (stiffness * (errorPointA.z - errorPointB.z) +
                   damping * (velocityA[1] - velocityB[1])),
        };

        if (momentum && radialDissipation) {
            const double length =
                std::hypot(errorPointA.y - errorPointB.y, errorPointA.z - errorPointB.z);
            if (length > 0) {
                const double normalY = (errorPointA.y - errorPointB.y) / length;
                const double normalZ = (errorPointA.z - errorPointB.z) / length;
                const double radialDisplacement = dt * (normalY * (velocityA[0] - velocityB[0]) +
                                                        normalZ * (velocityA[1] - velocityB[1]));
                impulse[0] -= .5 * dt * stiffness * radialDisplacement * normalY;
                impulse[1] -= .5 * dt * stiffness * radialDisplacement * normalZ;
            }
        }
        return impulse;
    }

    std::array<double, 2> corner(int index) const {
        return {index < 2 ? -halfExtent : halfExtent, index % 2 ? halfExtent : -halfExtent};
    }
    void validate(double dt) const {
        if (!(dt > 0) || !std::isfinite(dt) || !(stiffness > 0) || !std::isfinite(stiffness) ||
            damping < 0 || !std::isfinite(damping) || !std::isfinite(gravity)) {
            throw std::invalid_argument("implicit planar invalid dt/constitutive parameters");
        }
        if (bodies.empty()) {
            throw std::invalid_argument("implicit planar needs dynamic bodies");
        }
        for (const auto& body : bodies) {
            if (!(body.mass > 0) || !(body.inertia > 0) || !std::isfinite(body.mass) ||
                !std::isfinite(body.inertia)) {
                throw std::invalid_argument("implicit planar invalid material mass/inertia");
            }
            for (int axis = 0; axis < 3; ++axis) {
                if (!std::isfinite(body.q[axis]) || !std::isfinite(body.v[axis])) {
                    throw std::invalid_argument("implicit planar nonfinite state");
                }
            }
        }
        for (const auto& capture : captures) {
            if (capture.a < 0 || capture.b < 0 || size_t(capture.a) >= bodies.size() ||
                size_t(capture.b) >= bodies.size()) {
                throw std::invalid_argument("implicit planar capture owner out of range");
            }
            for (double value : capture.pa) {
                if (!std::isfinite(value)) {
                    throw std::invalid_argument("implicit planar nonfinite pivot");
                }
            }
            for (double value : capture.pb) {
                if (!std::isfinite(value)) {
                    throw std::invalid_argument("implicit planar nonfinite pivot");
                }
            }
        }
        if (support && (supportBody < 0 || size_t(supportBody) >= bodies.size() ||
                        !(halfExtent > 0) || !std::isfinite(halfExtent) || !std::isfinite(floor))) {
            throw std::invalid_argument("implicit planar invalid support geometry");
        }
    }

    std::vector<Body>
    state(const std::vector<Body>& before, const std::vector<double>& iterate, double dt) const {
        auto result = before;
        for (size_t body = 0; body < result.size(); ++body) {
            for (int axis = 0; axis < 3; ++axis) {
                const double velocity = iterate[3 * body + axis];
                result[body].v[axis] = velocity;
                const double delta =
                    momentum ? dt * .5 * (before[body].v[axis] + velocity) : dt * velocity;
                result[body].q[axis] = before[body].q[axis] +
                                       (momentum && axis == 2 ? 2 * std::atan(.5 * delta) : delta);
            }
        }
        return result;
    }

    std::vector<double> equations(const std::vector<Body>& before,
                                  const std::vector<double>& iterate,
                                  double dt) const {
        const auto next = state(before, iterate, dt);
        const size_t velocityCount = 3 * bodies.size();
        std::vector<Vec> impulses(bodies.size(), Vec{});
        for (size_t body = 0; body < bodies.size(); ++body) {
            impulses[body][0] = dt * bodies[body].mass * gravity;
        }
        for (const auto& capture : captures) {
            const auto forceA = forcePoint(before[capture.a], next[capture.a], capture.pa);
            const auto forceB = forcePoint(before[capture.b], next[capture.b], capture.pb);
            const auto impulse = captureImpulse(before, next, capture, dt);
            add(impulses, capture.a, forceA, impulse[0], impulse[1]);
            add(impulses, capture.b, forceB, -impulse[0], -impulse[1]);
        }
        if (support) {
            for (int index = 0; index < 4; ++index) {
                const auto local = corner(index);
                const auto force = forcePoint(before[supportBody], next[supportBody], local);
                add(impulses, supportBody, force, iterate[velocityCount + index], 0);
            }
        }

        std::vector<double> result(iterate.size());
        for (size_t body = 0; body < bodies.size(); ++body) {
            for (int axis = 0; axis < 3; ++axis) {
                result[3 * body + axis] =
                    iterate[3 * body + axis] - before[body].v[axis] -
                    impulses[body][axis] / (axis == 2 ? bodies[body].inertia : bodies[body].mass);
            }
        }
        if (support) {
            for (int index = 0; index < 4; ++index) {
                const auto endpoint = point(next[supportBody], corner(index));
                result[velocityCount + index] =
                    std::min(iterate[velocityCount + index] / bodies[supportBody].mass,
                             (endpoint.y - floor) / dt);
            }
        }
        return result;
    }
    std::vector<double> newtonJacobian(const std::vector<Body>& before,
                                       const std::vector<double>& iterate,
                                       double dt) const {
        const size_t count = iterate.size();
        std::vector<double> matrix(count * count);
        for (size_t column = 0; column < count; ++column) {
            auto plus = iterate;
            auto minus = iterate;
            const double increment = 1e-6 * std::max(1., std::abs(iterate[column]));
            plus[column] += increment;
            minus[column] -= increment;
            const auto upper = equations(before, plus, dt);
            const auto lower = equations(before, minus, dt);
            for (size_t row = 0; row < count; ++row) {
                matrix[row * count + column] = (upper[row] - lower[row]) / (2 * increment);
            }
        }

        if (support && activeContactDerivative) {
            // min(lambda/m, gap/h) is nonsmooth. A central difference straddles
            // its branches, even at a correct equilibrium. Use one generalized
            // derivative at the current iterate, with no tolerance dead band.
            const size_t velocityCount = 3 * bodies.size();
            const auto trial = state(before, iterate, dt);
            const auto& body = trial[supportBody];
            const double translationFactor = momentum ? .5 : 1.;
            const double angularDelta = dt * .5 * (before[supportBody].v[2] + body.v[2]);
            const double angularFactor =
                momentum ? .5 / (1 + .25 * angularDelta * angularDelta) : 1.;

            for (int cornerIndex = 0; cornerIndex < 4; ++cornerIndex) {
                const size_t row = velocityCount + cornerIndex;
                const auto endpoint = point(body, corner(cornerIndex));
                const double impulseVelocity = iterate[row] / body.mass;
                const double gapVelocity = (endpoint.y - floor) / dt;
                for (size_t column = 0; column < count; ++column) {
                    matrix[row * count + column] = 0;
                }
                if (gapVelocity <= impulseVelocity) {
                    matrix[row * count + 3 * supportBody] = translationFactor;
                    matrix[row * count + 3 * supportBody + 2] = -endpoint.rz * angularFactor;
                } else {
                    matrix[row * count + row] = 1 / body.mass;
                }
            }
        }
        return matrix;
    }
    std::vector<double> solveTrial(const std::vector<Body>& before, double dt) {
        const size_t velocityCount = 3 * bodies.size();
        const size_t count = velocityCount + (support ? 4 : 0);
        std::vector<double> iterate(count, 0);
        for (size_t index = 0; index < velocityCount; ++index) {
            iterate[index] = before[index / 3].v[index % 3];
        }

        // One physical step; Newton trials are never committed as substeps.
        for (iterations = 0; iterations < 20; ++iterations) {
            const auto trialResidual = equations(before, iterate, dt);
            residual = norm(trialResidual);
            if (residual <= 1e-10) {
                break;
            }
            const auto jacobian = newtonJacobian(before, iterate, dt);
            auto rhs = trialResidual;
            for (auto& value : rhs) {
                value = -value;
            }
            const auto update = linear(jacobian, rhs);
            for (size_t index = 0; index < count; ++index) {
                iterate[index] += update[index];
            }
        }

        // Always evaluate the original full equations, including every contact.
        residual = norm(equations(before, iterate, dt));
        if (!std::isfinite(residual) || residual > 1e-8) {
            std::fprintf(
                stderr, "implicit_rejected residual=%.12g iterations=%d\n", residual, iterations);
            throw std::runtime_error("implicit planar step rejected without commit");
        }
        return iterate;
    }

    double
    auditCaptureWork(const std::vector<Body>& before, const std::vector<Body>& next, double dt) {
        double loss = 0;
        endpointAngularImpulse = 0;
        constitutiveError = 0;
        displacementError = 0;
        captureImpulses.clear();

        if (!momentum) {
            for (size_t body = 0; body < bodies.size(); ++body) {
                for (int axis = 0; axis < 3; ++axis) {
                    const double change = next[body].v[axis] - before[body].v[axis];
                    loss += .5 * (axis == 2 ? bodies[body].inertia : bodies[body].mass) * change *
                            change;
                }
            }
        }

        for (const auto& capture : captures) {
            const auto oldA = point(before[capture.a], capture.pa);
            const auto oldB = point(before[capture.b], capture.pb);
            const auto newA = point(next[capture.a], capture.pa);
            const auto newB = point(next[capture.b], capture.pb);
            const auto forceA = forcePoint(before[capture.a], next[capture.a], capture.pa);
            const auto forceB = forcePoint(before[capture.b], next[capture.b], capture.pb);
            const auto errorA = momentum ? forceA : newA;
            const auto errorB = momentum ? forceB : newB;
            const auto velocityA = speed(forceBody(before[capture.a], next[capture.a]), forceA);
            const auto velocityB = speed(forceBody(before[capture.b], next[capture.b]), forceB);
            const auto dampingA = speed(
                endpointDamping ? next[capture.a] : forceBody(before[capture.a], next[capture.a]),
                forceA);
            const auto dampingB = speed(
                endpointDamping ? next[capture.b] : forceBody(before[capture.b], next[capture.b]),
                forceB);

            captureImpulses.push_back(captureImpulse(before, next, capture, dt));
            endpointAngularImpulse += (errorA.y - errorB.y) * captureImpulses.back()[1] -
                                      (errorA.z - errorB.z) * captureImpulses.back()[0];
            const std::array<double, 2> oldError = {oldA.y - oldB.y, oldA.z - oldB.z};
            const std::array<double, 2> newError = {newA.y - newB.y, newA.z - newB.z};
            std::array<double, 2> numericalImpulse{};
            if (momentum && radialDissipation) {
                const double length = std::hypot(errorA.y - errorB.y, errorA.z - errorB.z);
                if (length > 0) {
                    const double normalY = (errorA.y - errorB.y) / length;
                    const double normalZ = (errorA.z - errorB.z) / length;
                    const double radialChange = normalY * (newError[0] - oldError[0]) +
                                                normalZ * (newError[1] - oldError[1]);
                    loss += .5 * stiffness * radialChange * radialChange;
                    numericalImpulse = {-.5 * dt * stiffness * radialChange * normalY,
                                        -.5 * dt * stiffness * radialChange * normalZ};
                }
            }
            for (int axis = 0; axis < 2; ++axis) {
                const double change = newError[axis] - oldError[axis];
                const double velocity = velocityA[axis] - velocityB[axis];
                const double dampingVelocity = dampingA[axis] - dampingB[axis];
                const double elasticError =
                    momentum ? .5 * (oldError[axis] + newError[axis]) : newError[axis];
                loss += (momentum ? 0 : .5 * stiffness * change * change) +
                        dt * damping * velocity * dampingVelocity;
                displacementError = std::max(displacementError, std::abs(change - dt * velocity));

                // Independent endpoint-displacement form of Kelvin-Voigt.
                const double impulse = captureImpulses.back()[axis];
                constitutiveError = std::max(
                    constitutiveError,
                    std::abs(impulse + dt * stiffness * elasticError +
                             (endpointDamping ? dt * damping * dampingVelocity : damping * change) -
                             numericalImpulse[axis]));
            }
        }
        return loss;
    }

    double auditSupportWork(const std::vector<Body>& before,
                            const std::vector<Body>& next,
                            const std::vector<double>& iterate,
                            double dt) {
        double work = 0;
        normalImpulse = 0;
        if (support) {
            const size_t velocityCount = 3 * bodies.size();
            for (int index = 0; index < 4; ++index) {
                const auto local = corner(index);
                const double displacement =
                    point(next[supportBody], local).y - point(before[supportBody], local).y;
                work += iterate[velocityCount + index] * displacement / dt;
                normalImpulse += iterate[velocityCount + index];
            }
        }
        return work;
    }

    void auditAngularBalance(const std::vector<Body>& before,
                             const std::vector<Body>& next,
                             const std::vector<double>& iterate,
                             double dt) {
        double change = 0;
        double externalImpulse = 0;
        for (size_t body = 0; body < bodies.size(); ++body) {
            const auto& oldBody = before[body];
            const auto& newBody = next[body];
            change += newBody.inertia * newBody.v[2] +
                      newBody.mass * (newBody.q[0] * newBody.v[1] - newBody.q[1] * newBody.v[0]) -
                      oldBody.inertia * oldBody.v[2] -
                      oldBody.mass * (oldBody.q[0] * oldBody.v[1] - oldBody.q[1] * oldBody.v[0]);
            externalImpulse -= dt * oldBody.mass * gravity *
                               (momentum ? .5 * (oldBody.q[1] + newBody.q[1]) : newBody.q[1]);
        }
        if (support) {
            const size_t velocityCount = 3 * bodies.size();
            for (int index = 0; index < 4; ++index) {
                externalImpulse -=
                    forcePoint(before[supportBody], next[supportBody], corner(index)).z *
                    iterate[velocityCount + index];
            }
        }
        angularBalanceError = change - externalImpulse - endpointAngularImpulse;
    }

    void step(double dt) {
        validate(dt);
        const double initialEnergy = energy();
        const auto before = bodies;
        const auto iterate = solveTrial(before, dt);
        const auto next = state(before, iterate, dt);

        const double loss = auditCaptureWork(before, next, dt);
        const double contactWork = auditSupportWork(before, next, iterate, dt);
        auditAngularBalance(before, next, iterate, dt);
        bodies = next;
        workBalanceError = std::abs(energy() - initialEnergy + loss - contactWork);
    }

    double energy() const {
        double result = 0;
        for (const auto& body : bodies) {
            result += .5 * body.mass * (body.v[0] * body.v[0] + body.v[1] * body.v[1]) +
                      .5 * body.inertia * body.v[2] * body.v[2] - body.mass * gravity * body.q[0];
        }
        for (const auto& capture : captures) {
            const auto a = point(bodies[capture.a], capture.pa);
            const auto b = point(bodies[capture.b], capture.pb);
            result += .5 * stiffness * ((a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
        }
        return result;
    }
};
} // namespace implicit_planar
