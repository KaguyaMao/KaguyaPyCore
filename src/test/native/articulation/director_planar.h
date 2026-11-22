// Isolated constant-inertia planar collocation oracle. It is not an articulated
// world solver. Prismatic checks are explicit; 3D contacts remain unsupported.
#pragma once

#include "gauss_tableau.h"
#include "radau_tableau.h"
#include "implicit_planar.h"
#include "planar_prismatic.h"

#include <array>
#include <vector>

namespace director_planar {

#ifdef DIRECTOR_RADAU
using Tableau = RadauTableau;
#else
using Tableau = GaussTableau;
#endif

using State = std::array<double, 7>; // Y,Z,cos(theta),sin(theta),vY,vZ,omegaX

enum class ContactRule {
    StagePosition,
    // Predictive contact against the current exact plane. For initial gap g>=0,
    // F>=0 perpendicular to vNormal+g/dt>=0 gives F*vNormal=-F*g/dt<=0.
    // Positive quadrature weights also give gapEnd=g+dt*sum(b*vNormal)>=0.
    // A roundoff-negative gap permits no further approach and adds no recovery
    // energy; this candidate does not implement overlap depenetration.
    StageVelocity,
    // One physical force per corner for the full interval. Since point
    // coordinates are linear in the director state, its quadrature work is
    // exactly F*(pointEnd-pointStart). End-gap complementarity therefore gives
    // nonpositive work from an initially admissible contact. End velocity and
    // the continuous path still need independent validation.
    StepDisplacement,
};

struct Attachment {
    double y;
    double z;
    double armY;
    double armZ;
    double velocityY;
    double velocityZ;
};

inline Attachment attachment(const State& state, const std::array<double, 2>& local) {
    const double armY = state[2] * local[0] - state[3] * local[1];
    const double armZ = state[3] * local[0] + state[2] * local[1];
    return {state[0] + armY, state[1] + armZ, armY, armZ,
            state[4] - state[6] * armZ, state[5] + state[6] * armY};
}

struct Evaluation {
    std::vector<double> rate;
    std::vector<std::array<double, 2>> captureForces;
    double dampingPower = 0;
    double contactPower = 0;
    double captureCouple = 0;
    double externalTorque = 0;
    std::vector<std::array<double, 3>> prismaticForces; // axial N, transverse N, torque N*m
};

struct StepTrace {
    std::vector<State> before;
    std::array<std::vector<double>, Tableau::stages> rates;
};

class World {
    Tableau tableau;
    std::vector<State> committed;
    ContactRule contactRule;
    std::vector<Prismatic> prismaticJoints;
    std::vector<double> suspensionCoordinates;

    size_t bodyStateCount() const {
        return 7 * model.bodies.size();
    }

    size_t stateCount() const {
        return bodyStateCount() + prismaticJoints.size();
    }

    size_t stageSize() const {
        return stateCount() + (model.support && contactRule != ContactRule::StepDisplacement ? 4 : 0) +
               2 * prismaticJoints.size();
    }

    size_t unknownCount() const {
        return Tableau::stages * stageSize() +
               (model.support && contactRule == ContactRule::StepDisplacement ? 4 : 0);
    }

    std::vector<double> localIncrement(const std::vector<double>& increment, int stage) const {
        const size_t stride = stageSize();
        std::vector<double> local(increment.begin() + stage * stride,
                                   increment.begin() + (stage + 1) * stride);
        if (model.support && contactRule == ContactRule::StepDisplacement) {
            local.insert(local.end(), increment.end() - 4, increment.end());
        }
        return local;
    }

    double scale(size_t component, double dt) const {
        return component >= bodyStateCount() || component % 7 < 4 ? dt : 1;
    }

    std::vector<State> trial(const std::vector<double>& increment, double dt) const {
        auto values = committed;
        for (size_t index = 0; index < bodyStateCount(); ++index) {
            values[index / 7][index % 7] += scale(index, dt) * increment[index];
        }
        return values;
    }

    Evaluation evaluate(const std::vector<double>& increment, double dt) const {
        const auto states = trial(increment, dt);
        Evaluation result;
        result.rate.resize(stateCount(), 0);
        std::vector<std::array<double, 3>> loads(states.size(), {0, 0, 0});
        for (size_t body = 0; body < states.size(); ++body) {
            loads[body][0] = model.bodies[body].mass * model.gravity;
            result.externalTorque -= states[body][1] * loads[body][0];
        }
        for (const auto& capture : model.captures) {
            const auto a = attachment(states[capture.a], capture.pa);
            const auto b = attachment(states[capture.b], capture.pb);
            const double errorY = a.y - b.y;
            const double errorZ = a.z - b.z;
            const double velocityY = a.velocityY - b.velocityY;
            const double velocityZ = a.velocityZ - b.velocityZ;
            const double forceY = -model.stiffness * errorY - model.damping * velocityY;
            const double forceZ = -model.stiffness * errorZ - model.damping * velocityZ;
            result.captureForces.push_back({forceY, forceZ});
            loads[capture.a][0] += forceY;
            loads[capture.a][1] += forceZ;
            loads[capture.a][2] += a.armY * forceZ - a.armZ * forceY;
            loads[capture.b][0] -= forceY;
            loads[capture.b][1] -= forceZ;
            loads[capture.b][2] -= b.armY * forceZ - b.armZ * forceY;
            result.dampingPower -= model.damping *
                                   (velocityY * velocityY + velocityZ * velocityZ);
            result.captureCouple += errorY * forceZ - errorZ * forceY;
        }
        const size_t jointRows = stateCount() + (model.support && contactRule != ContactRule::StepDisplacement ? 4 : 0);
        for (size_t index = 0; index < prismaticJoints.size(); ++index) {
            const auto& joint = prismaticJoints[index];
            const auto value = prismaticKinematics(states[joint.parent], states[joint.child], joint);
            const double coordinate = suspensionCoordinates[index] + dt * increment[bodyStateCount() + index];
            const double springForce = -joint.stiffness * coordinate - joint.damping * value.coordinateSpeed;
            const double transverseForce = model.bodies[joint.child].mass * increment[jointRows + 2 * index] / dt;
            const double angularForce = model.bodies[joint.child].inertia * increment[jointRows + 2 * index + 1] / dt;
            result.prismaticForces.push_back({springForce, transverseForce, angularForce});
            const double forceY = springForce * value.axisY - transverseForce * value.axisZ;
            const double forceZ = springForce * value.axisZ + transverseForce * value.axisY;
            loads[joint.child][0] += forceY;
            loads[joint.child][1] += forceZ;
            loads[joint.child][2] += angularForce;
            loads[joint.parent][0] -= forceY;
            loads[joint.parent][1] -= forceZ;
            loads[joint.parent][2] += springForce * value.axisMoment +
                                      transverseForce * value.transverseMoment - angularForce;
            result.dampingPower -= joint.damping * value.coordinateSpeed * value.coordinateSpeed;
            result.rate[bodyStateCount() + index] = value.coordinateSpeed;
        }
        if (model.support) {
            const int body = model.supportBody;
            for (int corner = 0; corner < 4; ++corner) {
                const auto point = attachment(states[body], model.corner(corner));
                const double force = model.bodies[body].mass * increment[stateCount() + corner] / dt;
                loads[body][0] += force;
                loads[body][2] -= point.armZ * force;
                result.contactPower += force * point.velocityY;
                result.externalTorque -= point.z * force;
            }
        }
        for (size_t body = 0; body < states.size(); ++body) {
            const auto& value = states[body];
            result.rate[7 * body] = value[4];
            result.rate[7 * body + 1] = value[5];
            result.rate[7 * body + 2] = -value[6] * value[3];
            result.rate[7 * body + 3] = value[6] * value[2];
            result.rate[7 * body + 4] = dt * loads[body][0] / model.bodies[body].mass;
            result.rate[7 * body + 5] = dt * loads[body][1] / model.bodies[body].mass;
            result.rate[7 * body + 6] = dt * loads[body][2] / model.bodies[body].inertia;
        }
        return result;
    }

    std::vector<double> jointResiduals(const std::vector<double>& increment, double dt) const {
        const auto states = trial(increment, dt);
        std::vector<double> result;
        for (const auto& joint : prismaticJoints) {
            result.push_back(prismaticKinematics(states[joint.parent], states[joint.child], joint).transverseSpeed);
            result.push_back(states[joint.child][6] - states[joint.parent][6]);
        }
        return result;
    }

    std::vector<double> equations(const std::vector<double>& increment, double dt) const {
        const size_t stride = stageSize();
        std::array<Evaluation, Tableau::stages> values;
        for (int stage = 0; stage < Tableau::stages; ++stage) {
            values[stage] = evaluate(localIncrement(increment, stage), dt);
        }
        auto result = increment;
        for (int stage = 0; stage < Tableau::stages; ++stage) {
            for (size_t component = 0; component < stateCount(); ++component) {
                for (int other = 0; other < Tableau::stages; ++other) {
                    result[stage * stride + component] -=
                        tableau.coefficients[stage][other] * values[other].rate[component];
                }
            }
            if (model.support && contactRule != ContactRule::StepDisplacement) {
                const std::vector<double> local(increment.begin() + stage * stride,
                                                 increment.begin() + (stage + 1) * stride);
                const auto states = trial(local, dt);
                for (int corner = 0; corner < 4; ++corner) {
                    const size_t row = stage * stride + stateCount() + corner;
                    const auto point = attachment(states[model.supportBody], model.corner(corner));
                    const auto before = attachment(committed[model.supportBody], model.corner(corner));
                    const double speedLimit = std::max(0., before.y - model.floor) / dt;
                    const double admissibility = contactRule == ContactRule::StageVelocity
                                                     ? point.velocityY + speedLimit
                                                     : (point.y - model.floor) / dt;
                    result[row] = std::min(increment[row], admissibility);
                }
            }
            const auto joints = jointResiduals(localIncrement(increment, stage), dt);
            const size_t jointRows = stateCount() + (model.support && contactRule != ContactRule::StepDisplacement ? 4 : 0);
            for (size_t row = 0; row < joints.size(); ++row) {
                result[stage * stride + jointRows + row] = joints[row];
            }
        }
        if (model.support && contactRule == ContactRule::StepDisplacement) {
            auto next = committed;
            for (int stage = 0; stage < Tableau::stages; ++stage) {
                for (size_t component = 0; component < bodyStateCount(); ++component) {
                    next[component / 7][component % 7] +=
                        scale(component, dt) * tableau.weights[stage] * values[stage].rate[component];
                }
            }
            for (int corner = 0; corner < 4; ++corner) {
                const size_t row = increment.size() - 4 + corner;
                const auto point = attachment(next[model.supportBody], model.corner(corner));
                result[row] = std::min(increment[row], (point.y - model.floor) / dt);
            }
        }
        return result;
    }

    std::vector<double> jacobian(const std::vector<double>& increment, double dt) const {
        const size_t stride = stageSize();
        const size_t count = increment.size();
        std::vector<double> matrix(count * count, 0);
        if (model.support && contactRule == ContactRule::StepDisplacement) {
            // The physical residual is shared with the stage rule. Differentiate
            // the entire coupled end-point contact dependence for this explicit
            // diagnostic candidate; no old stage-position rows are discarded.
            for (size_t column = 0; column < count; ++column) {
                auto plus = increment;
                auto minus = increment;
                const double delta = 1e-6 * std::max(1., std::abs(increment[column]));
                plus[column] += delta;
                minus[column] -= delta;
                const auto upper = equations(plus, dt);
                const auto lower = equations(minus, dt);
                for (size_t row = 0; row < count; ++row) {
                    matrix[row * count + column] = (upper[row] - lower[row]) / (2 * delta);
                }
            }
            return matrix;
        }
        for (int stage = 0; stage < Tableau::stages; ++stage) {
            const std::vector<double> local(increment.begin() + stage * stride,
                                             increment.begin() + (stage + 1) * stride);
            for (size_t component = 0; component < stateCount(); ++component) {
                const size_t row = stage * stride + component;
                matrix[row * count + row] = 1;
            }
            for (size_t column = 0; column < stride; ++column) {
                auto plus = local;
                auto minus = local;
                const double delta = 1e-6 * std::max(1., std::abs(local[column]));
                plus[column] += delta;
                minus[column] -= delta;
                const auto upper = evaluate(plus, dt);
                const auto lower = evaluate(minus, dt);
                for (int rowStage = 0; rowStage < Tableau::stages; ++rowStage) {
                    for (size_t row = 0; row < stateCount(); ++row) {
                        matrix[(rowStage * stride + row) * count + stage * stride + column] -=
                            tableau.coefficients[rowStage][stage] *
                            (upper.rate[row] - lower.rate[row]) / (2 * delta);
                    }
                }
                const auto upperJoint = jointResiduals(plus, dt);
                const auto lowerJoint = jointResiduals(minus, dt);
                const size_t jointRows = stateCount() + (model.support ? 4 : 0);
                for (size_t row = 0; row < upperJoint.size(); ++row) {
                    matrix[(stage * stride + jointRows + row) * count + stage * stride + column] =
                        (upperJoint[row] - lowerJoint[row]) / (2 * delta);
                }
            }
            if (model.support) {
                const auto states = trial(local, dt);
                const auto& body = states[model.supportBody];
                for (int corner = 0; corner < 4; ++corner) {
                    const size_t row = stage * stride + stateCount() + corner;
                    const auto point = attachment(body, model.corner(corner));
                    const auto before = attachment(committed[model.supportBody], model.corner(corner));
                    const double speedLimit = std::max(0., before.y - model.floor) / dt;
                    const double admissibility = contactRule == ContactRule::StageVelocity
                                                     ? point.velocityY + speedLimit
                                                     : (point.y - model.floor) / dt;
                    if (admissibility <= local[stateCount() + corner]) {
                        const auto position = model.corner(corner);
                        const size_t ownerColumn = stage * stride + 7 * model.supportBody;
                        if (contactRule == ContactRule::StageVelocity) {
                            matrix[row * count + ownerColumn + 4] = 1;
                            matrix[row * count + ownerColumn + 6] = -point.armZ;
                            matrix[row * count + ownerColumn + 2] = -dt * body[6] * position[1];
                            matrix[row * count + ownerColumn + 3] = -dt * body[6] * position[0];
                        } else {
                            matrix[row * count + ownerColumn] = 1;
                            matrix[row * count + ownerColumn + 2] = position[0];
                            matrix[row * count + ownerColumn + 3] = -position[1];
                        }
                    } else {
                        matrix[row * count + row] = 1;
                    }
                }
            }
        }
        return matrix;
    }

    double energy(const std::vector<State>& states, const std::vector<double>& coordinates) const {
        double result = 0;
        for (size_t body = 0; body < states.size(); ++body) {
            const auto& value = states[body];
            const auto& material = model.bodies[body];
            result += .5 * material.mass * (value[4] * value[4] + value[5] * value[5]) +
                      .5 * material.inertia * value[6] * value[6] -
                      material.mass * model.gravity * value[0];
        }
        for (const auto& capture : model.captures) {
            const auto a = attachment(states[capture.a], capture.pa);
            const auto b = attachment(states[capture.b], capture.pb);
            result += .5 * model.stiffness *
                      ((a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
        }
        for (size_t index = 0; index < prismaticJoints.size(); ++index) {
            result += .5 * prismaticJoints[index].stiffness * coordinates[index] * coordinates[index];
        }
        return result;
    }

    double angular(const std::vector<State>& states) const {
        double result = 0;
        for (size_t body = 0; body < states.size(); ++body) {
            const auto& value = states[body];
            result += model.bodies[body].inertia * value[6] + model.bodies[body].mass *
                      (value[0] * value[5] - value[1] * value[4]);
        }
        return result;
    }

public:
    implicit_planar::World model;
    double residual = 0;
    double workError = 0;
    double angularError = 0;
    double directorError = 0;
    double normalImpulse = 0;
    double contactWork = 0;
    double dampingWork = 0;
    int updates = 0;
    StepTrace lastStep;
    std::vector<std::array<double, 2>> captureImpulses;
    double captureCoupleImpulse = 0;
    double suspensionCoordinateError = 0;
    double transverseConstraintError = 0;
    std::vector<std::array<double, 3>> prismaticImpulses;

    explicit World(implicit_planar::World definition,
                   ContactRule rule = ContactRule::StagePosition,
                   std::vector<Prismatic> joints = {})
        : contactRule(rule), prismaticJoints(std::move(joints)), model(std::move(definition)) {
        model.validate(1. / 60);
        if (!prismaticJoints.empty() && contactRule == ContactRule::StepDisplacement) {
            throw std::invalid_argument("Whole-step displacement contact has no prismatic adapter");
        }
        for (const auto& body : model.bodies) {
            committed.push_back({body.q[0], body.q[1], std::cos(body.q[2]), std::sin(body.q[2]),
                                  body.v[0], body.v[1], body.v[2]});
        }
        for (const auto& joint : prismaticJoints) {
            if (joint.parent < 0 || joint.child < 0 || size_t(joint.parent) >= committed.size() ||
                size_t(joint.child) >= committed.size() || joint.parent == joint.child ||
                std::abs(std::hypot(joint.axis[0], joint.axis[1]) - 1) > 1e-12 ||
                !(joint.stiffness >= 0) || !std::isfinite(joint.stiffness) ||
                !(joint.damping >= 0) || !std::isfinite(joint.damping)) {
                throw std::invalid_argument("Invalid planar prismatic definition");
            }
            for (double value : joint.axis) {
                if (!std::isfinite(value)) {
                    throw std::invalid_argument("Nonfinite prismatic axis");
                }
            }
            for (double value : joint.offset) {
                if (!std::isfinite(value)) {
                    throw std::invalid_argument("Nonfinite prismatic offset");
                }
            }
            suspensionCoordinates.push_back(prismaticKinematics(committed[joint.parent], committed[joint.child], joint).coordinate);
        }
    }

    void step(double dt) {
        model.validate(dt);
        std::vector<double> increment(unknownCount(), 0);
        for (updates = 0; updates < 20; ++updates) {
            auto residuals = equations(increment, dt);
            residual = implicit_planar::norm(residuals);
            if (residual <= 1e-10) {
                break;
            }
            const auto matrix = jacobian(increment, dt);
            for (auto& value : residuals) {
                value = -value;
            }
            const auto update = implicit_planar::linear(matrix, residuals);
            for (size_t index = 0; index < increment.size(); ++index) {
                increment[index] += update[index];
            }
        }
        residual = implicit_planar::norm(equations(increment, dt));
        if (!std::isfinite(residual) || residual > 1e-8) {
            throw std::runtime_error("Director collocation rejected original residual without commit");
        }
        auto next = committed;
        auto coordinates = suspensionCoordinates;
        double damping = 0;
        double contact = 0;
        double torque = 0;
        double impulse = 0;
        double coupleImpulse = 0;
        std::vector<std::array<double, 2>> integratedCaptures(model.captures.size(), {0, 0});
        std::vector<std::array<double, 3>> integratedJoints(prismaticJoints.size(), {0, 0, 0});
        StepTrace trace;
        trace.before = committed;
        for (int stage = 0; stage < Tableau::stages; ++stage) {
            const auto local = localIncrement(increment, stage);
            const auto value = evaluate(local, dt);
            trace.rates[stage] = value.rate;
            const double weight = tableau.weights[stage];
            damping += dt * weight * value.dampingPower;
            contact += dt * weight * value.contactPower;
            torque += dt * weight * (value.externalTorque + value.captureCouple);
            coupleImpulse += dt * weight * value.captureCouple;
            for (size_t capture = 0; capture < integratedCaptures.size(); ++capture) {
                for (int axis = 0; axis < 2; ++axis) {
                    integratedCaptures[capture][axis] += dt * weight * value.captureForces[capture][axis];
                }
            }
            for (size_t joint = 0; joint < integratedJoints.size(); ++joint) {
                for (int component = 0; component < 3; ++component) {
                    integratedJoints[joint][component] += dt * weight * value.prismaticForces[joint][component];
                }
            }
            for (size_t component = 0; component < bodyStateCount(); ++component) {
                next[component / 7][component % 7] += scale(component, dt) * weight * value.rate[component];
            }
            for (size_t index = 0; index < coordinates.size(); ++index) {
                coordinates[index] += dt * weight * value.rate[bodyStateCount() + index];
            }
            if (model.support) {
                for (int corner = 0; corner < 4; ++corner) {
                    impulse += weight * model.bodies[model.supportBody].mass * local[stateCount() + corner];
                }
            }
        }
        workError = std::abs(energy(next, coordinates) - energy(committed, suspensionCoordinates) - damping - contact);
        angularError = std::abs(angular(next) - angular(committed) - torque);
        double director = 0;
        for (const auto& body : next) {
            director = std::max(director, std::abs(body[2] * body[2] + body[3] * body[3] - 1));
        }
        directorError = director;
        suspensionCoordinateError = 0;
        transverseConstraintError = 0;
        for (size_t index = 0; index < prismaticJoints.size(); ++index) {
            const auto& joint = prismaticJoints[index];
            const auto value = prismaticKinematics(next[joint.parent], next[joint.child], joint);
            suspensionCoordinateError = std::max(suspensionCoordinateError, std::abs(value.coordinate - coordinates[index]));
            const auto before = prismaticKinematics(committed[joint.parent], committed[joint.child], joint);
            transverseConstraintError = std::max(transverseConstraintError, std::abs(value.transverseError - before.transverseError));
        }
        dampingWork = damping;
        contactWork = contact;
        normalImpulse = impulse;
        captureCoupleImpulse = coupleImpulse;
        captureImpulses = std::move(integratedCaptures);
        prismaticImpulses = std::move(integratedJoints);
        lastStep = std::move(trace);
        // Raw directors are retained between steps. atan2 is only an observation
        // for the old oracle; no normalization/projected state is installed.
        committed = next;
        suspensionCoordinates = std::move(coordinates);
        for (size_t body = 0; body < next.size(); ++body) {
            model.bodies[body].q = {next[body][0], next[body][1], std::atan2(next[body][3], next[body][2])};
            model.bodies[body].v = {next[body][4], next[body][5], next[body][6]};
        }
    }

    double energy() const {
        return energy(committed, suspensionCoordinates);
    }

    const std::vector<State>& states() const {
        return committed;
    }
};

} // namespace director_planar
