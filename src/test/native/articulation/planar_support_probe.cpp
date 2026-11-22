// Independent physical audits for the persistent support coordinate chart.
// No integration is performed by these geometry/metric tests.
#include "planar_support_coordinates.h"
#include "planar_support_hamiltonian.h"
#include "planar_support_world.h"
#include "root_cause_scenarios.h"

#include <cstdio>
#include <string>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void audit(bool sliders) {
    auto definition = root_cause::makePulseWorld(root_cause::Scheme::Backward);
    definition.support = true;
    definition.gravity = -9.81;
    definition.bodies[4].v = {};
    std::vector<director_planar::Prismatic> joints;
    if (sliders) {
        definition.bodies[0].v = {0, 0, .2};
        definition.bodies[1].v = {.02, 0, .2};
        definition.bodies[2].v = {-.28, 0, .2};
        joints = {{0, 1, {1, 0}, {0, -.7}, 400000, 25000},
                  {0, 2, {1, 0}, {0, .7}, 400000, 25000}};
    }
    reduced_planar::SupportCoordinates chart(definition, joints);
    const auto q = chart.initialPositions();
    const auto velocity = chart.initialVelocities();
    const auto geometry = chart.geometry(q);
    const auto metric = chart.inertia(geometry);
    double positionError = 0;
    double velocityError = 0;
    double jacobianError = 0;
    double energy = 0;
    double reducedEnergy = 0;
    double work = 0;
    double transposeWork = 0;
    const reduced_planar::Pair<double> attachment{.13, -.27};
    const reduced_planar::Pair<double> force{17, -31};
    for (size_t body = 0; body < definition.bodies.size(); ++body) {
        const auto& original = definition.bodies[body];
        positionError = std::max({positionError,
            std::abs(geometry.position[body][0] - original.q[0]),
            std::abs(geometry.position[body][1] - original.q[1]),
            std::abs(geometry.angle[body] - original.q[2])});
        reduced_planar::Pair<double> linear{0, 0};
        double angular = 0;
        for (size_t coordinate = 0; coordinate < q.size(); ++coordinate) {
            for (int axis = 0; axis < 2; ++axis) {
                linear[axis] += geometry.linear[body][coordinate][axis] * velocity[coordinate];
            }
            angular += geometry.angular[body][coordinate] * velocity[coordinate];
        }
        velocityError = std::max({velocityError, std::abs(linear[0] - original.v[0]),
            std::abs(linear[1] - original.v[1]), std::abs(angular - original.v[2])});
        energy += .5 * original.mass * reduced_planar::dot(linear, linear) +
                  .5 * original.inertia * angular * angular;
        const auto rows = chart.pointJacobian(geometry, body, attachment);
        const auto arm = reduced_planar::rotate(attachment, geometry.angle[body]);
        const reduced_planar::Pair<double> pointSpeed = {linear[0] - angular * arm[1],
                                                         linear[1] + angular * arm[0]};
        work += reduced_planar::dot(force, pointSpeed);
        for (size_t coordinate = 0; coordinate < q.size(); ++coordinate) {
            transposeWork += reduced_planar::dot(force, rows[coordinate]) * velocity[coordinate];
            auto plus = q;
            auto minus = q;
            constexpr double delta = 1e-6;
            plus[coordinate] += delta;
            minus[coordinate] -= delta;
            const auto positive = chart.point(chart.geometry(plus), body, attachment);
            const auto negative = chart.point(chart.geometry(minus), body, attachment);
            for (int axis = 0; axis < 2; ++axis) {
                jacobianError = std::max(jacobianError,
                    std::abs((positive[axis] - negative[axis]) / (2 * delta) - rows[coordinate][axis]));
            }
        }
    }
    for (size_t row = 0; row < q.size(); ++row) {
        for (size_t column = 0; column < q.size(); ++column) {
            reducedEnergy += .5 * velocity[row] * metric[row * q.size() + column] * velocity[column];
        }
    }
    // Independent LDL^T diagonal test of the physical mass matrix. A positive
    // determinant alone would not establish positive kinetic energy.
    auto factored = metric;
    double minimumPivot = INFINITY;
    for (size_t row = 0; row < q.size(); ++row) {
        const double pivot = factored[row * q.size() + row];
        minimumPivot = std::min(minimumPivot, pivot);
        require(pivot > 0, "Persistent support metric is not positive definite");
        for (size_t next = row + 1; next < q.size(); ++next) {
            for (size_t column = row + 1; column < q.size(); ++column) {
                factored[next * q.size() + column] -=
                    factored[next * q.size() + row] * factored[row * q.size() + column] / pivot;
            }
        }
    }
    auto changed = q;
    for (size_t coordinate = 0; coordinate < changed.size(); ++coordinate) {
        changed[coordinate] += .03 * std::sin(double(coordinate));
    }
    const auto moved = chart.geometry(changed);
    double supportError = 0;
    for (int corner : {0, 1}) {
        const auto point = chart.point(moved, definition.supportBody, definition.corner(corner));
        supportError = std::max(supportError, std::abs(point[0] - definition.floor));
    }
    std::printf("support_chart sliders=%d positionErrorM=%.17g velocityError=%.17g "
                "pointJacobianError=%.17g kineticErrorJ=%.17g virtualWorkError=%.17g "
                "minimumMassPivot=%.17g movingSupportErrorM=%.17g\n",
                int(sliders), positionError, velocityError, jacobianError, std::abs(energy - reducedEnergy),
                std::abs(work - transposeWork), minimumPivot, supportError);
    require(positionError < 1e-12 && velocityError < 1e-12 && jacobianError < 1e-8 &&
                std::abs(energy - reducedEnergy) < 1e-10 && std::abs(work - transposeWork) < 1e-10 &&
                supportError < 1e-12, "Support chart physical geometry/metric/work audit failed");
}

void hamiltonian(bool sliders) {
    auto definition = root_cause::makePulseWorld(root_cause::Scheme::Backward);
    definition.support = true;
    definition.gravity = -9.81;
    definition.bodies[4].v = {};
    std::vector<director_planar::Prismatic> joints;
    if (sliders) {
        definition.bodies[0].v = {0, 0, .2};
        definition.bodies[1].v = {.02, 0, .2};
        definition.bodies[2].v = {-.28, 0, .2};
        joints = {{0, 1, {1, 0}, {0, -.7}, 400000, 25000},
                  {0, 2, {1, 0}, {0, .7}, 400000, 25000}};
    }
    reduced_planar::SupportHamiltonian model(definition, joints);
    const auto state = model.initialState();
    const auto value = model.evaluate(state, nullptr, true);
    const auto observed = model.bodies(state);
    auto physical = definition;
    physical.bodies = observed;
    const double energyError = std::abs(physical.energy() - value.energy);
    const size_t count = model.dimension();
    double gradientError = 0;
    for (size_t component = 0; component < state.size(); ++component) {
        auto plus = state;
        auto minus = state;
        const double delta = 1e-6 * std::max(1., std::abs(state[component]));
        plus[component] += delta;
        minus[component] -= delta;
        const double derivative = (model.evaluate(plus, nullptr, true).energy -
                                   model.evaluate(minus, nullptr, true).energy) / (2 * delta);
        const double expected = component < count ? -value.rate[count + component]
                                                   : value.rate[component - count];
        gradientError = std::max(gradientError, std::abs(derivative - expected) /
                                               std::max(1., std::abs(expected)));
    }
    const auto forces = model.reactions(state, model.evaluate(state));
    // At the original unloaded configuration only the material body's weight
    // acts on the face: the compliant attachments initially have zero error.
    double expectedReaction = 50 * 9.81;
    for (const auto& capture : definition.captures) {
        const auto a = implicit_planar::point(definition.bodies[capture.a], capture.pa);
        const auto b = implicit_planar::point(definition.bodies[capture.b], capture.pb);
        const auto speedA = implicit_planar::speed(definition.bodies[capture.a], a);
        const auto speedB = implicit_planar::speed(definition.bodies[capture.b], b);
        const double forceA = -definition.stiffness * (a.y - b.y) -
                              definition.damping * (speedA[0] - speedB[0]);
        if (capture.a == definition.supportBody) {
            expectedReaction -= forceA;
        }
        if (capture.b == definition.supportBody) {
            expectedReaction += forceA;
        }
    }
    const double reactionError = std::abs(forces.normalForces[0] + forces.normalForces[1] - expectedReaction);
    std::printf("support_hamiltonian sliders=%d actualEnergyErrorJ=%.17g gradientRelativeError=%.17g "
                "initialSupportErrorN=%.17g normalA=%.17g normalB=%.17g\n",
                int(sliders), energyError, gradientError, reactionError,
                forces.normalForces[0], forces.normalForces[1]);
    require(energyError <= 1e-10 && gradientError <= 1e-6 &&
                reactionError <= 1e-8,
            "Persistent support Hamiltonian derivative, energy or reaction failed");
}

std::array<double, 3> physicalMomentum(const std::vector<implicit_planar::Body>& bodies) {
    std::array<double, 3> result{};
    for (const auto& body : bodies) {
        result[0] += body.mass * body.v[0];
        result[1] += body.mass * body.v[1];
        result[2] += body.inertia * body.v[2] + body.mass *
                     (body.q[0] * body.v[1] - body.q[1] * body.v[0]);
    }
    return result;
}

void admission() {
    auto definition = root_cause::makePulseWorld(root_cause::Scheme::Backward);
    definition.support = true;
    definition.gravity = -9.81;
    // Independent fixed-configuration impact oracle: all five free bodies
    // arrive with the exact original drop speed. A finite attachment has no
    // instantaneous impulse, so only the contacting material body's normal
    // momentum changes at this event.
    const double incoming = -std::sqrt(1 + 2 * 9.81 * .1);
    for (auto& body : definition.bodies) {
        body.v = {incoming, .13, 0};
    }
    const double beforeEnergy = definition.energy();
    definition.bodies[definition.supportBody].v[0] = 0;
    const double impactWork = -.5 * 50 * incoming * incoming;
    const double impactError = std::abs(definition.energy() - beforeEnergy - impactWork);
    reduced_planar::SupportHamiltonian accepted(definition);
    const auto state = accepted.initialState();
    const auto bodies = accepted.bodies(state);
    const auto originalMomentum = physicalMomentum(definition.bodies);
    const auto observedMomentum = physicalMomentum(bodies);
    double stateError = 0;
    double momentumError = 0;
    for (size_t body = 0; body < bodies.size(); ++body) {
        for (int axis = 0; axis < 3; ++axis) {
            stateError = std::max({stateError,
                std::abs(bodies[body].q[axis] - definition.bodies[body].q[axis]),
                std::abs(bodies[body].v[axis] - definition.bodies[body].v[axis])});
        }
    }
    for (int axis = 0; axis < 3; ++axis) {
        momentumError = std::max(momentumError,
            std::abs(originalMomentum[axis] - observedMomentum[axis]));
    }
    const double energyError = std::abs(accepted.evaluate(state).energy - definition.energy());
    int rejected = 0;
    for (int defect = 0; defect < 4; ++defect) {
        auto invalid = definition;
        auto& support = invalid.bodies[invalid.supportBody];
        if (defect < 2) {
            support.q[defect == 0 ? 0 : 2] += 1e-4;
        } else {
            support.v[defect == 2 ? 0 : 2] += 1e-4;
        }
        try {
            reduced_planar::SupportHamiltonian candidate(invalid);
        } catch (const std::invalid_argument&) {
            ++rejected;
        }
        // Trial chart construction may evaluate off-manifold Newton inputs,
        // but the final compatibility gate must reject the same physical input.
        reduced_planar::SupportHamiltonian trial(invalid, {},
            reduced_planar::SupportAdmission::TrialCoordinates);
        try {
            trial.requireCompatibleState();
        } catch (const std::invalid_argument&) {
            ++rejected;
        }
    }
    std::printf("support_admission stateError=%.17g momentumError=%.17g energyErrorJ=%.17g "
                "impactWorkErrorJ=%.17g rejectedInvalidStates=%d\n",
                stateError, momentumError, energyError, impactError, rejected);
    require(stateError <= 1e-12 && momentumError <= 1e-10 && energyError <= 1e-10 &&
                impactError <= 1e-10 && rejected == 8,
            "Support chart handoff changed physical state or admitted incompatible state");
}

void trajectory(const std::string& mode) {
    auto definition = mode == "static"
        ? root_cause::makeStaticWorld(root_cause::Scheme::Backward)
        : root_cause::makePulseWorld(root_cause::Scheme::Backward);
    definition.support = true;
    definition.gravity = -9.81;
    definition.bodies[definition.supportBody].v = {};
    if (mode == "supported") {
        definition.captures.push_back({0, 4, {0, 0}, {0, 0}});
    }
    reduced_planar::SupportWorld world(definition);
    double maximumWork = 0;
    double maximumAngular = 0;
    double maximumLinear = 0;
    double maximumGap = 0;
    double maximumEnergyAudit = 0;
    double minimumReaction = INFINITY;
    for (int step = 0; step < 60; ++step) {
        const auto before = world.bodies();
        const auto energyBefore = world.energy();
        try {
            world.step(1. / 60);
        } catch (const std::exception& error) {
            const auto after = world.bodies();
            bool unchanged = energyBefore == world.energy();
            for (size_t body = 0; body < before.size(); ++body) {
                unchanged = unchanged && before[body].q == after[body].q && before[body].v == after[body].v;
            }
            std::printf("support_world_rejected mode=%s step=%d unchanged=%d reason=%s\n",
                        mode.c_str(), step + 1, int(unchanged), error.what());
            require(unchanged, "Rejected support trial changed committed physical state");
            throw;
        }
        const auto bodies = world.bodies();
        maximumWork = std::max(maximumWork, world.workError);
        maximumAngular = std::max(maximumAngular, world.angularError);
        maximumLinear = std::max(maximumLinear, world.linearError);
        minimumReaction = std::min(minimumReaction, world.minimumNormalForce);
        auto actual = definition;
        actual.bodies = bodies;
        maximumEnergyAudit = std::max(maximumEnergyAudit, std::abs(actual.energy() - world.energy()));
        for (const auto& capture : definition.captures) {
            const auto a = implicit_planar::point(bodies[capture.a], capture.pa);
            const auto b = implicit_planar::point(bodies[capture.b], capture.pb);
            maximumGap = std::max(maximumGap, std::hypot(a.y - b.y, a.z - b.z));
        }
    }
    std::printf("support_world mode=%s workErrorJ=%.17g angularError=%.17g linearErrorNs=%.17g "
                "gapM=%.17g actualEnergyErrorJ=%.17g minimumNormalN=%.17g\n",
                mode.c_str(), maximumWork, maximumAngular, maximumLinear,
                maximumGap, maximumEnergyAudit, minimumReaction);
    require(maximumWork <= 1e-6 && maximumAngular <= 1e-8 && maximumLinear <= 1e-8 &&
                maximumGap < .005 && maximumEnergyAudit <= 1e-6 && minimumReaction >= 0,
            "Persistent support original physical and work gates failed");
    if (mode == "static") {
        const auto bodies = world.bodies();
        const double gap = std::abs(bodies[1].q[0] - bodies[0].q[0] - 9810 / definition.stiffness);
        const double impulse = std::abs(world.normalImpulse - 1050 * 9.81 / 60);
        std::printf("support_world_static gapErrorM=%.17g supportErrorNs=%.17g\n", gap, impulse);
        require(gap <= 1e-12 && impulse <= 1e-7, "Original support static startup gate failed");
    }
}

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc > 1) {
            const std::string mode = argv[1];
            require(mode == "static" || mode == "loaded" || mode == "supported", "Unknown support mode");
            trajectory(mode);
            return 0;
        }
        audit(false);
        audit(true);
        hamiltonian(false);
        hamiltonian(true);
        admission();
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
