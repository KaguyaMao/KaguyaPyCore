// Common forest/capture audits on preserved physical inputs. This oracle has
// no contact adapter and does not claim the full multibody method is complete.
#include "reduced_planar.h"
#include "root_cause_scenarios.h"

#include <cstdio>
#include <string>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

std::array<double, 3> momentum(const std::vector<implicit_planar::Body>& bodies) {
    std::array<double, 3> result{};
    for (const auto& body : bodies) {
        result[0] += body.mass * body.v[0];
        result[1] += body.mass * body.v[1];
        result[2] += body.inertia * body.v[2] +
                     body.mass * (body.q[0] * body.v[1] - body.q[1] * body.v[0]);
    }
    return result;
}

void trajectory(const std::string& mode) {
    auto definition = root_cause::makePulseWorld(root_cause::Scheme::Backward);
    std::vector<director_planar::Prismatic> joints;
    const bool conservative = mode == "conservation";
    if (conservative) {
        definition.damping = 0;
        definition.bodies = {{100, 10, {0, -.7, 0}, {2.8, 0, 4}},
                             {150, 12, {0, .7, 0}, {-2.8, 0, 4}}};
        definition.captures = {{0, 1, {0, .7}, {0, -.7}}};
    } else if (mode == "huge-spin") {
        // Original dormant nonlinear-rejection input: convergence alone does
        // not imply an admissible physical step. Do not alter the angular rate.
        definition.bodies[4].v = {};
        definition.bodies[1].v = {0, 0, 1e6};
    } else if (mode == "suspension" || mode == "coupled") {
        definition.bodies = {{1000, 200, {}, {0, 0, .2}},
                             {100, 10, {0, -.7, 0}, {.02, 0, .2}},
                             {100, 10, {0, .7, 0}, {-.28, 0, .2}}};
        definition.captures.clear();
        joints = {{0, 1, {1, 0}, {0, -.7}, 400000, 25000},
                   {0, 2, {1, 0}, {0, .7}, 400000, 25000}};
        if (mode == "coupled") {
            definition.bodies.push_back({50, 1. / 3, {}, {0, 0, 0}});
            definition.captures = {{1, 3, {0, .7}, {0, 0}}, {2, 3, {0, -.7}, {0, 0}}};
        }
    }
    reduced_planar::World world(definition, joints);
    const double initialEnergy = world.energy();
    const auto initialMomentum = momentum(definition.bodies);
    double maximumWork = 0;
    double maximumGain = 0;
    double maximumEnergy = 0;
    double maximumLinear = 0;
    double maximumAngularDefect = 0;
    double maximumResidual = 0;
    double maximumGap = 0;
    double totalCouple = 0;
    int maximumUpdates = 0;
    const int stepCount = mode == "huge-spin" ? 1 : 60;
    for (int step = 0; step < stepCount; ++step) {
        try {
            world.step(1. / 60);
        } catch (const std::exception& error) {
            std::printf("common_reduced_rejected mode=%s step=%d reason=%s\n",
                        mode.c_str(), step + 1, error.what());
            throw;
        }
        const auto bodies = world.bodies();
        const auto current = momentum(bodies);
        totalCouple += world.captureCoupleImpulse;
        maximumLinear = std::max(maximumLinear,
                                 std::hypot(current[0] - initialMomentum[0], current[1] - initialMomentum[1]));
        maximumAngularDefect = std::max(maximumAngularDefect,
                                        std::abs(current[2] - initialMomentum[2] - totalCouple));
        maximumWork = std::max(maximumWork, world.workError);
        maximumGain = std::max(maximumGain, world.energy() - initialEnergy);
        maximumEnergy = std::max(maximumEnergy, std::abs(world.energy() - initialEnergy));
        maximumResidual = std::max(maximumResidual, world.residual);
        maximumUpdates = std::max(maximumUpdates, world.updates);
        for (const auto& capture : definition.captures) {
            const auto a = implicit_planar::point(bodies[capture.a], capture.pa);
            const auto b = implicit_planar::point(bodies[capture.b], capture.pb);
            maximumGap = std::max(maximumGap, std::hypot(a.y - b.y, a.z - b.z));
        }
    }
    std::printf("common_reduced mode=%s workErrorJ=%.17g gainJ=%.17g energyChangeJ=%.17g "
                "linearErrorNs=%.17g angularDefect=%.17g gapM=%.17g residual=%.17g updates=%d\n",
                mode.c_str(), maximumWork, maximumGain, maximumEnergy, maximumLinear,
                maximumAngularDefect, maximumGap, maximumResidual, maximumUpdates);
    require(maximumWork <= 1e-6 && maximumGain <= 1 && maximumLinear <= 1e-8 &&
                maximumAngularDefect <= 1e-8 && maximumGap < .005 && maximumResidual <= 1e-8 &&
                (!conservative || maximumEnergy <= 1e-6),
            "Common reduced physical work, momentum or geometry gate failed");
}

void geometry() {
    auto definition = root_cause::makePulseWorld(root_cause::Scheme::Backward);
    definition.bodies[0].q = {.4, -.2, .37};
    definition.bodies[1].q = {.1, -.3, -.17};
    definition.bodies[2].q = {-.2, .4, .23};
    reduced_planar::Coordinates coordinates(definition.bodies, {});
    const auto q = coordinates.initialPositions();
    const auto data = coordinates.geometry(q);
    double maximumError = 0;
    for (size_t coordinate = 0; coordinate < q.size(); ++coordinate) {
        auto plus = q;
        auto minus = q;
        const double delta = 1e-6;
        plus[coordinate] += delta;
        minus[coordinate] -= delta;
        const auto upper = coordinates.geometry(plus);
        const auto lower = coordinates.geometry(minus);
        for (int body = 0; body < int(definition.bodies.size()); ++body) {
            const reduced_planar::Pair<double> local{.13, -.27};
            const auto positive = reduced_planar::rotate(coordinates.localPoint(upper, body, local), plus[0]);
            const auto negative = reduced_planar::rotate(coordinates.localPoint(lower, body, local), minus[0]);
            const auto jacobian = coordinates.pointJacobian(data, body, local);
            const auto row = reduced_planar::rotate(jacobian[coordinate], q[0]);
            for (int axis = 0; axis < 2; ++axis) {
                maximumError = std::max(maximumError, std::abs((positive[axis] - negative[axis]) / (2 * delta) - row[axis]));
            }
        }
    }
    std::printf("common_reduced_geometry pointJacobianError=%.17g\n", maximumError);
    require(maximumError <= 1e-8, "Common reduced point Jacobian differs from independent geometry");
}

void hamiltonianDerivative() {
    auto definition = root_cause::makePulseWorld(root_cause::Scheme::Backward);
    definition.damping = 0;
    reduced_planar::World world(definition);
    const auto state = world.state();
    const auto value = world.inspect(state);
    const size_t count = state.size() / 2;
    double maximumError = 0;
    double maximumRelative = 0;
    for (size_t coordinate = 0; coordinate < state.size(); ++coordinate) {
        auto plus = state;
        auto minus = state;
        const double delta = 1e-6 * std::max(1., std::abs(state[coordinate]));
        plus[coordinate] += delta;
        minus[coordinate] -= delta;
        const double gradient = (world.inspect(plus).energy - world.inspect(minus).energy) / (2 * delta);
        const double expected = coordinate < count ? -value.rate[count + coordinate]
                                                    : value.rate[coordinate - count];
        maximumError = std::max(maximumError, std::abs(gradient - expected));
        maximumRelative = std::max(maximumRelative, std::abs(gradient - expected) / std::max(1., std::abs(expected)));
    }
    std::printf("common_reduced_derivative maxError=%.17g relativeError=%.17g\n",
                maximumError, maximumRelative);
    require(maximumRelative <= 1e-6, "Common reduced Hamiltonian derivative failed");
}

void inspectResidual(const std::vector<double>& before, const std::vector<double>& increments) {
    auto definition = root_cause::makePulseWorld(root_cause::Scheme::Backward);
    reduced_planar::Coordinates coordinates(definition.bodies, {});
    const director_planar::GaussTableau table;
    const size_t count = before.size();
    const size_t dofs = count / 2;
    reduced_planar::World world(definition);
    std::array<reduced_planar::Evaluation, director_planar::GaussTableau::stages> values;
    for (int stage = 0; stage < table.stages; ++stage) {
        auto state = before;
        for (size_t component = 0; component < count; ++component) {
            state[component] += increments[stage * count + component] / 60;
        }
        values[stage] = world.inspect(state);
    }
    double forceDefect = 0;
    double speedDefect = 0;
    double kinematicDefect = 0;
    for (int stage = 0; stage < table.stages; ++stage) {
        auto state = before;
        std::vector<double> force(dofs);
        for (size_t component = 0; component < count; ++component) {
            state[component] += increments[stage * count + component] / 60;
            double residual = increments[stage * count + component];
            for (int other = 0; other < table.stages; ++other) {
                residual -= table.coefficients[stage][other] * values[other].rate[component];
            }
            if (component < dofs) {
                kinematicDefect = std::max(kinematicDefect, std::abs(residual));
            } else {
                force[component - dofs] = residual / 60;
                forceDefect = std::max(forceDefect, std::abs(residual));
            }
        }
        const auto deltaVelocity = implicit_planar::linear(coordinates.inertia(coordinates.geometry(state)), force);
        speedDefect = std::max(speedDefect, implicit_planar::norm(deltaVelocity));
    }
    std::printf("canonical_residual_units forceRateDefect=%.17g kinematicDefect=%.17g "
                "equivalentVelocityDefect=%.17g\n", forceDefect, kinematicDefect, speedDefect);
}

} // namespace

int main(int argc, char** argv) {
    try {
        const std::string mode = argc > 1 ? argv[1] : "geometry";
        if (mode == "geometry") {
            geometry();
        } else if (mode == "derivatives") {
            hamiltonianDerivative();
        } else if (mode == "residual") {
            size_t count = 0;
            size_t length = 0;
            require(std::scanf("%zu%zu", &count, &length) == 2, "Residual input count missing");
            std::vector<double> state(count);
            std::vector<double> increments(length);
            for (auto& value : state) {
                require(std::scanf("%lf", &value) == 1, "Residual state missing");
            }
            for (auto& value : increments) {
                require(std::scanf("%lf", &value) == 1, "Residual increment missing");
            }
            inspectResidual(state, increments);
        } else {
            require(mode == "world" || mode == "conservation" || mode == "suspension" ||
                        mode == "coupled" || mode == "huge-spin",
                    "Unknown common reduced probe mode");
            trajectory(mode);
        }
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
