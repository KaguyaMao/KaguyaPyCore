// Independent physical audits of the reduced planar slider-tree equations.
// The original constrained fixture is retained, including its rotating base.
#include "reduced_prismatic.h"

#include <cstdio>
#include <string>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

std::array<double, 3> momentum(const std::vector<implicit_planar::Body>& bodies) {
    std::array<double, 3> value{};
    for (const auto& body : bodies) {
        value[0] += body.mass * body.v[0];
        value[1] += body.mass * body.v[1];
        value[2] += body.inertia * body.v[2] +
                    body.mass * (body.q[0] * body.v[1] - body.q[1] * body.v[0]);
    }
    return value;
}

void run(bool damped) {
    implicit_planar::World definition;
    definition.support = false;
    definition.gravity = 0;
    definition.bodies = {{1000, 200, {}, {0, 0, .2}},
                         {100, 10, {0, -.7, 0}, {.02, 0, .2}},
                         {100, 10, {0, .7, 0}, {-.28, 0, .2}}};
    const std::vector<director_planar::Prismatic> joints = {
        {0, 1, {1, 0}, {0, -.7}, 400000, damped ? 25000. : 0.},
        {0, 2, {1, 0}, {0, .7}, 400000, damped ? 25000. : 0.}
    };
    reduced_prismatic::World world(definition, joints);
    const double initialEnergy = world.energy();
    const auto initialMomentum = momentum(definition.bodies);
    double maximumWork = 0;
    double maximumGain = 0;
    double maximumEnergyError = 0;
    double maximumLinear = 0;
    double maximumAngular = 0;
    double maximumTransverse = 0;
    double maximumTransverseSpeed = 0;
    double independent = 0;
    double maximumResidual = 0;
    int maximumUpdates = 0;
    for (int step = 0; step < 60; ++step) {
        world.step(1. / 60);
        const auto bodies = world.bodies();
        const auto currentMomentum = momentum(bodies);
        maximumLinear = std::max(maximumLinear,
                                 std::hypot(currentMomentum[0] - initialMomentum[0],
                                            currentMomentum[1] - initialMomentum[1]));
        maximumAngular = std::max(maximumAngular,
                                  std::abs(currentMomentum[2] - initialMomentum[2]));
        maximumWork = std::max(maximumWork, world.workError);
        maximumGain = std::max(maximumGain, world.energy() - initialEnergy);
        maximumEnergyError = std::max(maximumEnergyError, std::abs(world.energy() - initialEnergy));
        maximumResidual = std::max(maximumResidual, world.residual);
        maximumUpdates = std::max(maximumUpdates, world.updates);
        std::array<double, 2> coordinates{};
        for (size_t index = 0; index < joints.size(); ++index) {
            const auto& joint = joints[index];
            const auto& parent = bodies[joint.parent];
            const auto& child = bodies[joint.child];
            const std::array<double, 7> a = {parent.q[0], parent.q[1], std::cos(parent.q[2]),
                                            std::sin(parent.q[2]), parent.v[0], parent.v[1], parent.v[2]};
            const std::array<double, 7> b = {child.q[0], child.q[1], std::cos(child.q[2]),
                                            std::sin(child.q[2]), child.v[0], child.v[1], child.v[2]};
            const auto value = director_planar::prismaticKinematics(a, b, joint);
            maximumTransverse = std::max(maximumTransverse, std::abs(value.transverseError));
            maximumTransverseSpeed = std::max(maximumTransverseSpeed, std::abs(value.transverseSpeed));
            coordinates[index] = value.coordinate;
        }
        independent = std::max(independent, std::abs(coordinates[0] - coordinates[1]));
    }
    std::printf("reduced_prismatic damped=%d workErrorJ=%.17g gainJ=%.17g energyChangeJ=%.17g "
                "linearErrorNs=%.17g angularError=%.17g transverseErrorM=%.17g "
                "transverseSpeedMps=%.17g independentM=%.17g residual=%.17g updates=%d\n",
                int(damped), maximumWork, maximumGain, maximumEnergyError, maximumLinear,
                maximumAngular, maximumTransverse, maximumTransverseSpeed, independent,
                maximumResidual, maximumUpdates);
    require(maximumWork <= 1e-6 && maximumGain <= 1 && maximumLinear <= 1e-8 &&
                maximumAngular <= 1e-8 && maximumTransverse <= 1e-12 &&
                maximumTransverseSpeed <= 1e-10 && independent > 1e-5 &&
                maximumResidual <= 1e-8 && (damped || maximumEnergyError <= 1e-6),
            "Reduced prismatic original geometry, energy or momentum gate failed");
}

void derivatives() {
    implicit_planar::World definition;
    definition.support = false;
    definition.gravity = 0;
    // Nonzero COM, theta and slider coordinates/rates test coupled metric
    // derivatives; this fixture audits the formula, not the retained time trace.
    const double theta = .37;
    const double omega = .29;
    const auto first = reduced_prismatic::rotate({.013, -.7}, theta);
    const auto second = reduced_prismatic::rotate({-.021, .7}, theta);
    const auto firstSpeed = reduced_prismatic::rotate({.17 + .7 * omega, .013 * omega}, theta);
    const auto secondSpeed = reduced_prismatic::rotate({-.11 - .7 * omega, -.021 * omega}, theta);
    definition.bodies = {{1000, 200, {.4, -.2, theta}, {.3, -.1, omega}},
                         {100, 10, {.4 + first[0], -.2 + first[1], theta},
                          {.3 + firstSpeed[0], -.1 + firstSpeed[1], omega}},
                         {150, 12, {.4 + second[0], -.2 + second[1], theta},
                          {.3 + secondSpeed[0], -.1 + secondSpeed[1], omega}}};
    const std::vector<director_planar::Prismatic> joints = {
        {0, 1, {1, 0}, {0, -.7}, 400000, 0},
        {0, 2, {1, 0}, {0, .7}, 400000, 0}
    };
    reduced_prismatic::World world(definition, joints);
    const auto state = world.state();
    const auto value = world.inspect(state);
    const size_t count = state.size() / 2;
    double gradientError = 0;
    for (size_t coordinate = 0; coordinate < state.size(); ++coordinate) {
        auto plus = state;
        auto minus = state;
        const double delta = 1e-5 * std::max(1., std::abs(state[coordinate]));
        plus[coordinate] += delta;
        minus[coordinate] -= delta;
        const double gradient = (world.inspect(plus).energy - world.inspect(minus).energy) / (2 * delta);
        const double expected = coordinate < count ? -value.rate[count + coordinate]
                                                    : value.rate[coordinate - count];
        gradientError = std::max(gradientError, std::abs(gradient - expected));
    }
    const auto matrix = world.inertia();
    const double angularSpeed = value.velocity[0];
    double physicalKinetic = 0;
    for (const auto& body : world.bodies()) {
        physicalKinetic += .5 * body.mass * (body.v[0] * body.v[0] + body.v[1] * body.v[1]) +
                           .5 * body.inertia * body.v[2] * body.v[2];
    }
    double physicalEnergy = physicalKinetic;
    for (size_t joint = 0; joint < joints.size(); ++joint) {
        physicalEnergy += .5 * joints[joint].stiffness * state[joint + 1] * state[joint + 1];
    }
    double momentumError = 0;
    for (size_t row = 0; row < count; ++row) {
        double reconstructed = 0;
        for (size_t column = 0; column < count; ++column) {
            reconstructed += matrix[row * count + column] * value.velocity[column];
        }
        momentumError = std::max(momentumError, std::abs(reconstructed - state[count + row]));
    }
    std::printf("reduced_derivatives gradientError=%.17g physicalEnergyErrorJ=%.17g "
                "metricMomentumError=%.17g angularSpeed=%.17g\n",
                gradientError, std::abs(physicalEnergy - value.energy), momentumError, angularSpeed);
    require(gradientError <= 1e-6 && std::abs(physicalEnergy - value.energy) <= 1e-9 &&
                momentumError <= 1e-10 && std::abs(angularSpeed - omega) <= 1e-12,
            "Reduced Hamiltonian derivative or independent physical energy failed");
}

} // namespace

int main(int argc, char** argv) {
    try {
        const std::string mode = argc > 1 ? argv[1] : "damped";
        if (mode == "derivatives") {
            derivatives();
        } else {
            require(mode == "damped" || mode == "conservative", "Unknown reduced prismatic probe mode");
            run(mode == "damped");
        }
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
