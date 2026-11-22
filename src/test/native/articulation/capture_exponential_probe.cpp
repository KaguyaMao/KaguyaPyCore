#include "capture_exponential_trace.h"
#include "capture_exponential_balance.h"
#include "capture_reaction_certificate.h"
#include "exponential_forcing_grid.h"
#include "root_cause_scenarios.h"

#include <cstdio>
#include <iostream>
#include <string>

namespace {

using capture_separation::Vector;

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void inverseControls() {
    auto definition = root_cause::makePulseWorld(root_cause::Scheme::Backward);
    definition.support = true;
    definition.gravity = -9.81;
    constexpr double differenceStep = 1e-5;
    double tangentError = 0;
    double inverseError = 0;
    double inertiaError = 0;
    for (int support : {0, 1, 4}) {
        definition.supportBody = support;
        const capture_separation::Chart chart(definition);
        const auto count = chart.dimension();
        const auto size = 2 * count + 1;
        Vector state(size, 0);
        state.back() = 1;
        for (std::size_t index = 0; index < count; ++index) {
            state[index] = std::sin(index + .2);
            state[count + index] = .5 * std::cos(index + .4);
        }
        const auto geometry = chart.lift(state);
        const auto rows = geometry.pose.size();
        const auto inverse = chart.inverseVelocityJacobian(geometry);

        // Compare the inverse with the derivative of the physical chart,
        // reconstructed independently from position-only central differences.
        for (std::size_t column = 0; column < count; ++column) {
            auto plus = state;
            auto minus = state;
            plus[column] += differenceStep;
            minus[column] -= differenceStep;
            const auto upper = chart.lift(plus).pose;
            const auto lower = chart.lift(minus).pose;
            for (std::size_t row = 0; row < count; ++row) {
                double product = 0;
                for (std::size_t component = 0; component < rows; ++component) {
                    const double derivative = (upper[component] - lower[component]) / (2 * differenceStep);
                    product += inverse[row * rows + component] * derivative;
                }
                tangentError = std::max(tangentError, std::abs(product - (row == column)));
            }
        }

        Vector chartInertia(count * count, 0);
        auto bodies = definition.bodies;
        for (std::size_t component = 0; component < rows; ++component) {
            auto& body = bodies[component / 3];
            body.q[component % 3] = geometry.pose[component];
            body.v[component % 3] = 0;
            const double inertia = component % 3 == 2 ? body.inertia : body.mass;
            const auto* worldRow = geometry.jacobian.data() + component * count;
            for (std::size_t row = 0; row < count; ++row) {
                body.v[component % 3] += worldRow[row] * state[count + row];
                for (std::size_t column = 0; column < count; ++column) {
                    chartInertia[row * count + column] += worldRow[row] * inertia * worldRow[column];
                }
            }
        }
        const auto restored = chart.coordinates(bodies);
        for (std::size_t index = 0; index < size; ++index) {
            inverseError = std::max(inverseError, std::abs(state[index] - restored[index]));
        }

        // Apply every independent unit chart capture load and check M*a = f
        // after assembling a by the local inverse, using the original inertia.
        const capture_separation::ExponentialField field(chart, definition, state);
        const auto& generator = field.frozenGenerator();
        for (const auto column : chart.separationIndices()) {
            for (std::size_t row = 0; row < count; ++row) {
                double load = 0;
                for (std::size_t inner = 0; inner < count; ++inner) {
                    const double response = -generator[(count + inner) * size + column] / definition.stiffness;
                    load += chartInertia[row * count + inner] * response;
                }
                inertiaError = std::max(inertiaError, std::abs(load - (row == column)));
            }
        }
        bodies[support].v[0] = .01;
        bool rejected = false;
        try {
            chart.coordinates(bodies);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected, "Capture chart discarded incompatible incoming normal motion");
    }
    definition.captures.push_back({3, 4, {0, 0}, {0, 0}});
    bool cycleRejected = false;
    try {
        const capture_separation::Chart chart(definition);
    } catch (const std::invalid_argument&) {
        cycleRejected = true;
    }
    std::printf("capture_inverse tangentError=%.17g inverseError=%.17g inertiaError=%.17g cycleRejected=%d\n",
                tangentError, inverseError, inertiaError, int(cycleRejected));
    require(tangentError <= 1e-8 && inverseError <= 1e-12 && inertiaError <= 1e-12 && cycleRejected,
            "Capture inverse chart contract failed");
}

void singleCornerControls() {
    using namespace capture_separation;
    auto definition = root_cause::makePulseWorld(root_cause::Scheme::Backward);
    definition.support = true;
    definition.gravity = -9.81;
    const auto supported = static_cast<std::size_t>(definition.supportBody);
    const auto worldSize = 3 * definition.bodies.size();
    double maxRoundTrip = 0;
    double maxUnitLoadDefect = 0;
    double maxWorldAccelerationDefect = 0;
    double maxReactionDefect = 0;
    for (const std::size_t held : {0, 1}) {
        const Chart chart(definition, held);
        const auto count = chart.dimension();
        require(count + 1 == worldSize && !chart.hasFixedFace(), "Single corner must remove exactly one coordinate");
        const auto size = 2 * count + 1;
        Vector state(size, 0);
        state.back() = 1;
        for (std::size_t i = 0; i < count; ++i) {
            state[i] = .125 * std::sin(i + .4);
            state[count + i] = .75 * std::cos(i + .2);
        }
        // Preserve the first fixture as a negative control. The chart keeps
        // the retained corner on the plane but does not select a feasible face.
        state[1] = held == 0 ? .125 : -.125;
        const auto penetratingBodies = physicalBodies(definition, chart, state);
        const auto& penetratingPlate = penetratingBodies[supported];
        const auto retainedArm = definition.corner(static_cast<int>(held));
        const auto departingArm = definition.corner(static_cast<int>(1 - held));
        const auto retainedBelowControl = implicit_planar::point(penetratingPlate, retainedArm);
        const auto departingBelowControl = implicit_planar::point(penetratingPlate, departingArm);
        const double penetration = 2 * definition.halfExtent * std::sin(.125);
        require(std::abs(retainedBelowControl.y - definition.floor) <= 1e-15 &&
                    std::abs(departingBelowControl.y - definition.floor + penetration) <= 1e-15 &&
                    departingBelowControl.y < definition.floor,
                "Original tilt did not expose the inactive corner's penetration");

        // Mirror the tilt so the departing corner is above the plane.
        state[1] = -state[1];
        const auto geometry = chart.lift(state);
        const auto bodies = physicalBodies(definition, chart, state);
        const auto& plate = bodies[supported];
        const auto point = implicit_planar::point(plate, retainedArm);
        const auto speed = implicit_planar::speed(plate, point);
        const auto departing = implicit_planar::point(plate, departingArm);
        require(std::abs(point.y - definition.floor) <= 1e-15 && std::abs(speed[0]) <= 1e-15 &&
                    departing.y > definition.floor && std::abs(plate.v[2]) > .1,
                "Single-corner chart failed retained position/velocity or suppressed departing motion");

        const auto roundTrip = chart.coordinates(bodies);
        for (std::size_t i = 0; i < size; ++i) {
            maxRoundTrip = std::max(maxRoundTrip, std::abs(state[i] - roundTrip[i]));
        }
        auto incompatible = bodies;
        incompatible[supported].v[0] += .01;
        bool handoffRejected = false;
        try {
            chart.coordinates(incompatible);
        } catch (const std::invalid_argument&) {
            handoffRejected = true;
        }
        require(handoffRejected, "Single-corner chart projected incompatible normal velocity");

        const ExponentialField field(chart, definition, state);
        const auto& generator = field.frozenGenerator();
        // Check each spring column against the full J^T D J, including the
        // constrained height row that is absent from the local inverse.
        for (const auto column : chart.separationIndices()) {
            for (std::size_t row = 0; row < count; ++row) {
                double force = 0;
                for (std::size_t dof = 0; dof < worldSize; ++dof) {
                    double acceleration = 0;
                    for (std::size_t inner = 0; inner < count; ++inner) {
                        acceleration -= geometry.jacobian[dof * count + inner] *
                                        generator[(count + inner) * size + column] / definition.stiffness;
                    }
                    const auto& body = bodies[dof / 3];
                    const double inertia = dof % 3 == 2 ? body.inertia : body.mass;
                    force += geometry.jacobian[dof * count + row] * inertia * acceleration;
                }
                maxUnitLoadDefect = std::max(maxUnitLoadDefect, std::abs(force - (row == column)));
            }
        }

        // Compare the actual acceleration against Cartesian forces and one
        // scalar normal balance, without using the chart metric or inverse.
        std::vector<implicit_planar::Vec> load(bodies.size());
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            load[i][0] = bodies[i].mass * definition.gravity;
        }
        for (const auto& capture : definition.captures) {
            const auto a = implicit_planar::point(bodies[capture.a], capture.pa);
            const auto b = implicit_planar::point(bodies[capture.b], capture.pb);
            const auto va = implicit_planar::speed(bodies[capture.a], a);
            const auto vb = implicit_planar::speed(bodies[capture.b], b);
            const double fy = -definition.stiffness * (a.y - b.y) - definition.damping * (va[0] - vb[0]);
            const double fz = -definition.stiffness * (a.z - b.z) - definition.damping * (va[1] - vb[1]);
            load[capture.a][0] += fy;
            load[capture.a][1] += fz;
            load[capture.a][2] += a.ry * fz - a.rz * fy;
            load[capture.b][0] -= fy;
            load[capture.b][1] -= fz;
            load[capture.b][2] -= b.ry * fz - b.rz * fy;
        }
        auto& plateLoad = load[supported];
        const double freeNormal = plateLoad[0] / plate.mass - point.rz * plateLoad[2] / plate.inertia -
                                  point.ry * plate.v[2] * plate.v[2];
        const double normal = -freeNormal / (1 / plate.mass + point.rz * point.rz / plate.inertia);
        const auto readback = observe(definition, chart, state);
        require(readback.normalForce[1 - held] == 0 && std::isfinite(readback.normalForce[held]),
                "Single-corner load readback populated an inactive corner or produced a nonfinite force");
        maxReactionDefect = std::max(maxReactionDefect,
            std::abs(readback.normalForce[held] - normal) / std::max(1., std::abs(normal)));
        plateLoad[0] += normal;
        plateLoad[2] -= point.rz * normal;

        const auto defect = field.valueAndSlope(state).first;
        Vector acceleration(count, 0);
        for (std::size_t row = 0; row < count; ++row) {
            for (std::size_t column = 0; column < size; ++column) {
                acceleration[row] += generator[(count + row) * size + column] * state[column];
            }
            acceleration[row] += defect[row];
        }
        for (std::size_t dof = 0; dof < worldSize; ++dof) {
            double lifted = geometry.convective[dof];
            for (std::size_t j = 0; j < count; ++j) {
                lifted += geometry.jacobian[dof * count + j] * acceleration[j];
            }
            const auto& body = bodies[dof / 3];
            const double inertia = dof % 3 == 2 ? body.inertia : body.mass;
            const double expected = load[dof / 3][dof % 3] / inertia;
            const double scaledError = std::abs(lifted - expected) / std::max(1., std::abs(expected));
            maxWorldAccelerationDefect = std::max(maxWorldAccelerationDefect, scaledError);
        }

        bool faceProofRejected = false;
        try {
            certifyReaction(definition, chart, generator, state, {0, root_cause::timeStepSeconds}, {Vector(count)});
        } catch (const std::invalid_argument&) {
            faceProofRejected = true;
        }
        require(faceProofRejected, "Single corner reused an inapplicable fixed-face certificate");
    }
    std::printf("capture_single_corner roundTrip=%.17g unitLoadDefect=%.17g scaledAccelerationDefect=%.17g "
                "scaledReactionDefect=%.17g\n",
                maxRoundTrip, maxUnitLoadDefect, maxWorldAccelerationDefect, maxReactionDefect);
    require(maxRoundTrip <= 1e-12 && maxUnitLoadDefect <= 1e-12 && maxWorldAccelerationDefect <= 1e-8 &&
                maxReactionDefect <= 1e-12,
            "Single-corner capture chart failed its inertia or physical acceleration contract");
}

void read(double& number) {
    if (!(std::cin >> number) || !std::isfinite(number)) {
        throw std::invalid_argument("Invalid capture continuation input");
    }
}

void continuation(bool nativeGrid) {
    auto definition = root_cause::makePulseWorld(root_cause::Scheme::Backward);
    definition.support = true;
    definition.gravity = -9.81;
    std::size_t nodeCount = 0;
    int budget = 0;
    if (!nativeGrid && (!(std::cin >> nodeCount) || nodeCount < 3 || nodeCount > 10000)) {
        throw std::invalid_argument("Invalid capture continuation dimensions");
    }
    if (!(std::cin >> budget) || budget < 1 || budget > 20) {
        throw std::invalid_argument("Invalid capture continuation update budget");
    }
    for (auto& body : definition.bodies) {
        for (double& component : body.q) {
            read(component);
        }
        for (double& component : body.v) {
            read(component);
        }
    }
    const capture_separation::Chart chart(definition);
    const auto initial = chart.coordinates(definition.bodies);
    const capture_separation::ExponentialField field(chart, definition, initial);
    const auto& generator = field.frozenGenerator();
    Vector times(nodeCount);
    if (nativeGrid) {
        double duration = 0;
        read(duration);
        times = polynomial_exponential::forcingGrid(generator, initial.size(), duration);
    } else {
        for (double& time : times) {
            read(time);
        }
        if (!(times.back() > 0 && times.back() <= root_cause::timeStepSeconds)) {
            throw std::invalid_argument("Continuation is not within one 60 Hz physical step");
        }
    }
    const polynomial_exponential::HermitePath path(generator, initial, times);
    const auto trial = path.solve(field, budget);

    capture_separation::writeContinuation(std::cout, initial, field, times, trial, nativeGrid);
}

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 1) {
            continuation(false);
        } else if (argc == 2 && std::string(argv[1]) == "native-grid") {
            continuation(true);
        } else if (argc == 2 && std::string(argv[1]) == "inverse-controls") {
            inverseControls();
        } else if (argc == 2 && std::string(argv[1]) == "single-corner-controls") {
            singleCornerControls();
        } else {
            throw std::invalid_argument("Unknown capture exponential probe mode");
        }
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
