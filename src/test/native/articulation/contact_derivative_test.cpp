// Independent checks of the generalized contact derivative and retained startup.
// This is not a replacement for the original failed end-damping contracts.
#include "root_cause_scenarios.h"

#include <cstdio>
#include <stdexcept>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void derivativeBranches() {
    double maxError = 0;
    int gapBranches = 0;
    int impulseBranches = 0;
    for (const auto scheme : {root_cause::Scheme::Backward, root_cause::Scheme::Midpoint}) {
        for (bool touching : {false, true}) {
            auto world = root_cause::makeContactWorld();
            world.momentum = scheme == root_cause::Scheme::Midpoint;
            world.activeContactDerivative = true;
            world.bodies[0].q = {touching ? -.02 : .2, .03, .21};
            world.bodies[0].v = {.01, -.02, .3};
            const auto before = world.bodies;
            const std::vector<double> iterate = {.04, -.01, -.2, 3, 4, 5, 6};
            const auto matrix = world.newtonJacobian(before, iterate, root_cause::timeStepSeconds);
            const auto after = world.state(before, iterate, root_cause::timeStepSeconds);

            for (int corner = 0; corner < 4; ++corner) {
                const size_t row = 3 + corner;
                const auto endpoint = implicit_planar::point(after[0], world.corner(corner));
                const bool gapBranch = (endpoint.y - world.floor) / root_cause::timeStepSeconds <=
                                       iterate[row] / after[0].mass;
                // Test inputs are separated from the branch switch. Compare to
                // independent central differences of the full residual there.
                for (size_t column = 0; column < iterate.size(); ++column) {
                    auto plus = iterate;
                    auto minus = iterate;
                    const double increment = 1e-7;
                    plus[column] += increment;
                    minus[column] -= increment;
                    const auto upper = world.equations(before, plus, root_cause::timeStepSeconds);
                    const auto lower = world.equations(before, minus, root_cause::timeStepSeconds);
                    const double measured = (upper[row] - lower[row]) / (2 * increment);
                    maxError = std::max(maxError,
                                        std::abs(matrix[row * iterate.size() + column] - measured));
                }
                if (gapBranch) {
                    ++gapBranches;
                } else {
                    ++impulseBranches;
                }
            }
        }
    }
    require(maxError < 1e-8, "active contact derivative differs from independent perturbation");
    require(gapBranches > 0 && impulseBranches > 0,
            "contact derivative test must cover both active branches");
    std::printf(
        "contact_derivative maxFiniteDifferenceError=%.12g gapBranches=%d impulseBranches=%d\n",
        maxError,
        gapBranches,
        impulseBranches);
}

void originalStartup() {
    for (const auto scheme : {root_cause::Scheme::Backward, root_cause::Scheme::EndpointDamping}) {
        auto world = root_cause::makeStaticWorld(scheme);
        world.activeContactDerivative = true;
        double maxWorkError = 0;
        for (int step = 0; step < root_cause::traceStepCount; ++step) {
            world.step(root_cause::timeStepSeconds);
            maxWorkError = std::max(maxWorkError, world.workBalanceError);
        }
        const double gapError =
            std::abs(world.bodies[1].q[0] - world.bodies[0].q[0] - 1000 * 9.81 / world.stiffness);
        const double impulseError = std::abs(world.normalImpulse - 1050 * 9.81 / 60);
        require(gapError <= 1e-12 && impulseError <= 1e-7 && maxWorkError <= 1e-6,
                "original uncompressed startup accuracy gate failed");
        std::printf(
            "contact_startup scheme=%s gapErrorM=%.12g impulseErrorNs=%.12g workErrorJ=%.12g\n",
            root_cause::schemeName(scheme),
            gapError,
            impulseError,
            maxWorkError);
    }
}

void derivativeTies() {
    double maximumError = 0;
    int checks = 0;
    for (bool midpoint : {false, true}) {
        auto world = root_cause::makeContactWorld();
        world.momentum = midpoint;
        world.activeContactDerivative = true;
        world.bodies[0].q = {.12, .03, .21};
        world.bodies[0].v = {.01, -.02, .3};
        const auto before = world.bodies;
        std::vector<double> iterate = {.04, -.01, -.2, 0, 0, 0, 0};
        const auto after = world.state(before, iterate, root_cause::timeStepSeconds);
        for (int corner = 0; corner < 4; ++corner) {
            const size_t row = 3 + corner;
            // Zero impulse and exactly zero gap give a reproducible tie without
            // assuming rounded products of nonzero gap/mass can be identical.
            world.floor = implicit_planar::point(after[0], world.corner(corner)).y;
            iterate[row] = 0;
            const auto tie = world.newtonJacobian(before, iterate, root_cause::timeStepSeconds);
            const auto values = world.equations(before, iterate, root_cause::timeStepSeconds);
            constexpr double delta = 1e-7;
            auto gapSide = iterate;
            gapSide[0] -= delta;
            const auto negative = world.equations(before, gapSide, root_cause::timeStepSeconds);
            maximumError = std::max(maximumError,
                std::abs((values[row] - negative[row]) / delta - tie[row * iterate.size()]));
            maximumError = std::max(maximumError, std::abs(tie[row * iterate.size() + row]));
            // The other limiting derivative is the impulse branch. Move strictly
            // into it and compare the exact lambda/m slope independently.
            auto impulseSide = iterate;
            impulseSide[row] = -delta;
            const auto other = world.newtonJacobian(before, impulseSide, root_cause::timeStepSeconds);
            maximumError = std::max(maximumError,
                std::abs(other[row * iterate.size() + row] - 1 / world.bodies[0].mass));
            maximumError = std::max(maximumError, std::abs(other[row * iterate.size()]));
            checks += 4;
        }
    }
    std::printf("contact_derivative_ties checks=%d maximumOneSidedError=%.17g\n", checks, maximumError);
    require(checks == 32 && maximumError < 1e-8,
            "Contact tie generalized derivative or branch limit failed");
}

} // namespace

int main() {
    try {
        derivativeBranches();
        derivativeTies();
        originalStartup();
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "Contact derivative contract failed: %s\n", error.what());
        return 1;
    }
}
