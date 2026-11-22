// Audit the support derivative without changing historical physical inputs.
// A converged solve is not automatically evidence of correct physical work.
#include "root_cause_scenarios.h"

#include <cstdio>
#include <exception>

namespace {

void inspectRejectionPremise() {
    for (bool active : {false, true}) {
        auto world = root_cause::makeWorld(root_cause::Scheme::EndpointDamping);
        world.activeContactDerivative = active;
        world.bodies = {
            {1000, 200, {}},
            {100, 10, {0, -.7, 0}, {0, 0, 1e6}},
            {100, 10, {0, .7, 0}},
            {200, 20, {}},
            {50, 1. / 3, {}},
        };
        world.captures = {
            {1, 2, {0, .7}, {0, -.7}},
            {1, 3, {0, .7}, {0, 0}},
            {2, 4, {0, -.7}, {0, 0}},
        };
        const auto before = world.bodies;
        const double initialEnergy = world.energy();
        bool rejected = false;
        try {
            world.step(root_cause::timeStepSeconds);
        } catch (const std::runtime_error&) {
            rejected = true;
        }
        double change = 0;
        for (size_t body = 0; body < before.size(); ++body) {
            for (int axis = 0; axis < 3; ++axis) {
                change =
                    std::max(change, std::abs(before[body].q[axis] - world.bodies[body].q[axis]));
                change =
                    std::max(change, std::abs(before[body].v[axis] - world.bodies[body].v[axis]));
            }
        }
        std::printf("rejection_premise active=%d rejected=%d residual=%.17g updates=%d "
                    "energyChangeJ=%.17g workErrorJ=%.17g stateChange=%.17g\n",
                    int(active),
                    int(rejected),
                    world.residual,
                    world.iterations,
                    world.energy() - initialEnergy,
                    world.workBalanceError,
                    change);
    }
}

void inspectStaticStartup() {
    for (const auto scheme : root_cause::schemes) {
        for (bool active : {false, true}) {
            auto world = root_cause::makeStaticWorld(scheme);
            world.activeContactDerivative = active;
            for (int step = 0; step < root_cause::traceStepCount; ++step) {
                world.step(root_cause::timeStepSeconds);
            }
            std::printf("static_accuracy scheme=%s active=%d gapErrorM=%.17g "
                        "supportErrorNs=%.17g plateVelocityMps=%.17g\n",
                        root_cause::schemeName(scheme),
                        int(active),
                        std::abs(world.bodies[1].q[0] - world.bodies[0].q[0] -
                                 1000 * 9.81 / world.stiffness),
                        std::abs(world.normalImpulse - 1050 * 9.81 / 60),
                        world.bodies[1].v[0]);
        }
    }
}

} // namespace

int main() {
    try {
        inspectRejectionPremise();
        inspectStaticStartup();
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "Contact derivative diagnostic failed: %s\n", error.what());
        return 1;
    }
}
