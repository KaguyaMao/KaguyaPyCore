// Read-only matrix dump for the original static-startup rejection/accuracy gates.
// The output is consumed by an independent SVD diagnostic, not a solver policy.
#include "root_cause_scenarios.h"

#include <cstdio>
#include <exception>
#include <vector>

namespace {

using implicit_planar::Body;
using implicit_planar::World;
using root_cause::timeStepSeconds;

void printArray(const char* name, const std::vector<double>& values) {
    std::printf("\"%s\":[", name);
    for (size_t index = 0; index < values.size(); ++index) {
        if (index != 0) {
            std::printf(",");
        }
        std::printf("%.17g", values[index]);
    }
    std::printf("]");
}

std::vector<double>
jacobian(const World& world, const std::vector<Body>& before, const std::vector<double>& iterate) {
    const size_t count = iterate.size();
    std::vector<double> matrix(count * count);
    for (size_t column = 0; column < count; ++column) {
        auto plus = iterate;
        auto minus = iterate;
        const double increment = 1e-6 * std::max(1., std::abs(iterate[column]));
        plus[column] += increment;
        minus[column] -= increment;
        const auto upper = world.equations(before, plus, timeStepSeconds);
        const auto lower = world.equations(before, minus, timeStepSeconds);
        for (size_t row = 0; row < count; ++row) {
            matrix[row * count + column] = (upper[row] - lower[row]) / (2 * increment);
        }
    }
    return matrix;
}

void inspect(root_cause::Scheme scheme) {
    auto world = root_cause::makeStaticWorld(scheme);
    for (int step = 0; step < 60; ++step) {
        const auto before = world.bodies;
        const size_t velocityCount = 3 * before.size();
        const size_t count = velocityCount + 4;
        std::vector<double> iterate(count, 0);
        for (size_t index = 0; index < velocityCount; ++index) {
            iterate[index] = before[index / 3].v[index % 3];
        }
        for (int iteration = 0; iteration < 20; ++iteration) {
            const auto residual = world.equations(before, iterate, timeStepSeconds);
            if (implicit_planar::norm(residual) <= 1e-10) {
                break;
            }
            const auto matrix = jacobian(world, before, iterate);
            auto rhs = residual;
            for (auto& value : rhs) {
                value = -value;
            }
            const auto update = implicit_planar::linear(matrix, rhs);

            if (step == 0 || step == 59) {
                std::printf("{\"scheme\":\"%s\",\"step\":%d,\"iteration\":%d,\"dimension\":%zu,",
                            root_cause::schemeName(scheme),
                            step + 1,
                            iteration,
                            count);
                printArray("matrix", matrix);
                std::printf(",");
                printArray("rhs", rhs);
                std::printf(",");
                printArray("update", update);
                std::printf("}\n");
            }
            for (size_t index = 0; index < count; ++index) {
                iterate[index] += update[index];
            }
        }
        world.step(timeStepSeconds);
    }
}

} // namespace

int main() {
    try {
        inspect(root_cause::Scheme::Backward);
        inspect(root_cause::Scheme::EndpointDamping);
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "Newton condition diagnostic failed: %s\n", error.what());
        return 1;
    }
}
