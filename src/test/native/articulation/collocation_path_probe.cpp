// Independent path-audit controls: exact polynomial minima, correlated
// coordinate cancellation and nonlinear trigonometric bounds. This is evidence
// for the boundary audit only, not for the physical contact integrator.
#include "collocation_path.h"

#include <cstdio>
#include <string>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

struct Rate {
    std::vector<double> rate;
};

void controls() {
    using collocation_path::Enclosure;
    const director_planar::GaussTableau table;
    std::array<Rate, director_planar::GaussTableau::stages> stages;
    for (int stage = 0; stage < table.stages; ++stage) {
        const double t = table.nodes[stage];
        // x=(t-.5)^2-.01 has endpoints .24 and an interior minimum -.01.
        // The other two coordinates are individually large and opposite.
        stages[stage].rate = {2 * t - 1, 2000 * t, -2000 * t, .2};
    }
    const collocation_path::Polynomial path({.24, 123., -123., .3}, stages, 1);
    bool negativeRejected = false;
    try {
        path.requireNonpenetration([](const auto& state) {
            return std::array<Enclosure, 1>{state[0]};
        }, 1e-9);
    } catch (const std::runtime_error& error) {
        std::fprintf(stderr, "path_negative_control observedReason=%s\n", error.what());
        negativeRejected = std::string(error.what()) ==
                           "Collocation path crosses the physical contact boundary";
    }
    require(negativeRejected, "Endpoint-safe path did not reject its exact interior penetration");
    const auto cancellationCells = path.requireNonpenetration([](const auto& state) {
        return std::array<Enclosure, 1>{state[1] + state[2]};
    }, 1e-9);
    // Compare enclosures against an independent closed-form path at endpoints
    // and extrema. No probe sampling is used to accept a collision trajectory.
    double maximumViolation = 0;
    for (const auto cell : {std::array<double, 2>{0, 1}, {.2, .6}, {.5, .5}}) {
        const auto values = path.enclosures(cell[0], cell[1]);
        const auto trig = collocation_path::sin(values[3]).range();
        const auto polynomial = values[0].range();
        const double exactLow = cell[0] <= .5 && cell[1] >= .5
                                    ? -.01 : std::min(std::pow(cell[0] - .5, 2),
                                                     std::pow(cell[1] - .5, 2)) - .01;
        const double exactHigh = std::max(std::pow(cell[0] - .5, 2),
                                          std::pow(cell[1] - .5, 2)) - .01;
        maximumViolation = std::max({maximumViolation,
            polynomial.lower - exactLow, exactHigh - polynomial.upper,
            trig.lower - std::sin(.3 + .2 * cell[0]),
            std::sin(.3 + .2 * cell[1]) - trig.upper});
    }
    require(maximumViolation == 0, "Conservative path enclosure missed an exact analytic extremum");
    std::printf("collocation_path_controls hiddenPenetrationRejected=1 cancellationCells=%zu "
                "maximumEnclosureViolation=%.17g\n", cancellationCells, maximumViolation);
}

} // namespace

int main() {
    try {
        controls();
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
