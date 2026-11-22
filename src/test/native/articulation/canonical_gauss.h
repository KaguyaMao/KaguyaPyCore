// Coupled canonical-state Gauss trial used by the slider and forest oracles.
// No state is committed here. The caller audits physical work and installs once.
#pragma once

#include "gauss_tableau.h"
#include "implicit_planar.h"

#include <cstdlib>

namespace canonical_gauss {

template <class Evaluation> struct Trial {
    std::vector<double> state;
    std::array<Evaluation, director_planar::GaussTableau::stages> stages;
    double residual = 0;
    double rawResidual = 0;
    int updates = 0;
};

template <class Evaluate, class PhysicalNorm>
auto solve(const std::vector<double>& before,
           double dt,
           Evaluate evaluate,
           PhysicalNorm physicalNorm) {
    if (!(dt > 0) || !std::isfinite(dt) || before.empty() ||
        !std::isfinite(implicit_planar::norm(before))) {
        throw std::invalid_argument("Finite canonical state and positive time step required");
    }
    const director_planar::GaussTableau tableau;
    const size_t count = before.size();
    using Evaluation = decltype(evaluate(before));
    Trial<Evaluation> result;
    auto evaluateStage = [&](const std::vector<double>& increments, int stage) {
        auto trial = before;
        for (size_t component = 0; component < count; ++component) {
            trial[component] += dt * increments[stage * count + component];
        }
        return evaluate(trial);
    };
    auto stageStates = [&](const std::vector<double>& increments) {
        std::array<Evaluation, director_planar::GaussTableau::stages> stages;
        for (int stage = 0; stage < tableau.stages; ++stage) {
            stages[stage] = evaluateStage(increments, stage);
        }
        return stages;
    };
    auto assembleEquations = [&](const std::vector<double>& increments, const auto& stages) {
        auto residual = increments;
        for (int stage = 0; stage < tableau.stages; ++stage) {
            for (size_t component = 0; component < count; ++component) {
                for (int other = 0; other < tableau.stages; ++other) {
                    residual[stage * count + component] -=
                        tableau.coefficients[stage][other] * stages[other].rate[component];
                }
            }
        }
        return residual;
    };
    auto equations = [&](const std::vector<double>& increments) {
        return assembleEquations(increments, stageStates(increments));
    };
    std::vector<double> increments(tableau.stages * count, 0);
    for (result.updates = 0; result.updates < 20; ++result.updates) {
        const auto stages = stageStates(increments);
        auto values = assembleEquations(increments, stages);
        result.rawResidual = implicit_planar::norm(values);
        result.residual = physicalNorm(increments, values, dt);
        if (std::getenv("SPARK_CANONICAL_TRACE")) {
            size_t worst = 0;
            for (size_t row = 1; row < values.size(); ++row) {
                if (std::abs(values[row]) > std::abs(values[worst])) {
                    worst = row;
                }
            }
            std::fprintf(stderr,
                         "canonical_trace update=%d physicalResidual=%.17g rawResidual=%.17g "
                         "stage=%zu component=%zu value=%.17g\n",
                         result.updates,
                         result.residual,
                         result.rawResidual,
                         worst / count,
                         worst % count,
                         values[worst]);
        }
        if (result.residual <= 1e-10) {
            break;
        }
        std::vector<double> matrix(values.size() * values.size());
        for (size_t column = 0; column < increments.size(); ++column) {
            auto plus = increments;
            auto minus = increments;
            const double delta = 1e-6 * std::max(1., std::abs(increments[column]));
            plus[column] += delta;
            minus[column] -= delta;
            // Each dynamics evaluation depends only on its own stage state.
            // Reuse every unaffected stage, retaining the original residual
            // subtraction order and central-difference arithmetic exactly.
            const int affectedStage = column / count;
            auto upperStages = stages;
            auto lowerStages = stages;
            upperStages[affectedStage] = evaluateStage(plus, affectedStage);
            lowerStages[affectedStage] = evaluateStage(minus, affectedStage);
            const auto upper = assembleEquations(plus, upperStages);
            const auto lower = assembleEquations(minus, lowerStages);
            for (size_t row = 0; row < values.size(); ++row) {
                matrix[row * values.size() + column] = (upper[row] - lower[row]) / (2 * delta);
            }
        }
        for (double& value : values) {
            value = -value;
        }
        if (std::getenv("SPARK_CANONICAL_MATRIX") && result.updates == 3) {
            std::fprintf(stderr, "canonical_matrix {\"stateCount\":%zu,\"before\":[", count);
            for (size_t index = 0; index < before.size(); ++index) {
                std::fprintf(stderr, index ? ",%.17g" : "%.17g", before[index]);
            }
            std::fprintf(stderr, "],\"increments\":[");
            for (size_t index = 0; index < increments.size(); ++index) {
                std::fprintf(stderr, index ? ",%.17g" : "%.17g", increments[index]);
            }
            std::fprintf(stderr, "],\"matrix\":[");
            for (size_t index = 0; index < matrix.size(); ++index) {
                std::fprintf(stderr, index ? ",%.17g" : "%.17g", matrix[index]);
            }
            std::fprintf(stderr, "],\"rhs\":[");
            for (size_t index = 0; index < values.size(); ++index) {
                std::fprintf(stderr, index ? ",%.17g" : "%.17g", values[index]);
            }
            std::fprintf(stderr, "]}\n");
        }
        const auto update = implicit_planar::linear(matrix, values);
        for (size_t component = 0; component < increments.size(); ++component) {
            increments[component] += update[component];
        }
    }
    const auto finalEquations = equations(increments);
    result.rawResidual = implicit_planar::norm(finalEquations);
    result.residual = physicalNorm(increments, finalEquations, dt);
    if (!std::isfinite(result.residual) || result.residual > 1e-8) {
        throw std::runtime_error("Canonical Gauss trial rejected original residual without commit");
    }
    result.stages = stageStates(increments);
    result.state = before;
    for (int stage = 0; stage < tableau.stages; ++stage) {
        for (size_t component = 0; component < count; ++component) {
            result.state[component] +=
                dt * tableau.weights[stage] * result.stages[stage].rate[component];
        }
    }
    return result;
}

} // namespace canonical_gauss
