// One simultaneous collocation trial with algebraic stage-normal reactions.
// A caller defines its physical contact law and residual norm. All stages and
// reactions remain private until the caller's physical audits accept the step.
#pragma once

#include "gauss_tableau.h"
#include "implicit_planar.h"

#include <chrono>
#include <cstdlib>

namespace canonical_contact {

template <class Evaluation> struct Trial {
    std::vector<double> state;
    std::array<Evaluation, director_planar::GaussTableau::stages> stages;
    std::array<std::vector<double>, director_planar::GaussTableau::stages> reactions;
    double residual = 0;
    double rawResidual = 0;
    int updates = 0;
};

template <class Evaluate, class ContactResidual, class PhysicalNorm>
auto solve(const std::vector<double>& before,
           size_t contacts,
           double dt,
           Evaluate evaluate,
           ContactResidual contactResidual,
           PhysicalNorm physicalNorm,
           int budget = 20) {
    if (!(dt > 0) || !std::isfinite(dt) || before.empty() ||
        !std::isfinite(implicit_planar::norm(before)) || budget < 0 || budget > 20) {
        throw std::invalid_argument("Finite contact canonical state and positive dt required");
    }
    const director_planar::GaussTableau tableau;
    const size_t count = before.size();
    const size_t stride = count + contacts;
    size_t evaluationCount = 0;
    size_t lawCount = 0;
    const auto start = std::chrono::steady_clock::now();
    using Evaluation = decltype(evaluate(before, std::vector<double>(contacts, 0)));
    Trial<Evaluation> result;
    auto stateAt = [&](const std::vector<double>& increments, int stage) {
        auto state = before;
        for (size_t component = 0; component < count; ++component) {
            state[component] += dt * increments[stage * stride + component];
        }
        return state;
    };
    auto loadsAt = [&](const std::vector<double>& increments, int stage) {
        return std::vector<double>(increments.begin() + stage * stride + count,
                                   increments.begin() + (stage + 1) * stride);
    };
    auto evaluations = [&](const std::vector<double>& increments) {
        std::array<Evaluation, director_planar::GaussTableau::stages> values;
        for (int stage = 0; stage < tableau.stages; ++stage) {
            ++evaluationCount;
            values[stage] = evaluate(stateAt(increments, stage), loadsAt(increments, stage));
        }
        return values;
    };
    auto laws = [&](const std::vector<double>& increments) {
        std::array<std::vector<double>, director_planar::GaussTableau::stages> result;
        for (int stage = 0; stage < tableau.stages; ++stage) {
            result[stage] = contactResidual(stateAt(increments, stage), loadsAt(increments, stage));
            ++lawCount;
        }
        return result;
    };
    auto equations = [&](const std::vector<double>& increments, const auto& values, const auto& law) {
        auto residual = increments;
        for (int stage = 0; stage < tableau.stages; ++stage) {
            for (size_t component = 0; component < count; ++component) {
                for (int other = 0; other < tableau.stages; ++other) {
                    residual[stage * stride + component] -=
                        tableau.coefficients[stage][other] * values[other].rate[component];
                }
            }
            for (size_t contact = 0; contact < contacts; ++contact) {
                residual[stage * stride + count + contact] = law[stage][contact];
            }
        }
        return residual;
    };
    std::vector<double> increments(tableau.stages * stride, 0);
    for (result.updates = 0; result.updates < budget; ++result.updates) {
        const auto values = evaluations(increments);
        const auto law = laws(increments);
        auto residual = equations(increments, values, law);
        result.residual = physicalNorm(increments, residual, dt);
        result.rawResidual = implicit_planar::norm(residual);
        if (std::getenv("SPARK_CANONICAL_TRACE")) {
            std::fprintf(stderr,
                         "canonical_contact_trace update=%d physicalResidual=%.17g rawResidual=%.17g "
                         "evaluations=%zu laws=%zu elapsedSeconds=%.6f\n",
                         result.updates, result.residual, result.rawResidual, evaluationCount, lawCount,
                         std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
        }
        if (result.residual <= 1e-10) {
            break;
        }
        std::vector<double> matrix(residual.size() * residual.size(), 0);
        for (size_t column = 0; column < increments.size(); ++column) {
            const int affected = column / stride;
            const double delta = 1e-6 * std::max(1., std::abs(increments[column]));
            auto plus = increments;
            auto minus = increments;
            plus[column] += delta;
            minus[column] -= delta;
            auto upperValues = values;
            auto lowerValues = values;
            upperValues[affected] = evaluate(stateAt(plus, affected), loadsAt(plus, affected));
            lowerValues[affected] = evaluate(stateAt(minus, affected), loadsAt(minus, affected));
            evaluationCount += 2;
            auto upperLaw = law;
            auto lowerLaw = law;
            upperLaw[affected] = contactResidual(stateAt(plus, affected), loadsAt(plus, affected));
            lowerLaw[affected] = contactResidual(stateAt(minus, affected), loadsAt(minus, affected));
            lawCount += 2;
            const auto upper = equations(plus, upperValues, upperLaw);
            const auto lower = equations(minus, lowerValues, lowerLaw);
            for (size_t row = 0; row < residual.size(); ++row) {
                matrix[row * residual.size() + column] = (upper[row] - lower[row]) / (2 * delta);
            }
        }
        for (auto& value : residual) {
            value = -value;
        }
        const auto update = implicit_planar::linear(matrix, residual);
        for (size_t component = 0; component < increments.size(); ++component) {
            increments[component] += update[component];
        }
    }
    result.stages = evaluations(increments);
    const auto residual = equations(increments, result.stages, laws(increments));
    result.residual = physicalNorm(increments, residual, dt);
    result.rawResidual = implicit_planar::norm(residual);
    if (!std::isfinite(result.rawResidual) || !std::isfinite(result.residual) || result.residual > 1e-8) {
        throw std::runtime_error("Canonical contact trial rejected without commit");
    }
    result.state = before;
    for (int stage = 0; stage < tableau.stages; ++stage) {
        result.reactions[stage] = loadsAt(increments, stage);
        for (size_t component = 0; component < count; ++component) {
            result.state[component] += dt * tableau.weights[stage] * result.stages[stage].rate[component];
        }
    }
    return result;
}

} // namespace canonical_contact
