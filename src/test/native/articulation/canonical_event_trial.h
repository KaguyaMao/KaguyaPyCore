// One detached, simultaneous trial for a single contact onset. Pre/post stages,
// event fraction and impulse are unknowns of the same nonlinear equations.
// Neither trajectory interval is independently committed or integrated by Bullet.
#pragma once

#include "canonical_contact_trial.h"

namespace canonical_event {

template <class Evaluation, class PostEvaluation = Evaluation> struct Trial {
    std::vector<double> state;
    std::vector<double> eventBefore;
    std::vector<double> eventAfter;
    std::vector<double> impulse;
    std::array<Evaluation, director_planar::GaussTableau::stages> beforeStages;
    std::array<PostEvaluation, director_planar::GaussTableau::stages> afterStages;
    std::vector<double> postState;
    double fraction = 0;
    double residual = 0;
    int updates = 0;
};

template <class Evaluate, class EvaluateStages, class EvaluatePostStages,
          class PostInitial, class PostFinal, class Jump, class EventLaw,
          class ForceLaw, class PhysicalNorm, class PostNorm>
auto solvePhases(const std::vector<double>& before,
           size_t contacts,
           const std::vector<double>& postReference,
           size_t postContacts,
           double dt,
           double seedFraction,
           int updateBudget,
           bool initialEvent,
           Evaluate evaluate,
           EvaluateStages evaluateStages,
           EvaluatePostStages evaluatePostStages,
           PostInitial postInitial,
           PostFinal postFinal,
           Jump jump,
           EventLaw eventLaw,
           ForceLaw forceLaw,
           PhysicalNorm physicalNorm,
           PostNorm postNorm) {
    if (!(seedFraction >= 0 && seedFraction < 1) || (!initialEvent && seedFraction == 0) ||
        updateBudget < 1 || updateBudget > 20) {
        throw std::invalid_argument("Interior contact onset and remaining nonlinear budget required");
    }
    const director_planar::GaussTableau table;
    const size_t count = before.size();
    const size_t stride = count + contacts;
    const size_t intervalSize = table.stages * stride;
    const size_t postCount = postReference.size();
    const size_t postStride = postCount + postContacts;
    const size_t postIntervalSize = table.stages * postStride;
    const size_t impulseOffset = intervalSize + postIntervalSize;
    const size_t fractionOffset = impulseOffset + contacts;
    using Evaluation = decltype(evaluate(before, std::vector<double>(contacts, 0)));
    using PostStages = decltype(evaluatePostStages(postReference,
        std::array<std::vector<double>, director_planar::GaussTableau::stages>{},
        std::array<std::vector<double>, director_planar::GaussTableau::stages>{}));
    using PostEvaluation = typename PostStages::value_type;
    struct Values {
        std::array<Evaluation, director_planar::GaussTableau::stages> pre;
        PostStages post;
        std::vector<double> minus;
        std::vector<double> plus;
        std::vector<double> postStart;
    };
    auto stateAt = [&](const auto& iterate, size_t interval, int stage) {
        auto state = interval == 0 ? before : postReference;
        const size_t offset = interval == 0 ? stage * stride : intervalSize + stage * postStride;
        for (size_t component = 0; component < state.size(); ++component) {
            state[component] += dt * iterate[offset + component];
        }
        return state;
    };
    auto forceAt = [&](const auto& iterate, size_t interval, int stage) {
        const size_t offset = interval == 0 ? stage * stride + count
                                             : intervalSize + stage * postStride + postCount;
        const size_t forceCount = interval == 0 ? contacts : postContacts;
        return std::vector<double>(iterate.begin() + offset, iterate.begin() + offset + forceCount);
    };
    auto impulses = [&](const auto& iterate) {
        return std::vector<double>(iterate.begin() + impulseOffset,
                                   iterate.begin() + fractionOffset);
    };
    auto evaluateAll = [&](const auto& iterate, const Values* unchangedPre = nullptr) {
        Values values;
        const double fraction = iterate[fractionOffset];
        values.minus = before;
        std::array<std::vector<double>, director_planar::GaussTableau::stages> preStates;
        std::array<std::vector<double>, director_planar::GaussTableau::stages> postStates;
        std::array<std::vector<double>, director_planar::GaussTableau::stages> preForces;
        std::array<std::vector<double>, director_planar::GaussTableau::stages> postForces;
        for (int stage = 0; stage < table.stages; ++stage) {
            preStates[stage] = stateAt(iterate, 0, stage);
            postStates[stage] = stateAt(iterate, 1, stage);
            preForces[stage] = forceAt(iterate, 0, stage);
            postForces[stage] = forceAt(iterate, 1, stage);
        }
        values.pre = unchangedPre ? unchangedPre->pre : evaluateStages(before, preStates, preForces);
        for (int stage = 0; stage < table.stages; ++stage) {
            for (size_t component = 0; component < count; ++component) {
                values.minus[component] += fraction * dt * table.weights[stage] *
                                           values.pre[stage].rate[component];
            }
        }
        values.plus = jump(values.minus, impulses(iterate));
        values.postStart = postInitial(values.plus);
        values.post = evaluatePostStages(values.postStart, postStates, postForces);
        return values;
    };
    auto equations = [&](const auto& iterate, const Values& values) {
        std::vector<double> residual(iterate.size(), 0);
        const double fraction = iterate[fractionOffset];
        for (int stage = 0; stage < table.stages; ++stage) {
            const size_t pre = stage * stride;
            const size_t post = intervalSize + stage * postStride;
            for (size_t component = 0; component < count; ++component) {
                residual[pre + component] = iterate[pre + component];
                for (int other = 0; other < table.stages; ++other) {
                    residual[pre + component] -= fraction * table.coefficients[stage][other] *
                                                 values.pre[other].rate[component];
                }
            }
            for (size_t component = 0; component < postCount; ++component) {
                residual[post + component] = iterate[post + component] -
                    (values.postStart[component] - postReference[component]) / dt;
                for (int other = 0; other < table.stages; ++other) {
                    residual[post + component] -= (1 - fraction) * table.coefficients[stage][other] *
                                                  values.post[other].rate[component];
                }
            }
            const auto postLaw = forceLaw(values.plus, stateAt(iterate, 1, stage),
                                            forceAt(iterate, 1, stage), values.post[stage],
                                            (1 - fraction) * dt);
            for (size_t contact = 0; contact < contacts; ++contact) {
                // A single onset has no preceding active contact force.
                residual[pre + count + contact] = iterate[pre + count + contact];
            }
            for (size_t contact = 0; contact < postContacts; ++contact) {
                residual[post + postCount + contact] = postLaw[contact];
            }
        }
        const auto law = eventLaw(values.minus, values.plus, impulses(iterate));
        for (size_t contact = 0; contact <= contacts; ++contact) {
            residual[impulseOffset + contact] = law[contact];
        }
        if (initialEvent) {
            // A touching incoming state has a known event time. The same
            // momentum-jump/post-force system remains coupled, with a zero
            // pre-impact interval and no position relocation.
            residual[fractionOffset] = fraction;
        }
        return residual;
    };
    auto norm = [&](const auto& iterate, const auto& residual) {
        double value = 0;
        value = physicalNorm(
            std::vector<double>(iterate.begin(), iterate.begin() + intervalSize),
            std::vector<double>(residual.begin(), residual.begin() + intervalSize), dt);
        value = std::max(value, postNorm(
            std::vector<double>(iterate.begin() + intervalSize, iterate.begin() + impulseOffset),
            std::vector<double>(residual.begin() + intervalSize, residual.begin() + impulseOffset), dt));
        for (size_t row = impulseOffset; row <= fractionOffset; ++row) {
            value = std::max(value, std::abs(residual[row]));
        }
        return value;
    };
    std::vector<double> iterate(fractionOffset + 1, 0);
    iterate[fractionOffset] = seedFraction;
    Trial<Evaluation, PostEvaluation> trial;
    for (trial.updates = 0; trial.updates < updateBudget; ++trial.updates) {
        const auto values = evaluateAll(iterate);
        auto residual = equations(iterate, values);
        trial.residual = norm(iterate, residual);
        if (std::getenv("SPARK_CANONICAL_TRACE")) {
            size_t worst = 0;
            for (size_t row = 1; row < residual.size(); ++row) {
                if (std::abs(residual[row]) > std::abs(residual[worst])) {
                    worst = row;
                }
            }
            std::fprintf(stderr, "canonical_event update=%d residual=%.17g fraction=%.17g "
                                 "worstRow=%zu value=%.17g impulses=",
                         trial.updates, trial.residual, iterate[fractionOffset], worst, residual[worst]);
            for (double impulse : impulses(iterate)) {
                std::fprintf(stderr, " %.17g", impulse);
            }
            std::fprintf(stderr, "\n");
            if (const char* path = std::getenv("SPARK_EVENT_MATRIX")) {
                if (FILE* file = std::fopen(path, "a")) {
                    std::fprintf(file, "{\"update\":%d,\"state\":[", trial.updates);
                    for (size_t component = 0; component < iterate.size(); ++component) {
                        std::fprintf(file, component ? ",%.17g" : "%.17g", iterate[component]);
                    }
                    std::fprintf(file, "],\"residual\":[");
                    for (size_t component = 0; component < residual.size(); ++component) {
                        std::fprintf(file, component ? ",%.17g" : "%.17g", residual[component]);
                    }
                    std::fprintf(file, "]}\n");
                    std::fclose(file);
                }
            }
        }
        if (trial.residual <= 1e-10) {
            break;
        }
        std::vector<double> matrix(iterate.size() * iterate.size(), 0);
        for (size_t column = 0; column < iterate.size(); ++column) {
            const double delta = 1e-6 * std::max(1., std::abs(iterate[column]));
            auto plus = iterate;
            auto minus = iterate;
            plus[column] += delta;
            minus[column] -= delta;
            // Post-interval/fraction/impulse perturbations do not change any
            // pre-interval stage. The event state still uses the perturbed
            // fraction, and the post interval is always re-evaluated.
            const Values* pre = column >= intervalSize ? &values : nullptr;
            const auto upper = equations(plus, evaluateAll(plus, pre));
            const auto lower = equations(minus, evaluateAll(minus, pre));
            for (size_t row = 0; row < iterate.size(); ++row) {
                matrix[row * iterate.size() + column] = (upper[row] - lower[row]) / (2 * delta);
            }
        }
        for (auto& value : residual) {
            value = -value;
        }
        const auto update = implicit_planar::linear(matrix, residual);
        for (size_t component = 0; component < iterate.size(); ++component) {
            iterate[component] += update[component];
        }
    }
    const auto values = evaluateAll(iterate);
    trial.residual = norm(iterate, equations(iterate, values));
    trial.fraction = iterate[fractionOffset];
    if (!std::isfinite(trial.residual) || trial.residual > 1e-8 ||
        !(trial.fraction >= 0 && trial.fraction < 1) ||
        (!initialEvent && trial.fraction == 0)) {
        throw std::runtime_error("Single-onset canonical trial rejected without commit");
    }
    trial.eventBefore = values.minus;
    trial.eventAfter = values.plus;
    trial.impulse = impulses(iterate);
    trial.beforeStages = values.pre;
    trial.afterStages = values.post;
    trial.postState = values.postStart;
    for (int stage = 0; stage < table.stages; ++stage) {
        for (size_t component = 0; component < postCount; ++component) {
            trial.postState[component] += (1 - trial.fraction) * dt * table.weights[stage] *
                                      values.post[stage].rate[component];
        }
    }
    trial.state = postFinal(trial.postState);
    return trial;
}

// Historical same-chart equations remain available unchanged through identity
// transitions. Different post-impact charts use solvePhases and must audit the
// physical handoff explicitly before a world can install the result.
template <class Evaluate, class EvaluateStages, class Jump, class EventLaw, class ForceLaw, class PhysicalNorm>
auto solve(const std::vector<double>& before,
           size_t contacts, double dt, double seedFraction, int updateBudget,
           bool initialEvent, Evaluate evaluate, EvaluateStages evaluateStages,
           Jump jump, EventLaw eventLaw, ForceLaw forceLaw, PhysicalNorm physicalNorm) {
    const auto identity = [](const auto& state) { return state; };
    return solvePhases(before, contacts, before, contacts, dt, seedFraction, updateBudget,
        initialEvent, evaluate, evaluateStages, evaluateStages, identity, identity,
        jump, eventLaw, forceLaw, physicalNorm, physicalNorm);
}

} // namespace canonical_event
