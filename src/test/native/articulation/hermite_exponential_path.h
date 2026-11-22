#pragma once

#include "anderson_history.h"
#include "implicit_planar.h"
#include "polynomial_exponential.h"

#include <functional>
#include <utility>

namespace polynomial_exponential {

using Vector = std::vector<double>;
using Samples = std::vector<Vector>;

struct PathValues {
    Samples nodes;
    Samples coefficients;
};

struct PathSample {
    Vector state;
    Vector rate;
};

struct NonlinearPath {
    PathValues values;
    Vector changes;
    double fixedPointDefect;
};

enum class FixedPointUpdate { Picard, Anderson };

// Three values and slopes determine a quintic acceleration on each panel.
// Each evaluation uses immutable forcing data from the whole trial; panel
// propagation evaluates one linear convolution, with no per-panel solve.
class HermitePath {
    static constexpr std::size_t terms = 6;
    static constexpr std::size_t stencilSize = terms / 2;

    struct Panel {
        std::size_t first;
        double width;
        Vector system;
        Vector endpoint;
    };

    std::size_t stateSize;
    std::size_t count;
    Vector generator;
    Vector initial;
    Vector times;
    std::vector<Panel> panels;

    Vector apply(const Vector& map, const Vector& state, const Vector& coefficients) const {
        const std::size_t columns = stateSize + terms * count;
        Vector result(stateSize, 0);
        for (std::size_t row = 0; row < stateSize; ++row) {
            for (std::size_t column = 0; column < stateSize; ++column) {
                result[row] += map[row * columns + column] * state[column];
            }
            for (std::size_t column = 0; column < coefficients.size(); ++column) {
                result[row] += map[row * columns + stateSize + column] * coefficients[column];
            }
        }
        if (!detail::finite(result)) {
            throw std::runtime_error("Hermite trial evaluated to a nonfinite state");
        }
        return result;
    }

    void validateSamples(const Samples& samples) const {
        if (samples.size() != times.size()) {
            throw std::invalid_argument("Hermite forcing must cover every node of the trial");
        }
        for (const auto& sample : samples) {
            if (sample.size() != count || !detail::finite(sample)) {
                throw std::invalid_argument("Invalid Hermite force or slope sample");
            }
        }
    }

public:
    HermitePath(Vector generator, Vector initial, Vector times)
        : stateSize(initial.size()), count(stateSize / 2), generator(std::move(generator)),
          initial(std::move(initial)), times(std::move(times)) {
        if (stateSize < 3 || stateSize % 2 == 0 || !detail::finite(this->initial) ||
            this->times.size() < stencilSize || !detail::finite(this->times) || this->times.front() != 0) {
            throw std::invalid_argument("Invalid Hermite trajectory dimensions or time origin");
        }
        for (std::size_t panel = 0; panel + 1 < this->times.size(); ++panel) {
            const double width = this->times[panel + 1] - this->times[panel];
            if (!(width > 0)) {
                throw std::invalid_argument("Hermite times must be strictly increasing");
            }
            // Use the next point when available, the preceding point at the end.
            const std::size_t first = std::min(panel, this->times.size() - stencilSize);
            Vector system(terms * terms, 0);
            for (std::size_t node = 0; node < stencilSize; ++node) {
                const double fraction = (this->times[first + node] - this->times[panel]) / width;
                system[node * terms] = 1;
                for (std::size_t degree = 1; degree < terms; ++degree) {
                    const double previous = system[node * terms + degree - 1];
                    system[node * terms + degree] = fraction * previous;
                    system[(node + stencilSize) * terms + degree] = degree * previous;
                }
            }
            panels.push_back({first, width, std::move(system),
                transition(this->generator, stateSize, width, 1, terms)});
        }
    }

    PathValues evaluate(const Samples& defects, const Samples& slopes) const {
        validateSamples(defects);
        validateSamples(slopes);
        PathValues trial;
        trial.nodes.reserve(times.size());
        trial.coefficients.reserve(panels.size());
        trial.nodes.push_back(initial);
        for (const auto& panel : panels) {
            auto& coefficients = trial.coefficients.emplace_back(terms * count, 0);
            for (std::size_t component = 0; component < count; ++component) {
                Vector rhs(terms, 0);
                for (std::size_t node = 0; node < stencilSize; ++node) {
                    rhs[node] = defects[panel.first + node][component];
                    rhs[node + stencilSize] = panel.width * slopes[panel.first + node][component];
                }
                const auto componentCoefficients = implicit_planar::linear(panel.system, std::move(rhs));
                for (std::size_t degree = 0; degree < terms; ++degree) {
                    coefficients[degree * count + component] = componentCoefficients[degree];
                }
            }
            trial.nodes.push_back(apply(panel.endpoint, trial.nodes.back(), coefficients));
        }
        return trial;
    }

    template<class Field>
    NonlinearPath solve(const Field& field, int budget, FixedPointUpdate method = FixedPointUpdate::Picard) const {
        return solveAtNodes([&](std::size_t, const Vector& state) { return field.valueAndSlope(state); },
                            budget, method);
    }

    template<class Evaluate>
    NonlinearPath solveAtNodes(Evaluate evaluateNode, int budget,
                               FixedPointUpdate method = FixedPointUpdate::Picard,
                               std::function<Samples(const Samples&, const Samples&)> correction = {}) const {
        if (budget < 1 || budget > 20) {
            throw std::invalid_argument("Hermite trial requires a remaining update budget in [1,20]");
        }
        constexpr double tolerance = 1e-12;
        Samples defects(times.size(), Vector(count));
        Samples slopes = defects;
        auto trial = evaluate(defects, slopes);
        const auto update = [&](const Samples& nodes) {
            for (std::size_t node = 0; node < times.size(); ++node) {
                auto [defect, slope] = evaluateNode(node, nodes[node]);
                defects[node] = std::move(defect);
                slopes[node] = std::move(slope);
            }
            return evaluate(defects, slopes);
        };
        const auto distance = [&](const Samples& before, const Samples& after) {
            double maximum = 0;
            for (std::size_t node = 0; node < times.size(); ++node) {
                for (std::size_t component = 0; component < stateSize; ++component) {
                    maximum = std::max(maximum,
                        std::abs(after[node][component] - before[node][component]));
                }
            }
            return maximum;
        };
        Vector changes;
        AndersonHistory history;
        Samples mixed;
        for (int iteration = 0; iteration < budget; ++iteration) {
            const auto& input = mixed.empty() ? trial.nodes : mixed;
            auto next = update(input);
            changes.push_back(distance(input, next.nodes));
            if (changes.back() <= tolerance || iteration + 1 == budget) {
                trial = std::move(next);
                break;
            }
            if (correction) {
                mixed = correction(input, next.nodes);
            } else if (method == FixedPointUpdate::Anderson) {
                mixed = history.propose(input, next.nodes);
            }
            trial = std::move(next);
        }
        // Evaluate the remaining defect without advancing the accepted iterate.
        const double fixedPointDefect = distance(trial.nodes, update(trial.nodes).nodes);
        return {std::move(trial), std::move(changes), fixedPointDefect};
    }

    PathSample sample(const PathValues& trial, double time) const {
        if (!(time >= 0 && time <= times.back()) || trial.nodes.size() != times.size() ||
            trial.coefficients.size() != panels.size()) {
            throw std::invalid_argument("Invalid Hermite path sample");
        }
        const auto after = std::upper_bound(times.begin(), times.end(), time);
        const std::size_t index = std::min(static_cast<std::size_t>(after - times.begin() - 1), panels.size() - 1);
        const auto& panel = panels[index];
        const double fraction = (time - times[index]) / panel.width;
        const auto& coefficients = trial.coefficients[index];
        if (trial.nodes[index].size() != stateSize || coefficients.size() != terms * count) {
            throw std::invalid_argument("Invalid Hermite path state or polynomial size");
        }
        PathSample result{apply(transition(generator, stateSize, panel.width, fraction, terms),
                               trial.nodes[index], coefficients), Vector(stateSize, 0)};
        for (std::size_t row = 0; row < stateSize; ++row) {
            for (std::size_t column = 0; column < stateSize; ++column) {
                result.rate[row] += generator[row * stateSize + column] * result.state[column];
            }
        }
        for (std::size_t component = 0; component < count; ++component) {
            double forcing = coefficients[(terms - 1) * count + component];
            for (std::size_t degree = terms - 1; degree != 0; --degree) {
                forcing = forcing * fraction + coefficients[(degree - 1) * count + component];
            }
            result.rate[count + component] += forcing;
        }
        if (!detail::finite(result.rate)) {
            throw std::runtime_error("Hermite trial evaluated to a nonfinite rate");
        }
        return result;
    }
};

} // namespace polynomial_exponential
