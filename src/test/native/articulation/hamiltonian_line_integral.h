// Degree-eight Hamiltonian line-integral projection, evaluated with positive
// 32-point Gauss quadrature. No state or solved velocity is projected after a
// step: this projection is part of the coupled equations defining the trial.
// Non-polynomial energies still require an independent quadrature/work audit.
#pragma once

#include "gauss_tableau.h"

#include <vector>

namespace hamiltonian_line_integral {

class Projection {
    static constexpr int fundamental = director_planar::GaussTableau::stages;
    static constexpr int quadrature = 32;
    std::array<double, quadrature> nodes{};
    std::array<double, quadrature> weights{};
    std::array<std::array<double, fundamental + 1>, quadrature> interpolation{};
    std::array<std::array<double, quadrature>, fundamental> projection{};

    static std::array<double, fundamental> legendre(double time) {
        std::array<double, fundamental> result{};
        const double x = 2 * time - 1;
        double previous = 1;
        double current = x;
        result[0] = 1;
        result[1] = std::sqrt(3.) * x;
        for (int degree = 2; degree < fundamental; ++degree) {
            const double next = ((2 * degree - 1) * x * current - (degree - 1) * previous) / degree;
            result[degree] = std::sqrt(2 * degree + 1.) * next;
            previous = current;
            current = next;
        }
        return result;
    }

public:
    Projection() {
        const director_planar::GaussTableau table;
        for (int sample = 0; sample < quadrature; ++sample) {
            double root = std::cos(3.14159265358979323846 * (sample + .75) / (quadrature + .5));
            double derivative = 0;
            for (int iteration = 0; iteration < 20; ++iteration) {
                double previous = 1;
                double current = root;
                for (int degree = 2; degree <= quadrature; ++degree) {
                    const double next = ((2 * degree - 1) * root * current - (degree - 1) * previous) / degree;
                    previous = current;
                    current = next;
                }
                derivative = quadrature * (root * current - previous) / (root * root - 1);
                const double update = current / derivative;
                root -= update;
                if (std::abs(update) <= 1e-16) {
                    break;
                }
            }
            nodes[sample] = .5 * (1 + root);
            weights[sample] = 1 / ((1 - root * root) * derivative * derivative);
            const auto sampleBasis = legendre(nodes[sample]);
            for (int stage = 0; stage < fundamental; ++stage) {
                const auto stageBasis = legendre(table.nodes[stage]);
                for (int degree = 0; degree < fundamental; ++degree) {
                    projection[stage][sample] += weights[sample] * stageBasis[degree] * sampleBasis[degree];
                }
            }
            // The trajectory is the unique degree-eight polynomial through its
            // initial value and eight fundamental states. Silent nodes have no
            // independent unknowns and never advance physical time.
            for (int node = 0; node <= fundamental; ++node) {
                const double position = node == 0 ? 0 : table.nodes[node - 1];
                double value = 1;
                for (int other = 0; other <= fundamental; ++other) {
                    if (other == node) {
                        continue;
                    }
                    const double otherPosition = other == 0 ? 0 : table.nodes[other - 1];
                    value *= (nodes[sample] - otherPosition) / (position - otherPosition);
                }
                interpolation[sample][node] = value;
            }
        }
    }

    template <class Gradient>
    auto gradients(const std::vector<double>& before,
                   const std::array<std::vector<double>, fundamental>& states,
                   Gradient gradient) const {
        std::array<std::vector<double>, fundamental> result;
        for (auto& value : result) {
            value.resize(before.size(), 0);
        }
        for (int sample = 0; sample < quadrature; ++sample) {
            auto state = before;
            for (size_t component = 0; component < before.size(); ++component) {
                // Use increments so a constant state is reproduced exactly.
                for (int stage = 0; stage < fundamental; ++stage) {
                    state[component] += interpolation[sample][stage + 1] *
                                         (states[stage][component] - before[component]);
                }
            }
            const auto value = gradient(state);
            for (int stage = 0; stage < fundamental; ++stage) {
                for (size_t component = 0; component < before.size(); ++component) {
                    result[stage][component] += projection[stage][sample] * value[component];
                }
            }
        }
        return result;
    }
};

} // namespace hamiltonian_line_integral
