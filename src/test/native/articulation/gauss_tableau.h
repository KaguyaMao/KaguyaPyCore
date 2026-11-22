// Gauss collocation on one physical interval. All stages are solved together.
#pragma once

#include <array>
#include <cmath>
#include <stdexcept>

namespace director_planar {

struct GaussTableau {
    static constexpr int stages = 8;
    std::array<double, stages> nodes{};
    std::array<double, stages> weights{};
    std::array<std::array<double, stages>, stages> coefficients{};

    GaussTableau() {
        // Positive Gauss weights and the collocation identity retain quadratic
        // invariants. Eight stages give <=2/3 amplification at the independently
        // derived h*lambda=-319 capture mode; this is not an L-stability claim.
        for (int index = 0; index < stages; ++index) {
            double root = std::cos(3.14159265358979323846 * (index + .75) / (stages + .5));
            double derivative = 0;
            for (int iteration = 0; iteration < 20; ++iteration) {
                double previous = 1;
                double current = root;
                for (int degree = 2; degree <= stages; ++degree) {
                    const double next =
                        ((2 * degree - 1) * root * current - (degree - 1) * previous) / degree;
                    previous = current;
                    current = next;
                }
                derivative = stages * (root * current - previous) / (root * root - 1);
                const double update = current / derivative;
                root -= update;
                if (std::abs(update) <= 1e-16) {
                    break;
                }
            }
            nodes[index] = .5 * (1 + root);
            weights[index] = 1 / ((1 - root * root) * derivative * derivative);
        }
        // Integrate each degree-seven Lagrange basis using Gauss quadrature on
        // [0,c_i]. Avoid ill-conditioned monomial coefficient reconstruction.
        for (int row = 0; row < stages; ++row) {
            for (int column = 0; column < stages; ++column) {
                double integral = 0;
                for (int sample = 0; sample < stages; ++sample) {
                    const double time = nodes[row] * nodes[sample];
                    double basis = 1;
                    for (int other = 0; other < stages; ++other) {
                        if (other != column) {
                            basis *= (time - nodes[other]) / (nodes[column] - nodes[other]);
                        }
                    }
                    integral += weights[sample] * basis;
                }
                coefficients[row][column] = nodes[row] * integral;
            }
        }
        double defect = 0;
        double sum = 0;
        for (int row = 0; row < stages; ++row) {
            sum += weights[row];
            if (!(weights[row] > 0)) {
                throw std::runtime_error("Gauss weights must be positive");
            }
            for (int column = 0; column < stages; ++column) {
                const double error = weights[row] * coefficients[row][column] +
                                     weights[column] * coefficients[column][row] -
                                     weights[row] * weights[column];
                defect = std::max(defect, std::abs(error));
            }
        }
        if (defect > 1e-14 || std::abs(sum - 1) > 1e-14) {
            throw std::runtime_error("Gauss coefficient identity failed");
        }
    }
};

} // namespace director_planar
