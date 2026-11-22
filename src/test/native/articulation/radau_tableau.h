// Standard three-stage fifth-order Radau IIA. Stiff accuracy carries algebraic
// stage constraints to the accepted endpoint; algebraic stability is dissipative.
// This does not promise exact quadratic angular momentum or conservative energy.
#pragma once

#include <array>
#include <cmath>

namespace director_planar {

struct RadauTableau {
    static constexpr int stages = 3;
    std::array<double, stages> nodes;
    std::array<double, stages> weights;
    std::array<std::array<double, stages>, stages> coefficients;

    RadauTableau() {
        const double root = std::sqrt(6.);
        nodes = {(4 - root) / 10, (4 + root) / 10, 1};
        weights = {(16 - root) / 36, (16 + root) / 36, 1. / 9};
        coefficients = {{{(88 - 7 * root) / 360, (296 - 169 * root) / 1800, (-2 + 3 * root) / 225},
                         {(296 + 169 * root) / 1800, (88 + 7 * root) / 360, (-2 - 3 * root) / 225},
                         {weights[0], weights[1], weights[2]}}};
    }
};

} // namespace director_planar
