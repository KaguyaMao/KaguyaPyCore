#pragma once

#include "hermite_exponential_path.h"
#include "validated_linear_flow.h"

namespace validated_flow {

// The last state component is the constant 1. Absorb its column into
// the forcing before normalizing derivatives by this panel's duration.
inline Panel hermitePanel(const std::vector<double>& generator, const Values& anchor,
                          const std::vector<double>& polynomial, double duration) {
    const auto dimension = anchor.size();
    const auto size = dimension + 1;
    const auto count = dimension / 2;
    if (count == 0 || dimension != 2 * count || generator.size() != size * size ||
        polynomial.empty() || polynomial.size() % count != 0 || !(std::isfinite(duration) && duration > 0)) {
        throw std::invalid_argument("Invalid validated Hermite panel");
    }
    const std::size_t terms = polynomial.size() / count;
    Values matrix(dimension * dimension);
    Values forcing(terms * dimension);
    for (std::size_t row = 0; row < dimension; ++row) {
        for (std::size_t column = 0; column < dimension; ++column) {
            matrix[row * dimension + column] = Interval(generator[row * size + column]) * duration;
        }
        forcing[row] = Interval(generator[row * size + dimension]) * duration;
    }
    for (std::size_t degree = 0; degree < terms; ++degree) {
        for (std::size_t component = 0; component < count; ++component) {
            auto& value = forcing[degree * dimension + count + component];
            value = value + Interval(polynomial[degree * count + component]) * duration;
        }
    }
    return Panel(matrix, anchor, forcing);
}

} // namespace validated_flow
