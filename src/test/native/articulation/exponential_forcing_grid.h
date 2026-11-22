#pragma once

#include "polynomial_exponential.h"

namespace polynomial_exponential {

// Representation knots for one global forcing approximation, not integration
// steps. The velocity block's row norm gives a damping-rate scale in 1/s
// without an eigen iteration or mixing position and velocity units.
inline std::vector<double> forcingGrid(const std::vector<double>& generator,
                                       std::size_t size, double duration) {
    if (size < 3 || size % 2 == 0 || size > generator.size() / size || generator.size() != size * size ||
        !detail::finite(generator) || !(duration > 0 && duration <= 1. / 60)) {
        throw std::invalid_argument("Invalid exponential forcing grid input");
    }
    constexpr std::size_t panelCount = 96;
    const std::size_t count = size / 2;
    double rate = 0;
    for (std::size_t row = count; row < 2 * count; ++row) {
        double magnitude = 0;
        for (std::size_t column = count; column < 2 * count; ++column) {
            magnitude += std::abs(generator[row * size + column]);
        }
        rate = std::max(rate, magnitude);
    }
    if (!std::isfinite(rate)) {
        throw std::invalid_argument("Exponential forcing grid damping norm overflow");
    }
    std::vector<double> times(panelCount + 1, 0);
    times.back() = duration;
    const double first = rate == 0 ? duration / panelCount : std::min(duration / panelCount, .01 / rate);
    if (!(first > 0)) {
        throw std::invalid_argument("Exponential forcing grid first knot underflow");
    }
    const double log_first = std::log(first);
    const double span = std::log(duration) - log_first;
    times[1] = first;
    for (std::size_t knot = 2; knot < panelCount; ++knot) {
        const double fraction = static_cast<double>(knot - 1) / (panelCount - 1);
        times[knot] = std::exp(log_first + fraction * span);
    }
    return times;
}

} // namespace polynomial_exponential
