#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

namespace polynomial_exponential {

namespace detail {

struct Matrix {
    std::size_t rows;
    std::size_t columns;
    std::vector<double> values;

    Matrix(std::size_t rows, std::size_t columns)
        : rows(rows), columns(columns), values(rows * columns, 0) {}

    double& operator()(std::size_t row, std::size_t column) {
        return values[row * columns + column];
    }

    double operator()(std::size_t row, std::size_t column) const {
        return values[row * columns + column];
    }
};

inline Matrix multiply(const Matrix& left, const Matrix& right) {
    Matrix result(left.rows, right.columns);
    for (std::size_t row = 0; row < left.rows; ++row) {
        for (std::size_t inner = 0; inner < left.columns; ++inner) {
            const double coefficient = left(row, inner);
            for (std::size_t column = 0; column < right.columns; ++column) {
                result(row, column) += coefficient * right(inner, column);
            }
        }
    }
    return result;
}

inline void addScaled(Matrix& accumulator, const Matrix& value, double scale) {
    for (std::size_t index = 0; index < accumulator.values.size(); ++index) {
        accumulator.values[index] += scale * value.values[index];
    }
}

inline bool finite(const std::vector<double>& values) {
    return std::all_of(values.begin(), values.end(), [](double value) {
        return std::isfinite(value);
    });
}

// Balance the two off-diagonal q/u blocks by changing only the units of q.
// Power-of-two scales avoid adding rounding when the values are in range.
inline int positionExponent(const std::vector<double>& generator, std::size_t size) {
    const std::size_t count = (size - 1) / 2;
    double upper = 0;
    double lower = 0;
    for (std::size_t row = 0; row < count; ++row) {
        for (std::size_t column = 0; column < count; ++column) {
            upper = std::max(upper, std::abs(generator[row * size + count + column]));
            lower = std::max(lower, std::abs(generator[(count + row) * size + column]));
        }
    }
    if (upper == 0 || lower == 0) {
        return 0;
    }
    return std::clamp((std::ilogb(lower) - std::ilogb(upper)) / 2, -256, 256);
}

} // namespace detail

// For x=(q,u,1), evaluate x'=A*x+B*p(s), where B injects the polynomial
// acceleration into u and s=t/width. Return the row-major map from
// [initial x, p_0, ..., p_{terms-1}] to x(fraction*width).
inline std::vector<double> transition(const std::vector<double>& generator,
                                      std::size_t size, double width, double fraction,
                                      std::size_t terms) {
    using detail::Matrix;
    const auto maximum = (std::numeric_limits<std::size_t>::max)();
    if (size < 3 || size % 2 != 1 || size > maximum / size ||
        generator.size() != size * size || terms == 0 ||
        !std::isfinite(width) || width <= 0 || !(fraction >= 0 && fraction <= 1) ||
        !detail::finite(generator)) {
        throw std::invalid_argument("Invalid polynomial exponential input");
    }
    const std::size_t count = (size - 1) / 2;
    if (terms > (maximum / size - size) / count) {
        throw std::invalid_argument("Polynomial exponential dimensions overflow");
    }
    Matrix physical(size, size);
    Matrix injection(size, count);
    const double elapsed = width * fraction;
    const int positionExponent = detail::positionExponent(generator, size);
    const auto exponentAt = [count, positionExponent](std::size_t index) {
        return index < count ? positionExponent : 0;
    };
    double norm = fraction * (terms - 1);
    for (std::size_t row = 0; row < size; ++row) {
        double rowNorm = 0;
        for (std::size_t column = 0; column < size; ++column) {
            physical(row, column) = std::ldexp(elapsed * generator[row * size + column],
                                               exponentAt(row) - exponentAt(column));
            rowNorm += std::abs(physical(row, column));
        }
        if (row >= count && row < 2 * count) {
            injection(row, row - count) = elapsed;
            rowNorm += elapsed;
        }
        norm = std::max(norm, rowNorm);
    }
    if (!std::isfinite(norm)) {
        throw std::overflow_error("Polynomial exponential generator norm overflow");
    }
    int exponent = 0;
    const double mantissa = std::frexp(norm, &exponent);
    const int squarings = std::max(0, exponent - (mantissa == .5 ? 1 : 0));
    for (double& value : physical.values) {
        value = std::ldexp(value, -squarings);
    }
    for (double& value : injection.values) {
        value = std::ldexp(value, -squarings);
    }
    double span = std::ldexp(fraction, -squarings);

    Matrix flow(size, size);
    for (std::size_t index = 0; index < size; ++index) {
        flow(index, index) = 1;
    }
    Matrix flowTerm = flow;
    std::vector<Matrix> weights(terms, Matrix(size, count));
    auto weightTerms = weights;
    // Taylor series for the top block row of the augmented exponential.
    // At scaled norm <=1, the omitted tail is bounded by sum_{k>=25} 1/k!.
    for (int order = 1; order <= 24; ++order) {
        for (std::size_t degree = terms - 1; degree != 0; --degree) {
            Matrix& current = weightTerms[degree];
            const Matrix& previous = weightTerms[degree - 1];
            const double scale = degree * span;
            for (std::size_t index = 0; index < current.values.size(); ++index) {
                current.values[index] = scale * previous.values[index] / order;
            }
        }
        weightTerms[0] = multiply(flowTerm, injection);
        for (double& value : weightTerms[0].values) {
            value /= order;
        }
        flowTerm = multiply(flowTerm, physical);
        for (double& value : flowTerm.values) {
            value /= order;
        }
        detail::addScaled(flow, flowTerm, 1);
        for (std::size_t degree = 0; degree < terms; ++degree) {
            detail::addScaled(weights[degree], weightTerms[degree], 1);
        }
    }

    for (int iteration = 0; iteration < squarings; ++iteration) {
        auto doubled = weights;
        for (std::size_t degree = 0; degree < terms; ++degree) {
            doubled[degree] = multiply(flow, weights[degree]);
            // The lower block shifts the polynomial jet by span. Add the
            // binomial terms from its exact triangular exponential.
            double choose = 1;
            for (std::size_t previous = 0; previous <= degree; ++previous) {
                const double scale = choose * std::pow(span, degree - previous);
                detail::addScaled(doubled[degree], weights[previous], scale);
                choose *= static_cast<double>(degree - previous) / (previous + 1);
            }
        }
        flow = multiply(flow, flow);
        weights.swap(doubled);
        span *= 2;
    }

    Matrix result(size, size + terms * count);
    for (std::size_t row = 0; row < size; ++row) {
        for (std::size_t column = 0; column < size; ++column) {
            result(row, column) = std::ldexp(flow(row, column), exponentAt(column) - exponentAt(row));
        }
        for (std::size_t degree = 0; degree < terms; ++degree) {
            for (std::size_t column = 0; column < count; ++column) {
                result(row, size + degree * count + column) =
                    std::ldexp(weights[degree](row, column), -exponentAt(row));
            }
        }
    }
    if (!detail::finite(result.values)) {
        throw std::overflow_error("Polynomial exponential transition is nonfinite");
    }
    return result.values;
}

} // namespace polynomial_exponential
