#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <numeric>
#include <vector>

namespace polynomial_exponential {

// Type-II Anderson mixing uses residual differences to propose the next
// whole-path iterate. The caller still checks the original fixed-point map.
class AndersonHistory {
    using Vector = std::vector<double>;
    static constexpr std::size_t depth = 3;
    struct Entry {
        Vector output;
        Vector residual;
    };
    std::deque<Entry> history;

    static double dot(const Vector& a, const Vector& b) {
        return std::inner_product(a.begin(), a.end(), b.begin(), 0.);
    }

public:
    std::vector<Vector> propose(const std::vector<Vector>& input, const std::vector<Vector>& output) {
        auto& latest = history.emplace_back();
        for (std::size_t node = 0; node < input.size(); ++node) {
            latest.output.insert(latest.output.end(), output[node].begin(), output[node].end());
            for (std::size_t axis = 0; axis < input[node].size(); ++axis) {
                latest.residual.push_back(output[node][axis] - input[node][axis]);
            }
        }
        if (history.size() > depth + 1) {
            history.pop_front();
        }
        const std::size_t columns = history.size() - 1;
        if (columns == 0) {
            return {};
        }

        // QR on the differences, rather than normal equations which square
        // their condition number. Reject degenerate histories conservatively.
        std::array<Vector, depth> basis;
        std::array<std::array<double, depth>, depth> upper{};
        std::array<double, depth> projection{};
        double scale = 0;
        for (std::size_t column = 0; column < columns; ++column) {
            auto& direction = basis[column];
            const auto& before = history[column].residual;
            const auto& after = history[column + 1].residual;
            direction.resize(after.size());
            for (std::size_t row = 0; row < direction.size(); ++row) {
                direction[row] = after[row] - before[row];
            }
            scale = std::max(scale, std::sqrt(dot(direction, direction)));
            for (int pass = 0; pass < 2; ++pass) {
                for (std::size_t i = 0; i < column; ++i) {
                    const double coefficient = dot(basis[i], direction);
                    upper[i][column] += coefficient;
                    for (std::size_t row = 0; row < direction.size(); ++row) {
                        direction[row] -= coefficient * basis[i][row];
                    }
                }
            }
            const double norm = std::sqrt(dot(direction, direction));
            if (!std::isfinite(norm) || !(norm > 1e-12 * scale)) {
                return {};
            }
            upper[column][column] = norm;
            for (double& value : direction) {
                value /= norm;
            }
            projection[column] = dot(direction, latest.residual);
        }
        double magnitude = 0;
        for (std::size_t row = columns; row-- > 0;) {
            for (std::size_t column = row + 1; column < columns; ++column) {
                projection[row] -= upper[row][column] * projection[column];
            }
            projection[row] /= upper[row][row];
            magnitude += std::abs(projection[row]);
        }
        if (!(magnitude <= 2)) {
            return {};
        }

        auto candidate = output;
        std::size_t row = 0;
        for (auto& node : candidate) {
            for (double& value : node) {
                for (std::size_t column = 0; column < columns; ++column) {
                    const double difference = history[column + 1].output[row] - history[column].output[row];
                    value -= difference * projection[column];
                }
                if (!std::isfinite(value)) {
                    return {};
                }
                ++row;
            }
        }
        return candidate;
    }
};

} // namespace polynomial_exponential
