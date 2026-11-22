#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <vector>

namespace articulation_contact {

// Check the reduced fit against the original equations, each normalized to
// unit Euclidean row norm. Entries omitted from the index are exactly zero.
class StickingFitCheck {
    struct Entry {
        size_t column;
        double coefficient;
    };

    std::vector<size_t> starts;
    std::vector<Entry> coefficients;
    std::vector<double> fitted;
    double particularNorm = 0;
    double roundoff = 0;

    static double norm(const std::vector<double>& vector) {
        return std::sqrt(std::inner_product(vector.begin(), vector.end(), vector.begin(), 0.0));
    }

public:
    bool prepare(const std::vector<std::vector<double>>& equations, const std::vector<double>& targets,
                 const std::vector<double>& particular) {
        const size_t width = particular.size();
        particularNorm = norm(particular);
        if (!std::isfinite(particularNorm)) {
            return false;
        }

        const size_t rowCount = equations.size();
        coefficients.clear();
        // Dot products, projection and residual evaluation each contribute
        // length-dependent rounding error. Scale the checks with that error
        // and with the actual vectors, in normalized impulse units.
        roundoff = 8 * std::numeric_limits<double>::epsilon() * std::max(width, rowCount);
        fitted.resize(rowCount);
        starts.resize(rowCount + 1);
        std::vector<double> stationarity(width);
        std::vector<double> columnMagnitude(width);
        double maxTarget = 0;
        for (size_t row = 0; row < rowCount; ++row) {
            starts[row] = coefficients.size();
            double predicted = 0;
            for (size_t column = 0; column < width; ++column) {
                const double coefficient = equations[row][column];
                if (coefficient == 0) {
                    continue;
                }
                coefficients.push_back({column, coefficient});
                columnMagnitude[column] += std::abs(coefficient);
                predicted += coefficient * particular[column];
            }
            fitted[row] = predicted;
            const double residual = predicted - targets[row];
            if (!std::isfinite(residual)) {
                return false;
            }
            maxTarget = std::max(maxTarget, std::abs(targets[row]));
            for (size_t index = starts[row]; index < coefficients.size(); ++index) {
                const auto& entry = coefficients[index];
                stationarity[entry.column] += entry.coefficient * residual;
            }
        }
        starts[rowCount] = coefficients.size();

        // Normal equations must be stationary in every original column,
        // including directions that the active-set pivots did not select.
        const double limit = roundoff * (particularNorm + maxTarget);
        if (!std::isfinite(limit)) {
            return false;
        }
        for (size_t column = 0; column < width; ++column) {
            if (!(std::abs(stationarity[column]) <= limit * columnMagnitude[column])) {
                return false;
            }
        }
        return true;
    }

    bool acceptsProjection(const std::vector<double>& before, const std::vector<double>& projected) const {
        const double limit = roundoff * (particularNorm + norm(before) + norm(projected));
        if (!std::isfinite(limit)) {
            return false;
        }
        // The displacement is in the selected row span. When the result also
        // meets the full fitted right-hand side, it is the projection onto
        // the affine set of all equations to the working precision.
        for (size_t row = 0; row < fitted.size(); ++row) {
            double residual = -fitted[row];
            for (size_t index = starts[row]; index < starts[row + 1]; ++index) {
                const auto& entry = coefficients[index];
                residual += entry.coefficient * projected[entry.column];
            }
            if (!(std::abs(residual) <= limit)) {
                return false;
            }
        }
        return true;
    }
};

} // namespace articulation_contact
