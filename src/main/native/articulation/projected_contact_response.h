#pragma once

#include "dense_linear_solve.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace articulation_cone {

// Cache the Schur complement of the free scalar rows in a single contact solve.
// Their Jacobian is the original response until a scalar bound changes activity.
class ProjectedContactResponse {
public:
    ProjectedContactResponse(const std::vector<double>& matrix, std::size_t dimension)
        : original(matrix), count(dimension) {}

    bool prepare(const std::vector<std::size_t>& currentFreeRows, const std::vector<double>& speed) {
        if (currentFreeRows.empty() || currentFreeRows.size() == count) {
            return false;
        }
        if (freeRows != currentFreeRows && !rebuild(currentFreeRows)) {
            return false;
        }

        std::vector<double> rhs(freeRows.size());
        for (std::size_t row = 0; row < freeRows.size(); ++row) {
            rhs[row] = -speed[freeRows[row]];
        }
        return factors.solve(std::move(rhs), particular);
    }

    std::size_t dimension() const {
        return retainedRows.size();
    }

    std::size_t originalRow(std::size_t row) const {
        return retainedRows[row];
    }

    std::size_t index(std::size_t row) const {
        return retainedIndices[row];
    }

    // The final column carries the speed shift from the particular solution of
    // the free rows. Apply the same projection derivative to it as to the
    // other response columns and add the result to the retained defect.
    std::vector<double> augmentedResponse() const {
        const std::size_t width = dimension();
        std::vector<double> result(width * (width + 1));
        for (std::size_t row = 0; row < width; ++row) {
            auto* destination = result.data() + row * (width + 1);
            const auto* coefficients = original.data() + retainedRows[row] * count;
            std::copy_n(effective.data() + row * width, width, destination);
            for (std::size_t column = 0; column < freeRows.size(); ++column) {
                destination[width] += coefficients[freeRows[column]] * particular[column];
            }
        }
        return result;
    }

    bool recover(std::vector<double>& correction, const std::vector<double>& speed) const {
        const std::size_t width = dimension();
        std::vector<double> rhs(freeRows.size());
        for (std::size_t row = 0; row < freeRows.size(); ++row) {
            const std::size_t originalRow = freeRows[row];
            const auto* coefficients = original.data() + originalRow * count;
            double target = -speed[originalRow];
            for (std::size_t column = 0; column < width; ++column) {
                target -= coefficients[retainedRows[column]] * correction[column];
            }
            rhs[row] = target;
        }
        // Use the original equation targets to recover the eliminated correction.
        // Combining cached transfer columns here can magnify cancellation.
        std::vector<double> freeCorrection;
        if (!factors.solve(std::move(rhs), freeCorrection)) {
            return false;
        }
        std::vector<double> fullCorrection(count);
        for (std::size_t row = 0; row < width; ++row) {
            fullCorrection[retainedRows[row]] = correction[row];
        }
        for (std::size_t row = 0; row < freeRows.size(); ++row) {
            fullCorrection[freeRows[row]] = freeCorrection[row];
        }
        if (!std::all_of(fullCorrection.begin(), fullCorrection.end(), [](double value) {
                return std::isfinite(value);
            })) {
            return false;
        }
        correction.swap(fullCorrection);
        return true;
    }

private:
    bool rebuild(const std::vector<std::size_t>& currentFreeRows) {
        freeRows.clear();
        retainedRows.clear();
        retainedIndices.assign(count, count);
        auto nextFree = currentFreeRows.begin();
        for (std::size_t row = 0; row < count; ++row) {
            if (nextFree != currentFreeRows.end() && *nextFree == row) {
                ++nextFree;
            } else {
                retainedIndices[row] = retainedRows.size();
                retainedRows.push_back(row);
            }
        }
        const std::size_t free = currentFreeRows.size();
        const std::size_t retained = retainedRows.size();
        std::vector<double> freeBlock(free * free);
        std::vector<double> transfer(free * retained);
        for (std::size_t row = 0; row < free; ++row) {
            const auto* coefficients = original.data() + currentFreeRows[row] * count;
            for (std::size_t column = 0; column < free; ++column) {
                freeBlock[row * free + column] = coefficients[currentFreeRows[column]];
            }
            for (std::size_t column = 0; column < retained; ++column) {
                transfer[row * retained + column] = coefficients[retainedRows[column]];
            }
        }
        std::vector<double> zeroSolution;
        if (!articulation::solveDenseLinear(std::move(freeBlock), std::vector<double>(free),
                                            zeroSolution, &factors) ||
                !factors.solveBlock(transfer, retained)) {
            return false;
        }

        // Form W_rr - W_rf inv(W_ff) W_fr with the original row ordering.
        effective.resize(retained * retained);
        for (std::size_t row = 0; row < retained; ++row) {
            const auto* coefficients = original.data() + retainedRows[row] * count;
            auto* response = effective.data() + row * retained;
            for (std::size_t column = 0; column < retained; ++column) {
                response[column] = coefficients[retainedRows[column]];
            }
            for (std::size_t column = 0; column < free; ++column) {
                const double coefficient = coefficients[currentFreeRows[column]];
                if (coefficient == 0) {
                    continue;
                }
                const auto* shift = transfer.data() + column * retained;
                for (std::size_t entry = 0; entry < retained; ++entry) {
                    response[entry] -= coefficient * shift[entry];
                }
            }
        }
        freeRows = currentFreeRows;
        return true;
    }

    const std::vector<double>& original;
    const std::size_t count;
    std::vector<std::size_t> freeRows;
    std::vector<std::size_t> retainedRows;
    std::vector<std::size_t> retainedIndices;
    articulation::DenseLinearFactorization factors;
    std::vector<double> effective;
    std::vector<double> particular;
};

} // namespace articulation_cone
