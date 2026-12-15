#pragma once

#include "cone_candidate.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <utility>
#include <vector>

namespace articulation_cone::interior {

// Tangent impulse as a fraction of the Coulomb capacity when seeding an interior cone.
inline constexpr double centeredTangentShare = 0.6;

using ConeVector = std::array<double, 3>;
using ConeMatrix = std::array<ConeVector, 3>;
using articulation_cone::Disk;

inline ConeVector jordan(const ConeVector& left, const ConeVector& right) {
    return {
        std::inner_product(left.begin(), left.end(), right.begin(), 0.0),
        left[0] * right[1] + right[0] * left[1],
        left[0] * right[2] + right[0] * left[2],
    };
}

inline ConeVector solveJordan(const ConeVector& positive, const ConeVector& target) {
    const double radius = std::hypot(positive[1], positive[2]);
    const double determinant = (positive[0] - radius) * (positive[0] + radius);
    const double axial = (positive[0] * target[0] - positive[1] * target[1]
                         - positive[2] * target[2]) / determinant;
    return {
        axial,
        (target[1] - positive[1] * axial) / positive[0],
        (target[2] - positive[2] * axial) / positive[0],
    };
}

inline double median(std::vector<double> values) {
    const auto midpoint = values.begin() + values.size() / 2;
    std::nth_element(values.begin(), midpoint, values.end());
    if (values.size() % 2 == 1) {
        return *midpoint;
    }
    return 0.5 * (*midpoint + *std::max_element(values.begin(), midpoint));
}

struct Contact {
    std::array<std::size_t, 3> row;
    ConeVector scale;
};

struct Bound {
    std::size_t row;
    double limit;
    double sign;
};

struct Iterate {
    std::vector<double> impulse;
    std::vector<double> scalarSlack;
    std::vector<double> scalarDual;
    std::vector<ConeVector> coneSlack;
    std::vector<ConeVector> coneDual;
};

// Compare the local cross term with this contact's current complementarity defect.
inline bool dominatesComplementarity(const Iterate& state, const Iterate& affine, std::size_t contact) {
    const auto cross = jordan(affine.coneSlack[contact], affine.coneDual[contact]);
    const auto current = jordan(state.coneSlack[contact], state.coneDual[contact]);
    return std::hypot(cross[0], cross[1], cross[2]) >
           std::hypot(current[0], current[1], current[2]);
}

struct Linearization {
    std::vector<double> coefficients;
    std::vector<double> defect;
    std::vector<double> rowScale;
    std::vector<ConeMatrix> coneRatio;
};

struct Solve {
    const std::vector<double>& matrix;
    const std::vector<double>& target;
    const std::vector<double>& lower;
    const std::vector<double>& upper;
    const std::vector<Disk>& disks;
    const std::size_t count = target.size();
    std::vector<Contact> contacts;
    std::vector<Bound> bounds;

    std::vector<double> speeds(const std::vector<double>& impulse) const {
        std::vector<double> values(count);
        for (std::size_t row = 0; row < count; ++row) {
            const auto first = matrix.begin() + row * count;
            values[row] = std::inner_product(first, first + count, impulse.begin(), -target[row]);
        }
        return values;
    }

    bool initialize(const std::vector<double>& predictor, Iterate& iterate) {
        std::vector<bool> normal(count, false);
        std::vector<bool> tangent(count, false);
        std::vector<double> loads;
        for (const Disk& disk : disks) {
            if (!(disk.friction > 0 && std::isfinite(disk.friction)) || lower[disk.normal] != 0) {
                return false;
            }
            normal[disk.normal] = true;
            tangent[disk.first] = true;
            tangent[disk.second] = true;
            contacts.push_back({{disk.normal, disk.first, disk.second}, {disk.friction, 1, 1}});
            if (predictor[disk.normal] > 0) {
                loads.push_back(disk.friction * predictor[disk.normal]);
            }
        }
        if (!disks.empty() && loads.empty()) {
            return false;
        }
        const auto predictionSpeed = speeds(predictor);
        std::vector<double> speedsForScale;
        if (disks.empty()) {
            // The diagonal maps a scalar impulse to speed. Use the
            // finite, nonzero projected corrections to set the barrier scale.
            for (std::size_t row = 0; row < count; ++row) {
                const double response = matrix[row * count + row];
                if (!(response > 0) || !(lower[row] < upper[row])) {
                    return false;
                }
                const double initial = std::clamp(predictor[row], lower[row], upper[row]);
                const double correction = std::clamp(initial - predictionSpeed[row] / response,
                                                     lower[row], upper[row]) - initial;
                if (correction != 0 && std::isfinite(correction)) {
                    loads.push_back(std::abs(correction));
                    speedsForScale.push_back(std::abs(predictionSpeed[row]));
                }
            }
        } else {
            for (const auto& contact : contacts) {
                speedsForScale.push_back(std::hypot(predictionSpeed[contact.row[1]],
                                                    predictionSpeed[contact.row[2]]));
            }
        }
        if (loads.empty()) {
            return false;
        }
        const double margin = 0.5 * median(std::move(loads));  // impulse, N*s
        const double workScale = margin * median(std::move(speedsForScale));  // impulse times speed, J
        if (!(margin > 0 && workScale > 0 && std::isfinite(workScale))) {
            return false;
        }

        iterate.impulse = predictor;
        const double unbounded = std::numeric_limits<double>::max();
        // A doubly bounded row whose interval cannot hold the barrier margin on both sides (2 * margin >= interval)
        // starts at a quarter of its interval instead (isolated candidate, Cage 0308 / Codex 0309; 207 rows/2 disks:
        // margin 1.48e4 N*s from an 8.4e4 N*s impact against rows capped at 6.67e3 N*s per step, whose start then
        // left the opposite bound). Frictionless systems keep their quarter-interval rule for every doubly bounded row.
        const auto marginFor = [&](std::size_t row) {
            if (lower[row] > -unbounded && upper[row] < unbounded) {
                const double interval = upper[row] - lower[row];
                if (disks.empty() || !(2 * margin < interval)) {
                    return std::min(margin, 0.25 * interval);
                }
            }
            return margin;
        };
        // Compare the artificial scalar displacement to the warm impulse
        // in diagonal response units (sqrt(J)). The cone margin is based on
        // loaded cones and may be excessive when copied to many scalar rows.
        std::size_t scalarCount = 0;
        double artificialMagnitude = 0;
        double predictorMagnitude = 0;
        if (!contacts.empty()) {
            for (std::size_t row = 0; row < count; ++row) {
                const double weight = std::sqrt(std::max(0.0, matrix[row * count + row]));
                predictorMagnitude += weight * std::abs(predictor[row]);
                if (normal[row] || tangent[row]) {
                    continue;
                }
                ++scalarCount;
                const double oldMargin = marginFor(row);
                double value = predictor[row];
                if (lower[row] > -unbounded) {
                    value = std::max(value, lower[row] + oldMargin);
                }
                if (upper[row] < unbounded) {
                    value = std::min(value, upper[row] - oldMargin);
                }
                const double boundedPredictor = std::clamp(predictor[row], lower[row], upper[row]);
                artificialMagnitude += weight * std::abs(value - boundedPredictor);
            }
        }
        const bool distributeScalarMargin = scalarCount > 0 && artificialMagnitude > predictorMagnitude;
        const auto scalarMarginFor = [&](std::size_t row) {
            if (!distributeScalarMargin || normal[row]) {
                return marginFor(row);
            }
            const double impulseShare = margin / scalarCount;
            const double speed = std::max(workScale / margin, std::abs(predictionSpeed[row]));
            return std::min({impulseShare, workScale / speed, 0.25 * (upper[row] - lower[row])});
        };
        for (std::size_t row = 0; row < count; ++row) {
            if (tangent[row]) {
                continue;
            }
            if (!normal[row] && lower[row] > -unbounded) {
                bounds.push_back({row, lower[row], 1});
                iterate.impulse[row] = std::max(iterate.impulse[row], lower[row] + scalarMarginFor(row));
            }
        }
        for (std::size_t row = 0; row < count; ++row) {
            if (!tangent[row] && upper[row] < unbounded) {
                bounds.push_back({row, upper[row], -1});
                iterate.impulse[row] = std::min(iterate.impulse[row], upper[row] - scalarMarginFor(row));
            }
        }
        // The starting iterate is private and strictly inside each cone.
        // The original bounds and Coulomb validator govern the returned impulse.
        for (const auto& contact : contacts) {
            const auto [n, a, b] = contact.row;
            const double friction = contact.scale[0];
            iterate.impulse[n] = std::max(iterate.impulse[n], margin / friction);
            const double capacity = friction * iterate.impulse[n];
            const double magnitude = std::hypot(iterate.impulse[a], iterate.impulse[b]);
            if (magnitude > centeredTangentShare * capacity) {
                const double scale = centeredTangentShare * capacity / magnitude;
                iterate.impulse[a] *= scale;
                iterate.impulse[b] *= scale;
            }
            iterate.coneSlack.push_back({capacity, iterate.impulse[a], iterate.impulse[b]});
        }
        const auto speed = speeds(iterate.impulse);
        for (const auto& bound : bounds) {
            const double slack = bound.sign * (iterate.impulse[bound.row] - bound.limit);
            if (!(slack > 0 && std::isfinite(slack))) {
                return false;
            }
            double normalSpeed = speed[bound.row];
            for (const auto& contact : contacts) {
                if (contact.row[0] == bound.row) {
                    normalSpeed += contact.scale[0] * std::hypot(speed[contact.row[1]], speed[contact.row[2]]);
                }
            }
            double dual = workScale / slack;
            if (slack <= margin) {
                dual = std::max(dual, bound.sign * normalSpeed);
            }
            iterate.scalarSlack.push_back(slack);
            iterate.scalarDual.push_back(dual);
        }
        for (std::size_t index = 0; index < contacts.size(); ++index) {
            const auto [n, a, b] = contacts[index].row;
            const double slip = std::hypot(speed[a], speed[b]);
            const double dual = std::max(slip + workScale / iterate.coneSlack[index][0],
                                         speed[n] / contacts[index].scale[0] + slip);
            iterate.coneDual.push_back({dual, speed[a], speed[b]});
        }
        return true;
    }

    void differentiate(const Iterate& state, const std::vector<double>& priorSpeeds,
                       const std::vector<bool>& diskRows, std::vector<double>& scalarOffDiagonalScales,
                       Linearization& system) const {
        system.coefficients = matrix;
        if (priorSpeeds.empty()) {
            system.defect = speeds(state.impulse);
        } else {
            system.defect = priorSpeeds;
        }
        system.rowScale.resize(count);
        system.coneRatio.clear();
        system.coneRatio.reserve(contacts.size());
        for (std::size_t index = 0; index < contacts.size(); ++index) {
            const auto& contact = contacts[index];
            const auto [n, a, b] = contact.row;
            const double friction = contact.scale[0];
            const double slip = std::hypot(system.defect[a], system.defect[b]);
            if (slip > 0) {
                const double dx = system.defect[a] / slip;
                const double dy = system.defect[b] / slip;
                for (std::size_t column = 0; column < count; ++column) {
                    system.coefficients[n * count + column] +=
                        friction * (dx * matrix[a * count + column] + dy * matrix[b * count + column]);
                }
            }
            system.defect[n] += friction * slip;
            ConeMatrix ratio;
            for (std::size_t column = 0; column < 3; ++column) {
                ConeVector axis{};
                axis[column] = 1;
                const auto solved = solveJordan(state.coneSlack[index], jordan(state.coneDual[index], axis));
                for (std::size_t row = 0; row < 3; ++row) {
                    ratio[row][column] = solved[row];
                    system.coefficients[contact.row[row] * count + contact.row[column]] +=
                        contact.scale[row] * solved[row] * contact.scale[column];
                }
            }
            system.coneRatio.push_back(ratio);
            for (std::size_t row = 0; row < 3; ++row) {
                system.defect[contact.row[row]] -= contact.scale[row] * state.coneDual[index][row];
            }
        }
        for (std::size_t index = 0; index < bounds.size(); ++index) {
            const auto& bound = bounds[index];
            system.defect[bound.row] -= bound.sign * state.scalarDual[index];
            system.coefficients[bound.row * count + bound.row] += state.scalarDual[index] / state.scalarSlack[index];
        }
        const bool firstLinearization = scalarOffDiagonalScales.empty();
        if (firstLinearization) {
            scalarOffDiagonalScales.resize(count);
        }
        const auto accumulateMagnitude = [](double largest, double value) {
            return std::max(largest, std::abs(value));
        };
        for (std::size_t row = 0; row < count; ++row) {
            const auto first = system.coefficients.begin() + row * count;
            const auto last = first + count;
            const auto diagonal = first + row;
            // Only the diagonal of a row outside the friction disks changes during this solve.
            if (firstLinearization && !diskRows[row]) {
                const double left = std::accumulate(first, diagonal, 0.0, accumulateMagnitude);
                scalarOffDiagonalScales[row] = std::accumulate(diagonal + 1, last, left, accumulateMagnitude);
            }
            // Keep the original maximum scan's treatment of a non-finite first entry.
            const double scale = diskRows[row] || std::isnan(*first)
                ? std::accumulate(first + 1, last, std::abs(*first), accumulateMagnitude)
                : std::max(scalarOffDiagonalScales[row], std::abs(*diagonal));
            system.rowScale[row] = scale;
            for (auto entry = first; entry != last; ++entry) {
                *entry /= scale;
            }
        }
    }

    template<class RestoreLinearization>
    bool direction(const Iterate& state, Linearization& system, double gap, const Iterate* predictor,
                   articulation::DenseLinearFactorization& factor, Iterate& change,
                   bool& encounteredRankDeficiency, const RestoreLinearization& restoreLinearization,
                   bool canRecoverRank = true) const {
        auto rhs = system.defect;
        for (double& entry : rhs) {
            entry = -entry;
        }
        change.scalarDual.resize(bounds.size());
        change.scalarSlack.resize(bounds.size());
        change.coneSlack.resize(contacts.size());
        change.coneDual.resize(contacts.size());
        for (std::size_t index = 0; index < bounds.size(); ++index) {
            double complementarity = gap - state.scalarSlack[index] * state.scalarDual[index];
            if (predictor) {
                complementarity -= predictor->scalarSlack[index] * predictor->scalarDual[index];
            }
            change.scalarDual[index] = complementarity / state.scalarSlack[index];
            rhs[bounds[index].row] += bounds[index].sign * change.scalarDual[index];
        }
        for (std::size_t index = 0; index < contacts.size(); ++index) {
            auto complementarity = jordan(state.coneSlack[index], state.coneDual[index]);
            for (auto& entry : complementarity) {
                entry = -entry;
            }
            complementarity[0] += gap;
            if (predictor) {
                const auto extra = jordan(predictor->coneSlack[index], predictor->coneDual[index]);
                for (std::size_t axis = 0; axis < 3; ++axis) {
                    complementarity[axis] -= extra[axis];
                }
            }
            change.coneDual[index] = solveJordan(state.coneSlack[index], complementarity);
            const auto& contact = contacts[index];
            for (std::size_t axis = 0; axis < 3; ++axis) {
                rhs[contact.row[axis]] += contact.scale[axis] * change.coneDual[index][axis];
            }
        }
        for (std::size_t row = 0; row < count; ++row) {
            rhs[row] /= system.rowScale[row];
        }
        bool solved = predictor
            ? factor.solve(rhs, change.impulse)
            : articulation::solveDenseLinear(std::move(system.coefficients), rhs, change.impulse, &factor);
        if (!solved) {
            encounteredRankDeficiency = true;
            if (!canRecoverRank) {
                return false;
            }
            if (!predictor) {
                // Rebuild the coefficients from this iterate for the rank-revealing path.
                restoreLinearization();
            }
            std::vector<std::vector<double>> rows(count);
            for (std::size_t row = 0; row < count; ++row) {
                const auto first = system.coefficients.begin() + row * count;
                rows[row].assign(first, first + count);
            }
            std::vector<std::vector<double>> basis;
            std::vector<double> weights;
            const double cutoff = count * std::numeric_limits<double>::epsilon();
            solved = articulation_contact::fitStickingAffineSpace(rows, rhs, count, basis, weights, cutoff * cutoff);
            if (solved) {
                change.impulse.assign(count, 0);
                for (std::size_t axis = 0; axis < basis.size(); ++axis) {
                    for (std::size_t row = 0; row < count; ++row) {
                        change.impulse[row] += basis[axis][row] * weights[axis];
                    }
                }
            }
        }
        if (!solved || !std::all_of(change.impulse.begin(), change.impulse.end(), [](double entry) {
                return std::isfinite(entry);
            })) {
            return false;
        }
        for (std::size_t index = 0; index < bounds.size(); ++index) {
            change.scalarSlack[index] = bounds[index].sign * change.impulse[bounds[index].row];
            change.scalarDual[index] -= state.scalarDual[index] / state.scalarSlack[index] * change.scalarSlack[index];
        }
        for (std::size_t index = 0; index < contacts.size(); ++index) {
            const auto& contact = contacts[index];
            for (std::size_t axis = 0; axis < 3; ++axis) {
                change.coneSlack[index][axis] = contact.scale[axis] * change.impulse[contact.row[axis]];
            }
            for (std::size_t axis = 0; axis < 3; ++axis) {
                const auto& ratio = system.coneRatio[index][axis];
                change.coneDual[index][axis] -= std::inner_product(
                    ratio.begin(), ratio.end(), change.coneSlack[index].begin(), 0.0);
            }
        }
        return true;
    }
};

// What limited a step length: nothing (a full step), a scalar bound, or a friction cone.
enum class StepLimit { full, scalar, cone };

// Largest step in [0, 1] keeping scalar slacks nonnegative and friction cones interior.
// A restricted step reports the kind and index of the limiting block.
inline double limitStep(const std::vector<double>& scalar, const std::vector<ConeVector>& cones,
                        const std::vector<double>& delta, const std::vector<ConeVector>& coneDelta,
                        StepLimit* limitedBy = nullptr, std::size_t* limitingBlock = nullptr) {
    double limit = 1;
    std::size_t limitingScalar = 0;
    for (std::size_t index = 0; index < scalar.size(); ++index) {
        if (delta[index] < 0) {
            const double boundedStep = -scalar[index] / delta[index];
            if (boundedStep < limit) {
                limit = boundedStep;
                limitingScalar = index;
            }
        }
    }
    if (limitedBy) {
        *limitedBy = limit < 1 ? StepLimit::scalar : StepLimit::full;
    }
    std::size_t failedContact = 0;
    const auto inside = [&](double step) {
        for (std::size_t index = 0; index < cones.size(); ++index) {
            const auto& p = cones[index];
            const auto& d = coneDelta[index];
            if (!(p[0] + step * d[0] > std::hypot(p[1] + step * d[1], p[2] + step * d[2]))) {
                failedContact = index;
                return false;
            }
        }
        return true;
    };
    if (inside(limit)) {
        if (limitingBlock && limit < 1) {
            *limitingBlock = limitingScalar;
        }
        return limit;
    }
    if (limitedBy) {
        *limitedBy = StepLimit::cone;
    }
    double low = 0;
    constexpr int refinements = 32;
    const auto refine = [&] {
        for (int iteration = 0; iteration < refinements; ++iteration) {
            const double middle = (low + limit) * 0.5;
            if (inside(middle)) {
                low = middle;
            } else {
                limit = middle;
            }
        }
    };
    refine();
    // The fixed search can miss a positive step close to a cone boundary.
    // Only refine the lower end again when the starting point is interior.
    if (low == 0 && limit > 0 && inside(0)) {
        refine();
    }
    if (limitingBlock) {
        *limitingBlock = failedContact;
    }
    return low;
}

inline double gapAt(const Iterate& state, const Iterate& delta, double primalStep, double dualStep) {
    double work = 0;
    for (std::size_t index = 0; index < state.scalarSlack.size(); ++index) {
        work += (state.scalarSlack[index] + primalStep * delta.scalarSlack[index]) *
                (state.scalarDual[index] + dualStep * delta.scalarDual[index]);
    }
    for (std::size_t index = 0; index < state.coneSlack.size(); ++index) {
        for (std::size_t axis = 0; axis < 3; ++axis) {
            work += (state.coneSlack[index][axis] + primalStep * delta.coneSlack[index][axis]) *
                    (state.coneDual[index][axis] + dualStep * delta.coneDual[index][axis]);
        }
    }
    return work / (state.scalarSlack.size() + state.coneSlack.size());
}

inline void advanceImpulse(std::vector<double>& impulse, const std::vector<double>& direction, double fraction) {
    for (std::size_t row = 0; row < impulse.size(); ++row) {
        impulse[row] += fraction * direction[row];
    }
}

inline void advance(Iterate& state, const Iterate& delta, double primalStep, double dualStep) {
    advanceImpulse(state.impulse, delta.impulse, primalStep);
    for (std::size_t index = 0; index < state.scalarSlack.size(); ++index) {
        state.scalarSlack[index] += primalStep * delta.scalarSlack[index];
        state.scalarDual[index] += dualStep * delta.scalarDual[index];
    }
    for (std::size_t index = 0; index < state.coneSlack.size(); ++index) {
        for (std::size_t axis = 0; axis < 3; ++axis) {
            state.coneSlack[index][axis] += primalStep * delta.coneSlack[index][axis];
            state.coneDual[index][axis] += dualStep * delta.coneDual[index][axis];
        }
    }
}

} // namespace articulation_cone::interior
