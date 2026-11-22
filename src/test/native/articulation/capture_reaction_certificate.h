#pragma once

#include "capture_separation_chart.h"
#include "hermite_exponential_path.h"
#include "validated_hermite_panel.h"

namespace capture_separation {

inline validated_flow::Interval panelTime(const Vector& times, std::size_t panel, double fraction) {
    // Use the rounded width used by the stored trajectory, and round the
    // conversion from its normalized panel coordinate outwards.
    const double width = times.at(panel + 1) - times.at(panel);
    return validated_flow::Interval(times[panel]) + validated_flow::Interval(fraction) * width;
}

// The caller has a strictly decreasing row over this bracket. Move an end
// only with a certified sign; a point enclosure containing zero is not a sign.
inline std::optional<std::array<double, 2>> refineDecreasingZero(const validated_flow::Panel& panel,
                                                               const validated_flow::Values& row,
                                                               validated_flow::Interval constant,
                                                               double left, double right) {
    if (left >= right || panel.loadAt(row, constant, left).lower < 0 ||
        panel.loadAt(row, constant, right).upper >= 0) {
        return std::nullopt;
    }
    for (int iteration = 0; iteration < 32; ++iteration) {
        const double middle = left + .5 * (right - left);
        if (middle == left || middle == right) {
            break;
        }
        const auto value = panel.loadAt(row, constant, middle);
        if (value.lower >= 0) {
            left = middle;
        } else if (value.upper < 0) {
            right = middle;
        } else {
            break;
        }
    }
    return std::array{left, right};
}

// The state is defined at the unique zero of the released row on the
// incoming path. The boxes describe that same instant for every component.
// They are marginal enclosures, so taking independent midpoints would lose
// the zero-load constraint. Indices follow Chart::separationIndices().
struct SingleCornerReleaseEvent {
    std::size_t releasedCorner;
    validated_flow::Interval seconds;
    validated_flow::Values separations;
    validated_flow::Values separationRates;
    // Indices refer to the same incoming path used for the force certificate.
    std::size_t panel;
    std::array<double, 2> fractions;
    // All reduced positions followed by velocities, with the new tilt and
    // tilt speed inserted at their outgoing chart indices. The affine 1
    // is a coefficient of the generator, not a dynamical component here.
    validated_flow::Values cornerState;
};

// Bound the full incoming path at the isolated root. Force rows alone
// omit tangential translation and independent rotations of other bodies.
inline std::optional<validated_flow::Values> cornerStateAtRelease(
    const Chart& corner, const Vector& generator, const Vector& initial, const Vector& times,
    const polynomial_exponential::Samples& coefficients, std::size_t last, const std::array<double, 2>& bracket) {
    using namespace validated_flow;
    Values state(initial.begin(), initial.end() - 1);
    const auto tilt = corner.supportTiltIndex().value();
    const auto count = corner.dimension();
    if (state.size() != 2 * (count - 1)) {
        throw std::invalid_argument("Incompatible face and corner state dimensions");
    }
    for (std::size_t index = 0; index <= last; ++index) {
        const auto panel = hermitePanel(generator, state, coefficients.at(index), times.at(index + 1) - times[index]);
        if (index < last) {
            state = panel.endpoint();
            continue;
        }
        auto box = panel.stateRange(bracket[0], bracket[1]);
        if (!box) {
            return std::nullopt;
        }
        // Both charts traverse the same forest. The supported body is the
        // first root, and only its angle changes from prescribed to free.
        box->insert(box->begin() + tilt, Interval(0));
        box->insert(box->begin() + count + tilt, Interval(0));
        return box;
    }
    throw std::logic_error("Release panel was not visited");
}

// This certificate covers the exact flow of the stored generator and forcing,
// not the exact solution of the nonlinear ODE or a changing contact topology.
inline validated_flow::SignAudit certifyReaction(const implicit_planar::World& definition,
                                                  const Chart& chart, const Vector& generator,
                                                  const Vector& initial, const Vector& times,
                                                  const polynomial_exponential::Samples& coefficients,
                                                  std::optional<SingleCornerReleaseEvent>* releaseEvent = nullptr) {
    using namespace validated_flow;
    if (releaseEvent) {
        releaseEvent->reset();
    }
    requireArithmetic();
    const auto count = chart.dimension();
    const auto size = initial.size();
    if (!chart.hasFixedFace() || size != 2 * count + 1 || generator.size() != size * size || initial.back() != 1 ||
        times.size() < 2 || times.size() - 1 != coefficients.size() || times.front() != 0 ||
        !(definition.halfExtent > 0) || !(definition.stiffness > 0) || !(definition.damping >= 0)) {
        throw std::invalid_argument("Invalid fixed-face certificate inputs");
    }
    if (std::any_of(generator.end() - size, generator.end(), [](double value) { return value != 0; })) {
        throw std::invalid_argument("Fixed-face certificate requires a constant affine coordinate");
    }
    const auto& separations = chart.separationIndices();
    const auto width = separations.size();
    const auto dimension = 2 * width;
    const auto constant = -Interval(definition.bodies.at(definition.supportBody).mass) * definition.gravity / 2;
    if (width == 0) {
        SignAudit result;
        result.lower = constant.lower;
        if (constant.lower >= 0) {
            result.cells = times.size() - 1;
            result.certifiedPanel = times.size() - 2;
            result.certifiedUntil = 1;
        } else if (constant.upper < 0) {
            result.status = Sign::Tensile;
            result.witnessUpper = constant.upper;
            result.witnessRow = 0;
        } else {
            result.status = Sign::Unresolved;
        }
        return result;
    }

    std::vector<std::size_t> indices = separations;
    for (auto index : separations) {
        indices.push_back(count + index);
    }
    std::vector<bool> selected(size, false);
    for (auto index : indices) {
        selected[index] = true;
    }
    for (auto index : indices) {
        for (std::size_t column = 0; column + 1 < size; ++column) {
            if (!selected[column] && generator[index * size + column] != 0) {
                return {Sign::Unresolved}; // Cannot omit a coupling, even a small one.
            }
        }
    }

    // Transform (q,v) to (scale*q, v+shift*q). The mixed velocity removes
    // stiff cancellation from the infinity logarithmic norm without assuming
    // an approximate eigenbasis or dropping any frozen matrix entries.
    constexpr double scale = 64;
    const double shift = definition.damping > 0 ? definition.stiffness / definition.damping : 0;
    Values transformed(dimension * dimension);
    Values affine(dimension);
    Values anchor(dimension);
    for (std::size_t row = 0; row < width; ++row) {
        const auto q = indices[row];
        const auto v = indices[row + width];
        const auto* position = generator.data() + q * size;
        const auto* velocity = generator.data() + v * size;
        anchor[row] = Interval(scale) * initial[q];
        anchor[row + width] = Interval(initial[v]) + Interval(shift) * initial[q];
        affine[row] = Interval(scale) * position[size - 1];
        affine[row + width] = Interval(velocity[size - 1]) + Interval(shift) * position[size - 1];
        for (std::size_t column = 0; column < width; ++column) {
            const auto j = indices[column];
            const auto k = indices[column + width];
            const auto dq = Interval(position[j]) - Interval(shift) * position[k];
            const auto dv = Interval(velocity[j]) - Interval(shift) * velocity[k];
            transformed[row * dimension + column] = dq;
            transformed[row * dimension + column + width] = Interval(scale) * position[k];
            transformed[(row + width) * dimension + column] = (dv + Interval(shift) * dq) / scale;
            transformed[(row + width) * dimension + column + width] =
                Interval(velocity[k]) + Interval(shift) * position[k];
        }
    }

    std::vector<Values> rows(2, Values(dimension));
    chart.visitSupportCaptures([&](std::size_t coordinate, const Arm& arm) {
        const auto index = static_cast<std::size_t>(std::find(separations.begin(), separations.end(), coordinate) -
                                                    separations.begin());
        // s is child endpoint minus parent endpoint. A fixed horizontal face
        // has zero tilt, so the support arm has this constant orientation.
        for (std::size_t corner = 0; corner < rows.size(); ++corner) {
            const auto signedHalf = Interval(corner == 0 ? .5 : -.5) / definition.halfExtent;
            const std::array factors{Interval(-.5) + signedHalf * arm[1], -signedHalf * arm[0]};
            for (std::size_t axis = 0; axis < factors.size(); ++axis) {
                const auto factor = factors[axis];
                rows[corner].at(index + axis) = factor *
                    (Interval(definition.stiffness) - Interval(shift) * definition.damping) / scale;
                rows[corner].at(index + axis + width) = factor * definition.damping;
            }
        }
    });

    SignAudit result;
    // Keep bounds only over the unresolved span. The other row cannot share
    // this crossing if it stays strictly compressive throughout that span.
    std::array<double, 2> earlierRateUpper{-Interval::infinity, -Interval::infinity};
    std::array<double, 2> earlierLoadLower{Interval::infinity, Interval::infinity};
    for (std::size_t index = 0; index < coefficients.size(); ++index) {
        // Use the same binary64 width stored by the trajectory representation.
        const double duration = times[index + 1] - times[index];
        const auto& polynomial = coefficients[index];
        if (!(duration > 0) || polynomial.empty() || polynomial.size() % count != 0) {
            throw std::invalid_argument("Invalid fixed-face certificate panel");
        }
        const auto terms = polynomial.size() / count;
        Values forcing(terms * dimension);
        for (std::size_t degree = 0; degree < terms; ++degree) {
            for (std::size_t row = 0; row < dimension; ++row) {
                const auto value = row < width ? Interval(0) : Interval(polynomial[degree * count + indices[row - width]]);
                forcing[degree * dimension + row] = (degree == 0 ? value + affine[row] : value) * duration;
            }
        }
        auto normalized = transformed;
        for (auto& value : normalized) {
            value = value * duration;
        }
        const Panel panel(normalized, anchor, forcing);
        const auto report = panel.audit(rows, constant);
        const double firstUncertified = result.status == Sign::Nonnegative ? report.certifiedUntil : 0;
        if (result.status == Sign::Nonnegative) {
            result.certifiedPanel = index;
            result.certifiedUntil = report.certifiedUntil;
        }
        result.cells += report.cells;
        result.lower = std::min(result.lower, report.lower);
        if (report.status == Sign::Tensile) {
            result.status = Sign::Tensile;
            result.panel = index;
            result.fraction = report.fraction;
            result.witnessUpper = report.witnessUpper;
            result.witnessRow = report.witnessRow;
            const double rate = panel.rateUpper(rows[report.witnessRow], firstUncertified, report.fraction);
            const double physicalRate = std::isfinite(rate) ? (Interval(rate) / duration).upper : rate;
            result.witnessRateUpper = std::max(earlierRateUpper[report.witnessRow], physicalRate);
            const auto otherRow = 1 - report.witnessRow;
            const auto other = panel.loadRange(rows[otherRow], constant, firstUncertified, report.fraction);
            const double lower = other ? other->lower : -Interval::infinity;
            result.otherRowLower = std::min(earlierLoadLower[otherRow], lower);
            if (result.certifiedPanel == index && result.witnessRateUpper < 0) {
                result.witnessZeroFractions = refineDecreasingZero(panel, rows[report.witnessRow], constant,
                                                                  firstUncertified, report.fraction);
                if (result.witnessZeroFractions) {
                    const auto [left, right] = *result.witnessZeroFractions;
                    const auto firstRate = panel.rateRange(rows[0], left, right);
                    const auto secondRate = panel.rateRange(rows[1], left, right);
                    if (firstRate && secondRate) {
                        result.refinedCornerRates = std::array{*firstRate / duration, *secondRate / duration};
                    }
                    // Prefix coverage, strict descent and the positive other
                    // row prove that only this corner unloads up to its root.
                    if (releaseEvent && result.otherRowLower > 0) {
                        const auto state = panel.stateRange(left, right);
                        const Chart corner(definition, 1 - report.witnessRow);
                        auto full = cornerStateAtRelease(corner, generator, initial, times, coefficients,
                                                         index, {left, right});
                        if (state && full) {
                            const auto start = panelTime(times, index, left);
                            const auto end = panelTime(times, index, right);
                            SingleCornerReleaseEvent event{report.witnessRow, {start.lower, end.upper},
                                                           {}, {}, index, {left, right}, std::move(*full)};
                            for (std::size_t axis = 0; axis < width; ++axis) {
                                const auto position = (*state)[axis] / scale;
                                event.separations.push_back(position);
                                event.separationRates.push_back((*state)[axis + width] - Interval(shift) * position);
                            }
                            // Intersect the two rigorous bounds on the same
                            // separation and rate. The scaled force subsystem
                            // is usually much tighter than the full flow.
                            const auto intersect = [](Interval a, Interval b) {
                                return Interval(std::max(a.lower, b.lower), std::min(a.upper, b.upper));
                            };
                            for (std::size_t axis = 0; axis < width; ++axis) {
                                const auto q = corner.separationIndices().at(axis);
                                const auto v = corner.dimension() + q;
                                event.cornerState[q] = intersect(event.cornerState[q], event.separations[axis]);
                                event.cornerState[v] = intersect(event.cornerState[v], event.separationRates[axis]);
                            }
                            *releaseEvent = std::move(event);
                        }
                    }
                }
            }
            return result;
        }
        if (report.status == Sign::Unresolved && result.status == Sign::Nonnegative) {
            result.status = Sign::Unresolved;
            result.panel = index;
            result.fraction = report.fraction;
        }
        // A zero may straddle a panel boundary. An unresolved cell ends the
        // certified prefix but does not establish the sign on later panels.
        if (result.status == Sign::Unresolved) {
            for (std::size_t corner = 0; corner < rows.size(); ++corner) {
                const double rate = panel.rateUpper(rows[corner], firstUncertified, 1);
                const double physicalRate = std::isfinite(rate) ? (Interval(rate) / duration).upper : rate;
                earlierRateUpper[corner] = std::max(earlierRateUpper[corner], physicalRate);
                const auto range = panel.loadRange(rows[corner], constant, firstUncertified, 1);
                earlierLoadLower[corner] = std::min(earlierLoadLower[corner], range ? range->lower : -Interval::infinity);
            }
        }
        anchor = panel.endpoint();
    }
    return result;
}

} // namespace capture_separation
