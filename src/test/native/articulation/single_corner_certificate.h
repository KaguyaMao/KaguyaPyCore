#pragma once

#include "capture_separation_chart.h"
#include "hermite_exponential_path.h"
#include "validated_planar_geometry.h"
#include "rooted_corner_gap.h"

namespace capture_separation {

using validated_flow::Interval;

namespace detail {

struct CornerObservables {
    std::array<Interval, 2> values;
    std::optional<Interval> reactionRate;
    Interval normalResponse;
    std::optional<Interval> freeFieldGapJerk;
};

inline std::optional<CornerObservables> cornerObservables(const implicit_planar::World& world,
                                                          const Chart& chart,
                                                          const validated_flow::Values& state,
                                                          const validated_flow::Values* rates = nullptr) {
    const auto held = *chart.retainedCornerIndex();
    const auto tilt = *chart.supportTiltIndex();
    const auto count = chart.dimension();
    if (state[tilt].magnitude() > 1) {
        return std::nullopt;
    }
    const auto [sine, cosine] = validated_flow::planarSinCos(state[tilt]);
    const auto rotate = [&](const Arm& arm) {
        return std::array{cosine * arm[0] - sine * arm[1], sine * arm[0] + cosine * arm[1]};
    };
    const auto& body = world.bodies.at(world.supportBody);
    const auto [ry, rz] = rotate(world.corner(static_cast<int>(held)));
    const auto omega = state[count + tilt];
    const auto omegaSquared = square(omega);
    Interval vertical = Interval(body.mass) * world.gravity;
    Interval torque;
    Interval verticalRate;
    Interval torqueRate;
    Interval freeVerticalRate;
    Interval freeTorqueRate;
    const bool boundFreeField = rates && world.damping == 0;
    chart.visitSupportCaptures([&](std::size_t first, const Arm& local) {
        const auto arm = rotate(local);
        const auto captureLoad = [&](const validated_flow::Values& input, std::size_t axis) {
            return Interval(world.stiffness) * input[first + axis] +
                   Interval(world.damping) * input[count + first + axis];
        };
        const auto y = captureLoad(state, 0);
        const auto z = captureLoad(state, 1);
        vertical = vertical + y;
        torque = torque + arm[0] * z - arm[1] * y;
        if (rates) {
            const auto yRate = captureLoad(*rates, 0);
            const auto zRate = captureLoad(*rates, 1);
            const auto rotationTerm = arm[1] * z + arm[0] * y;
            verticalRate = verticalRate + yRate;
            torqueRate = torqueRate + arm[0] * zRate - arm[1] * yRate -
                         (*rates)[tilt] * rotationTerm;
            if (boundFreeField) {
                // The physical spring rate uses the endpoint velocities. A
                // damping-rate bound would also require their free accelerations.
                const auto freeYRate = Interval(world.stiffness) * state[count + first];
                const auto freeZRate = Interval(world.stiffness) * state[count + first + 1];
                freeVerticalRate = freeVerticalRate + freeYRate;
                freeTorqueRate = freeTorqueRate + arm[0] * freeZRate - arm[1] * freeYRate - omega * rotationTerm;
            }
        }
    });
    // Normal acceleration with zero reaction is Fy/m - rz*tau/I - ry*w².
    // Its cancellation requires the scalar response W = 1/m + rz²/I.
    const auto response = Interval(1) / body.mass + square(rz) / body.inertia;
    const auto reaction = (ry * omegaSquared - vertical / body.mass + rz * torque / body.inertia) / response;
    const auto gap = Interval(held == 0 ? -2 : 2) * world.halfExtent * sine;
    CornerObservables result{{reaction, gap}, std::nullopt, response, std::nullopt};
    if (rates) {
        const auto ryRate = -rz * (*rates)[tilt];
        const auto rzRate = ry * (*rates)[tilt];
        const auto numeratorRate = ryRate * omegaSquared + 2 * ry * omega * (*rates)[count + tilt] -
                                   verticalRate / body.mass + (rzRate * torque + rz * torqueRate) / body.inertia;
        const auto responseRate = 2 * rz * rzRate / body.inertia;
        result.reactionRate = (numeratorRate - responseRate * reaction) / response;
    }
    if (boundFreeField) {
        const auto angularAcceleration = torque / body.inertia;
        const auto angularJerk = freeTorqueRate / body.inertia;
        // Differentiate the free normal acceleration at the held corner
        // using r_y' = -r_z*omega and r_z' = r_y*omega.
        result.freeFieldGapJerk = freeVerticalRate / body.mass - rz * angularJerk -
                                  3 * ry * omega * angularAcceleration + rz * omega * omegaSquared;
    }
    return result;
}

// Interval Newton in normalized panel time. Every root in the initial
// bracket stays in each intersection by the mean-value theorem.
inline Interval refineCornerReaction(const implicit_planar::World& world, const Chart& chart,
                                     const validated_flow::Panel& panel, Interval bracket) {
    for (unsigned iteration = 0; iteration < 12; ++iteration) {
        const auto mid = bracket.lower + .5 * (bracket.upper - bracket.lower);
        const auto centre = panel.stateRange(mid, mid);
        const auto box = panel.stateRange(bracket.lower, bracket.upper);
        if (!box || !centre) {
            break;
        }
        const auto rates = panel.stateRates(*box, bracket.lower, bracket.upper);
        const auto derivative = cornerObservables(world, chart, *box, &rates);
        const auto sample = cornerObservables(world, chart, *centre);
        if (!derivative || !sample || derivative->reactionRate->upper >= 0) {
            break;
        }
        const auto image = Interval(mid) + sample->values[0] / (-*derivative->reactionRate);
        const Interval reduced(std::max(bracket.lower, image.lower), std::min(bracket.upper, image.upper));
        if (reduced.lower == bracket.lower && reduced.upper == bracket.upper) {
            break;
        }
        bracket = reduced;
    }
    return bracket;
}

} // namespace detail

struct CornerObservableAudit {
    // For either observable Tensile denotes a strictly negative enclosure.
    validated_flow::Sign status = validated_flow::Sign::Nonnegative;
    double lower = Interval::infinity;
    std::size_t cells = 0;
    // Lower time bound on contiguous coverage from the initial state. A
    // positive cell beyond an unresolved cell cannot extend this prefix.
    double certifiedThroughSeconds = 0;
    std::optional<std::pair<double, double>> witnessSeconds;
    double witnessUpper = 0;
};

struct SingleCornerCertificate {
    struct ReactionCrossingWindow {
        Interval seconds;
        Interval reactionRate; // N/s
        Interval departingGap; // m
        // Conditional local response at a compatible zero-load handoff.
        // Uses the rate along the stored flow, not a bound on its ODE defect.
        Interval releaseGapJerk; // m/s^3
        // Instantaneous free-field derivative on the enclosed states, for
        // undamped captures. The state enclosure comes from the stored flow.
        std::optional<Interval> freeFieldGapJerk; // m/s^3
        validated_flow::Values state; // All dynamic coordinates at the common root.
        validated_flow::Values rates; // Time derivatives in seconds on the stored flow.
    };

    CornerObservableAudit retainedReaction;
    CornerObservableAudit departingGap;
    // Only for a bracket contained in one panel. Not a whole-path gap proof
    // or an authorization to use either end as the topology change time.
    std::optional<ReactionCrossingWindow> reactionCrossing;
};

// Binary64 enclosure of the two observables on the exact stored flow. This
// neither verifies the nonlinear ODE defect nor establishes a release event.
inline SingleCornerCertificate certifySingleCorner(const implicit_planar::World& world, const Chart& chart,
                                                   const Vector& generator, const Vector& initial,
                                                   const Vector& times,
                                                   const polynomial_exponential::Samples& coefficients,
                                                   unsigned maxDepth = 20,
                                                   const SingleCornerReleaseEvent* event = nullptr,
                                                   const validated_flow::Values* impactState = nullptr) {
    using namespace validated_flow;
    requireArithmetic();
    const auto count = chart.dimension();
    const auto size = initial.size();
    if (chart.hasFixedFace() || size != 2 * count + 1 || generator.size() != size * size || initial.back() != 1 ||
        times.size() < 2 || times.front() != 0 || !(times.back() <= 1. / 60) ||
        coefficients.size() != times.size() - 1 || maxDepth > 20 ||
        !(world.halfExtent > 0) || !std::isfinite(world.halfExtent)) {
        throw std::invalid_argument("Invalid single-corner certificate inputs");
    }
    world.validate(1. / 60);
    if (std::any_of(generator.end() - size, generator.end(), [](double value) { return value != 0; })) {
        throw std::invalid_argument("Single-corner certificate requires a constant affine coordinate");
    }
    SingleCornerCertificate result;
    std::array audits{&result.retainedReaction, &result.departingGap};
    Values anchor(initial.begin(), initial.end() - 1);
    if (impactState) {
        if (event || impactState->size() != anchor.size()) {
            throw std::invalid_argument("Invalid corner impact enclosure");
        }
        anchor = *impactState;
    }
    if (event) {
        if (event->cornerState.size() != anchor.size() ||
            event->releasedCorner != 1 - *chart.retainedCornerIndex()) {
            throw std::invalid_argument("Invalid single-corner release state");
        }
        anchor = event->cornerState;
    }
    for (std::size_t index = 0; index < coefficients.size(); ++index) {
        const double duration = times[index + 1] - times[index];
        const auto panel = hermitePanel(generator, anchor, coefficients[index], duration);
        std::optional<InitialTiltBounds> startBounds;
        if (event && index == 0 &&
            zeroAngularAccelerationAtRelease(world, chart, *event, generator, coefficients.front())) {
            startBounds = initialTiltBounds(chart, panel, generator, coefficients.front(), duration);
        }
        const auto cellTime = [&](double fraction) {
            return Interval(times[index]) + Interval(fraction) * duration;
        };
        std::optional<double> reactionPrefixEnd;
        if (result.retainedReaction.status == Sign::Nonnegative) {
            reactionPrefixEnd = 0;
        }

        struct Cell {
            double left;
            double right;
            unsigned depth;
            unsigned pending;
        };
        unsigned pending = 0;
        for (unsigned observable = 0; observable < audits.size(); ++observable) {
            if (audits[observable]->status != Sign::Tensile) {
                pending |= 1u << observable;
            }
        }
        if (startBounds) {
            pending &= ~2u;
            result.departingGap.lower = 0;
            result.departingGap.certifiedThroughSeconds = cellTime(1).lower;
            ++result.departingGap.cells;
        }
        std::vector<Cell> cells{{0, 1, 0, pending}};
        constexpr unsigned workCap = 8192;
        for (unsigned work = 0; work < workCap && !cells.empty(); ++work) {
            auto cell = cells.back();
            cells.pop_back();
            const auto state = panel.stateRange(cell.left, cell.right);
            const auto range = state ? detail::cornerObservables(world, chart, *state) : std::nullopt;
            for (unsigned observable = 0; observable < audits.size(); ++observable) {
                const auto bit = 1u << observable;
                auto& audit = *audits[observable];
                if (!(cell.pending & bit) || audit.status == Sign::Tensile) {
                    cell.pending &= ~bit;
                    continue;
                }
                if (range && (range->values[observable].lower >= 0 || range->values[observable].upper < 0)) {
                    const auto value = range->values[observable];
                    audit.lower = std::min(audit.lower, value.lower);
                    ++audit.cells;
                    if (value.upper < 0) {
                        audit.status = Sign::Tensile;
                        const auto left = cellTime(cell.left);
                        const auto right = cellTime(cell.right);
                        audit.witnessSeconds = std::pair{left.lower, right.upper};
                        audit.witnessUpper = value.upper;
                        if (observable == 0 && reactionPrefixEnd && *reactionPrefixEnd < cell.left) {
                            const auto bracket = detail::refineCornerReaction(world, chart, panel, {*reactionPrefixEnd, cell.left});
                            const auto box = panel.stateRange(bracket.lower, bracket.upper);
                            if (box) {
                                const auto rates = panel.stateRates(*box, bracket.lower, bracket.upper);
                                const auto crossing = detail::cornerObservables(world, chart, *box, &rates);
                                if (crossing) {
                                    const auto reactionRate = *crossing->reactionRate / duration;
                                    // The original bracket is strictly decreasing wherever
                                    // Newton contracted it. Compression therefore extends
                                    // from the certified prefix to the refined root's lower end.
                                    if (audit.certifiedThroughSeconds == cellTime(*reactionPrefixEnd).lower &&
                                        reactionRate.upper < 0) {
                                        audit.certifiedThroughSeconds = cellTime(bracket.lower).lower;
                                    }
                                    // At zero load, the supported and free accelerations agree.
                                    // d(-W*N)/dt adds only -W*N' to the free gap jerk there.
                                    auto physicalRates = rates;
                                    for (auto& rate : physicalRates) {
                                        rate = rate / duration;
                                    }
                                    result.reactionCrossing = SingleCornerCertificate::ReactionCrossingWindow{
                                        {cellTime(bracket.lower).lower, cellTime(bracket.upper).upper},
                                        reactionRate, crossing->values[1], -crossing->normalResponse * reactionRate,
                                        crossing->freeFieldGapJerk, *box, std::move(physicalRates)};
                                }
                            }
                        }
                    } else if (audit.status == Sign::Nonnegative) {
                        audit.certifiedThroughSeconds = cellTime(cell.right).lower;
                        if (observable == 0) {
                            reactionPrefixEnd = cell.right;
                        }
                    }
                    cell.pending &= ~bit;
                } else if (cell.depth == maxDepth) {
                    audit.status = Sign::Unresolved;
                    audit.lower = std::min(audit.lower, range ? range->values[observable].lower : -Interval::infinity);
                    cell.pending &= ~bit;
                }
            }
            if (cell.pending) {
                const double middle = (cell.left + cell.right) * .5;
                cells.push_back({middle, cell.right, cell.depth + 1, cell.pending});
                cells.push_back({cell.left, middle, cell.depth + 1, cell.pending});
            }
        }
        for (const auto& cell : cells) {
            for (unsigned observable = 0; observable < audits.size(); ++observable) {
                auto& audit = *audits[observable];
                if (cell.pending & (1u << observable) && audit.status != Sign::Tensile) {
                    audit.status = Sign::Unresolved;
                    audit.lower = -Interval::infinity;
                }
            }
        }
        anchor = panel.endpoint();
        if (startBounds) {
            const auto tilt = *chart.supportTiltIndex();
            const auto intersect = [](Interval a, Interval b) {
                return Interval(std::max(a.lower, b.lower), std::min(a.upper, b.upper));
            };
            anchor[tilt] = intersect(anchor[tilt], startBounds->angle);
            anchor[count + tilt] = intersect(anchor[count + tilt], startBounds->speed);
        }
    }
    return result;
}

} // namespace capture_separation
