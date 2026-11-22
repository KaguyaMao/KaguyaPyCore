#pragma once

#include "capture_separation_chart.h"
#include "free_panel_balance.h"
#include "validated_hermite_panel.h"
#include "validated_planar_geometry.h"

namespace capture_separation {

// J^T [D (J a + c) - mg] + K s + C s' = 0. An ideal retained
// contact is eliminated by the chart. Form coefficients of the common
// state before interval multiplication to retain cancellations between
// inertial and spring loads. Units are N for translations, N m for angles.
template<class Scalar>
inline std::vector<Scalar> storedForceResidual(const implicit_planar::World& world, const Chart& chart,
                                                  const Vector& generator, const Vector& polynomial,
                                                  const std::vector<Scalar>& box,
                                                  Scalar fraction) {
    using namespace validated_flow;
    const auto count = chart.dimension();
    const auto size = 2 * count + 1;
    auto state = box;
    state.emplace_back(1);
    const auto geometry = chart.lift(state);
    std::vector<Scalar> inertia(count * count);
    std::vector<Scalar> external(count);
    for (std::size_t row = 0; row < geometry.pose.size(); ++row) {
        const auto& body = world.bodies.at(row / 3);
        const double mass = row % 3 == 2 ? body.inertia : body.mass;
        const auto gravity = row % 3 == 0 ? world.gravity : 0.;
        for (std::size_t i = 0; i < count; ++i) {
            const auto weighted = geometry.jacobian[row * count + i] * mass;
            external[i] += weighted * (geometry.convective[row] - gravity);
            for (std::size_t j = 0; j < count; ++j) {
                inertia[i * count + j] += weighted * geometry.jacobian[row * count + j];
            }
        }
    }
    std::vector<Scalar> forcing(count);
    for (std::size_t degree = polynomial.size() / count; degree-- > 0;) {
        for (std::size_t j = 0; j < count; ++j) {
            forcing[j] = forcing[j] * fraction + polynomial[degree * count + j];
        }
    }
    std::vector<Scalar> result = external;
    const auto& separations = chart.separationIndices();
    for (std::size_t i = 0; i < count; ++i) {
        const bool elastic = std::find(separations.begin(), separations.end(), i) != separations.end();
        for (std::size_t column = 0; column < size; ++column) {
            Scalar coefficient;
            for (std::size_t j = 0; j < count; ++j) {
                coefficient += inertia[i * count + j] * generator[(count + j) * size + column];
            }
            if (elastic && column == i) {
                coefficient += world.stiffness;
            }
            if (elastic && column == count + i) {
                coefficient += world.damping;
            }
            result[i] += coefficient * state[column];
        }
        for (std::size_t j = 0; j < count; ++j) {
            result[i] += inertia[i * count + j] * forcing[j];
        }
    }
    return result;
}

struct CornerImpulseDefect {
    validated_flow::Values absolute;
    validated_flow::Values bodyImpulses; // per body, y/z in N s and tilt in N m s
    validated_flow::Interval work; // integral of absolute residual power, J
    std::size_t cells = 0;
};

// Bound the integral of the absolute generalized force error from a
// correlated release to the upper bound on second unloading. Extending
// the integral to that upper time also bounds every earlier prefix.
inline CornerImpulseDefect boundCornerImpulseDefect(
    const implicit_planar::World& world, const Chart& chart, const Vector& generator,
    const validated_flow::Values& initial, const Vector& times,
    const polynomial_exponential::Samples& coefficients, double until, bool centerResidual = false) {
    using namespace validated_flow;
    if (!(until > 0 && until <= times.back())) {
        throw std::invalid_argument("Invalid residual audit duration");
    }
    auto anchor = initial;
    CornerImpulseDefect result{Values(chart.dimension()), Values(3 * world.bodies.size()), {}, 0};
    for (std::size_t i = 0; i < coefficients.size() && times[i] < until; ++i) {
        const double width = times[i + 1] - times[i];
        const auto panel = hermitePanel(generator, anchor, coefficients[i], width);
        const double end = std::min(1., ((Interval(until) - times[i]) / width).upper);
        // A strongly coupled generator may exceed the local excursion
        // proof's radius. Subdivide its evidence interval, preserving the
        // original panel anchor, polynomial and integration limits.
        constexpr unsigned cells = 16;
        std::vector<std::array<double, 2>> pending;
        for (unsigned cell = cells; cell > 0; --cell) {
            const double left = double(cell - 1) / cells;
            if (left < end) {
                pending.push_back({left, std::min(end, double(cell) / cells)});
            }
        }
        unsigned visited = 0;
        while (!pending.empty()) {
            const auto [left, right] = pending.back();
            pending.pop_back();
            if (++visited > 8192) {
                throw std::runtime_error("Unresolved state in stored force audit");
            }
            const auto box = panel.stateRange(left, right);
            if (!box) {
                const double middle = left + .5 * (right - left);
                if (middle == left || middle == right) {
                    throw std::runtime_error("Unresolved state in stored force audit");
                }
                pending.push_back({middle, right});
                pending.push_back({left, middle});
                continue;
            }
            auto errors = storedForceResidual(world, chart, generator, coefficients[i], *box, {left, right});
            // Use the mean-value theorem in normalized panel time. This
            // retains the correlation between pose-dependent inertia, spring
            // load and fitted acceleration across a loaded support interval.
            if (centerResidual) {
                const double mid = left + .5 * (right - left);
                const auto centre = panel.stateRange(mid, mid);
                if (!centre) {
                    throw std::runtime_error("Unresolved support residual midpoint");
                }
                const auto middle = storedForceResidual(world, chart, generator, coefficients[i], *centre, Interval(mid));
                const auto rates = panel.stateRates(*box, left, right);
                std::vector<TimeDerivative> jet;
                for (std::size_t row = 0; row < rates.size(); ++row) {
                    jet.emplace_back((*box)[row], rates[row]);
                }
                const auto bounded = storedForceResidual(world, chart, generator, coefficients[i], jet,
                                                         TimeDerivative({left, right}, 1));
                const auto offset = Interval(left, right) - mid;
                for (std::size_t row = 0; row < errors.size(); ++row) {
                    const auto centred = middle[row] + offset * bounded[row].rate;
                    errors[row] = {std::max(errors[row].lower, centred.lower), std::min(errors[row].upper, centred.upper)};
                }
            }
            const auto duration = (Interval(right) - left) * width;
            for (std::size_t j = 0; j < errors.size(); ++j) {
                result.absolute[j] += duration * errors[j].magnitude();
            }
            auto state = *box;
            state.emplace_back(1);
            const auto geometry = chart.lift(state);
            const auto inverse = chart.inverseVelocityJacobian(geometry);
            const auto rows = geometry.pose.size();
            Values physical(rows);
            Interval power;
            for (std::size_t j = 0; j < errors.size(); ++j) {
                power += state[chart.dimension() + j] * errors[j];
                for (std::size_t row = 0; row < rows; ++row) {
                    physical[row] += inverse[j * rows + row] * errors[j];
                }
            }
            // Undo elimination of the retained corner's normal coordinate.
            // Its admissible acceleration error satisfies dy'' = r_z*dtheta''.
            // The independent tilt residual is the moment error about the
            // pivot plus r_z times the height error, so D_eff=I+m*r_z^2.
            const auto body = std::size_t(world.supportBody);
            const auto heightRow = 3 * body;
            const auto tilt = *chart.supportTiltIndex();
            const auto rz = geometry.jacobian[heightRow * chart.dimension() + tilt];
            const auto& plate = world.bodies.at(body);
            const auto angularError = physical[heightRow + 2] /
                                      (Interval(plate.inertia) + Interval(plate.mass) * square(rz));
            physical[heightRow] = Interval(plate.mass) * rz * angularError;
            physical[heightRow + 2] = Interval(plate.inertia) * angularError;
            for (std::size_t row = 0; row < rows; ++row) {
                result.bodyImpulses[row] += duration * physical[row].magnitude();
            }
            result.work += duration * power.magnitude();
            ++result.cells;
        }
        anchor = panel.endpoint();
    }
    return result;
}

} // namespace capture_separation
