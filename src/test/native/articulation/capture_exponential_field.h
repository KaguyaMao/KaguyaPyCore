#pragma once

#include "capture_separation_chart.h"

#include <complex>

namespace capture_separation {

// At fixed finite-capture separations, the original spring and damping loads
// are diagonal in those coordinates. Only inertia, gravity's Jacobian and
// convective terms remain nonlinear. No load is dropped in the difference.
class ExponentialField {
    const Chart& chart;
    std::size_t count;
    std::size_t size;
    Vector bodyInertia;
    Geometry<double> reference;
    Vector referenceLoad;
    Vector generator;

    template<class Scalar> std::vector<Scalar> metric(const Geometry<Scalar>& geometry) const {
        std::vector<Scalar> result(count * count);
        for (std::size_t row = 0; row < bodyInertia.size(); ++row) {
            const auto* jacobian = geometry.jacobian.data() + row * count;
            for (std::size_t i = 0; i < count; ++i) {
                const auto weighted = bodyInertia[row] * jacobian[i];
                for (std::size_t j = 0; j < count; ++j) {
                    result[i * count + j] += weighted * jacobian[j];
                }
            }
        }
        return result;
    }

    template<class Scalar>
    std::vector<Scalar> differenceLoad(const Geometry<Scalar>& geometry, const Vector& affine) const {
        std::vector<Scalar> result(count);
        for (std::size_t row = 0; row < bodyInertia.size(); ++row) {
            const auto* jacobian = geometry.jacobian.data() + row * count;
            const auto* old = reference.jacobian.data() + row * count;
            Scalar currentAcceleration{};
            Scalar differenceAcceleration{};
            for (std::size_t i = 0; i < count; ++i) {
                currentAcceleration += jacobian[i] * affine[i];
                differenceAcceleration += (jacobian[i] - old[i]) * affine[i];
            }
            // Apply M-M0 in factored form instead of subtracting rounded
            // metric matrices or two large accelerations.
            const auto weightedDifference = bodyInertia[row] * differenceAcceleration;
            const auto biasDifference = bodyInertia[row] * (geometry.convective[row] - reference.convective[row]);
            const auto referenceRemainder = referenceLoad[row] - bodyInertia[row] * currentAcceleration;
            for (std::size_t i = 0; i < count; ++i) {
                result[i] += (jacobian[i] - old[i]) * referenceRemainder -
                             jacobian[i] * biasDifference - old[i] * weightedDifference;
            }
        }
        return result;
    }

    Vector affineAcceleration(const Vector& state) const {
        Vector result(count);
        for (std::size_t row = 0; row < count; ++row) {
            for (std::size_t column = 0; column < size; ++column) {
                result[row] += generator[(count + row) * size + column] * state[column];
            }
        }
        return result;
    }

public:
    ExponentialField(const Chart& chart, const implicit_planar::World& definition, const Vector& initial)
        : chart(chart), count(chart.dimension()), size(2 * count + 1), reference(chart.lift(initial)),
          referenceLoad(reference.pose.size()), generator(size * size) {
        definition.validate(1. / 60);
        if (reference.pose.size() != 3 * definition.bodies.size()) {
            throw std::invalid_argument("Capture geometry and inertia dimensions disagree");
        }
        for (const auto& body : definition.bodies) {
            bodyInertia.insert(bodyInertia.end(), {body.mass, body.mass, body.inertia});
        }
        for (std::size_t row = 0; row < bodyInertia.size(); ++row) {
            const double gravity = row % 3 == 0 ? definition.gravity : 0;
            referenceLoad[row] = bodyInertia[row] * (gravity - reference.convective[row]);
        }
        // In independent world rows J is square and H is its inverse. The
        // corner's eliminated height contributes to the tilt inertia and RHS;
        // the resulting independent-row inertia is still diagonal.
        const auto inverse = chart.inverseVelocityJacobian(reference);
        const std::size_t worldSize = bodyInertia.size();
        auto independentInertia = bodyInertia;
        Vector worldAcceleration(worldSize);
        for (std::size_t component = 0; component < worldSize; ++component) {
            const double gravity = component % 3 == 0 ? definition.gravity : 0;
            worldAcceleration[component] = gravity - reference.convective[component];
        }
        if (const auto dependent = chart.dependentHeight(reference)) {
            const auto [heightRow, slope] = *dependent;
            const auto tiltRow = heightRow + 2;
            independentInertia[tiltRow] += bodyInertia[heightRow] * slope * slope;
            worldAcceleration[tiltRow] = (referenceLoad[tiltRow] + slope * referenceLoad[heightRow]) /
                                         independentInertia[tiltRow];
        }
        for (std::size_t row = 0; row < count; ++row) {
            generator[row * size + count + row] = 1;
            auto* acceleration = generator.data() + (count + row) * size;
            for (std::size_t component = 0; component < worldSize; ++component) {
                acceleration[size - 1] += inverse[row * worldSize + component] * worldAcceleration[component];
            }
            for (const auto column : chart.separationIndices()) {
                double response = 0;
                for (std::size_t component = 0; component < worldSize; ++component) {
                    response += inverse[row * worldSize + component] *
                        inverse[column * worldSize + component] / independentInertia[component];
                }
                acceleration[column] = -definition.stiffness * response;
                acceleration[count + column] = -definition.damping * response;
            }
        }
    }

    const Vector& frozenGenerator() const {
        return generator;
    }

    std::pair<Vector, Vector> valueAndSlope(const Vector& state) const {
        const auto current = chart.lift(state);
        const auto inertia = metric(current);
        const auto affine = affineAcceleration(state);
        auto value = implicit_planar::linear(inertia, differenceLoad(current, affine));
        Vector rate(size);
        for (std::size_t i = 0; i < count; ++i) {
            rate[i] = state[count + i];
            rate[count + i] = affine[i] + value[i];
        }

        // Differentiate M*d = r in the actual full-field direction. The
        // complex step only differentiates analytic geometry; both linear
        // solves remain double and use the same physical metric.
        constexpr double increment = 1e-25;
        std::vector<std::complex<double>> changed(size);
        for (std::size_t i = 0; i < size; ++i) {
            changed[i] = {state[i], increment * rate[i]};
        }
        const auto tangent = chart.lift(changed);
        const auto derivativeMetric = metric(tangent);
        const auto derivativeLoad = differenceLoad(tangent, affine);
        const auto affineSlope = affineAcceleration(rate);
        const auto affineContribution = differenceLoad(current, affineSlope);
        const auto loadWithoutAcceleration = differenceLoad(current, Vector(count));
        Vector derivative(count);
        for (std::size_t i = 0; i < count; ++i) {
            derivative[i] = derivativeLoad[i].imag() / increment +
                            (affineContribution[i] - loadWithoutAcceleration[i]);
            for (std::size_t j = 0; j < count; ++j) {
                derivative[i] -= (derivativeMetric[i * count + j].imag() / increment) * value[j];
            }
        }
        return {std::move(value), implicit_planar::linear(inertia, derivative)};
    }
};

} // namespace capture_separation
