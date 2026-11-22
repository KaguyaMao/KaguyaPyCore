#pragma once

#include "deforming_ridge_contact.h"

#include <limits>

namespace material_surface {

// With contact absent and external forces constant, fixed-base prismatic
// endpoint positions are quadratic in normalized time u in [0, 1].
class PrismaticPlaneClearance {
    using Quadratic = std::array<btVector3, 3>;

    static long double dot(const btVector3& a, const btVector3& b) {
        return static_cast<long double>(a.x()) * b.x() +
               static_cast<long double>(a.y()) * b.y() +
               static_cast<long double>(a.z()) * b.z();
    }

    static std::array<long double, 5> dotPolynomial(const Quadratic& a, const Quadratic& b) {
        std::array<long double, 5> coefficients{};
        for (size_t i = 0; i < a.size(); ++i) {
            for (size_t j = 0; j < b.size(); ++j) {
                coefficients[i + j] += dot(a[i], b[j]);
            }
        }
        return coefficients;
    }

    template<size_t Count>
    static bool positiveBernsteinCoefficients(const std::array<long double, Count>& power,
                                              long double arithmeticScale) {
        constexpr size_t degree = Count - 1;
        // Leave room for the input vector arithmetic, convolution and basis
        // conversion. For near-zero coefficients the trial stays unproved.
        const auto roundoff = 128 * std::numeric_limits<btScalar>::epsilon() * arithmeticScale;
        for (size_t k = 0; k <= degree; ++k) {
            auto coefficient = power[0];
            long double weight = 1;
            for (size_t j = 0; j < k; ++j) {
                weight *= static_cast<long double>(k - j) / (degree - j);
                coefficient += weight * power[j + 1];
            }
            if (!(coefficient > roundoff)) {
                return false;
            }
        }
        return true;
    }

public:
    static bool clears(const ContactMap& map, const SpanFrame& frame, const ExtrudedSection& box,
                       const PrismaticFoldMotion& motion, const PrismaticFoldMotion::State& start,
                       const PrismaticFoldMotion::JointVector& acceleration, btScalar seconds,
                       btScalar halfHeight) {
        const auto [left, right] = map.endpointLinks();
        const auto displacement = [&](int link) {
            return std::array<btVector3, 2>{seconds * motion.pointRate(link, start.velocity),
                    (seconds * seconds / 2) * motion.pointRate(link, acceleration)};
        };
        const auto a = displacement(left);
        const auto b = displacement(right);
        const Quadratic normal{frame.axis.cross(frame.span), frame.axis.cross(b[0] - a[0]),
                               frame.axis.cross(b[1] - a[1])};
        const auto lengthSquared = dotPolynomial(normal, normal);
        const auto normalScale = normal[0].length() + normal[1].length() + normal[2].length();
        const auto height = static_cast<long double>(halfHeight) - contactPlaneRoundoff;
        if (!(height > 0)) {
            return false;
        }
        for (const auto& corner : box.corners) {
            const Quadratic offset{frame.start - corner, a[0], a[1]};
            const auto numerator = dotPolynomial(normal, offset);
            const auto numeratorScale = static_cast<long double>(normalScale) *
                    (offset[0].length() + offset[1].length() + offset[2].length());
            if (!positiveBernsteinCoefficients(numerator, numeratorScale)) {
                return false;
            }
            // n . (a - r) - h >= -roundoff iff N >= (h - roundoff) |n_raw|.
            // The positive numerator permits squaring without changing the
            // condition. This checks the complete arc against all box corners.
            std::array<long double, 9> clearance{};
            for (size_t i = 0; i < numerator.size(); ++i) {
                clearance[i] -= height * height * lengthSquared[i];
                for (size_t j = 0; j < numerator.size(); ++j) {
                    clearance[i + j] += numerator[i] * numerator[j];
                }
            }
            const auto clearanceScale = numeratorScale * numeratorScale +
                    height * height * normalScale * normalScale;
            if (!positiveBernsteinCoefficients(clearance, clearanceScale)) {
                return false;
            }
        }
        return true;
    }
};

} // namespace material_surface
