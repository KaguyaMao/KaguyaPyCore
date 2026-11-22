#pragma once

#include "LinearMath/btVector3.h"
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace material_surface {

// A fixed planar patch with uniform normal pressure. Its collinear
// relative surface speed at a vertex is bias + J * jointRate (m/s).
struct SlipVertex {
    btVector3 position;
    double jacobian;
    double bias;

    double speed(double rate) const { return bias + jacobian * rate; }

    SlipVertex interpolate(const SlipVertex& b, double t) const {
        return {position.lerp(b.position, t), jacobian + t * (b.jacobian - jacobian),
                bias + t * (b.bias - bias)};
    }
};

// A uniform pressure and a constant slip sign give one resultant at the
// area centroid of that region. Opposite resultants may cancel as forces
// while their first moment and material impulse remain nonzero.
struct SlidingRegion {
    double areaFraction = 0;
    btVector3 center{0, 0, 0};
    double impulse = 0;
};

struct PatchTraction {
    double impulse = 0;
    double jointImpulse = 0;
    double relativeWork = 0;
    std::array<SlidingRegion, 2> regions;

    void scale(double factor) {
        impulse *= factor;
        jointImpulse *= factor;
        relativeWork *= factor;
        for (auto& region : regions) {
            region.impulse *= factor;
        }
    }
};

struct AxialSlipPatch {
    std::vector<SlipVertex> polygon;
    double area;
    double frictionLimit; // mu times total compressive impulse in N s
    btVector3 origin;

    PatchTraction integrate(double initialRate, double rate) const {
        if (polygon.size() < 3 || !(area > 0) || !(frictionLimit >= 0)) {
            throw std::domain_error("Invalid sliding contact patch");
        }
        PatchTraction result;
        double integratedArea = 0;
        for (int sign : {-1, 1}) {
            auto& region = result.regions[sign > 0 ? 1 : 0];
            std::vector<SlipVertex> side;
            auto a = polygon.back();
            for (const auto& b : polygon) {
                const double sa = sign * a.speed(rate);
                const double sb = sign * b.speed(rate);
                if ((sa < 0 && sb > 0) || (sa > 0 && sb < 0)) {
                    side.push_back(a.interpolate(b, sa / (sa - sb)));
                }
                if (sb >= 0) {
                    side.push_back(b);
                }
                a = b;
            }
            for (size_t i = 1; i + 1 < side.size(); ++i) {
                const auto& p = side.front();
                const auto& q = side[i];
                const auto& r = side[i + 1];
                const double triangle = (q.position - p.position).cross(r.position - p.position).length() / 2;
                const double load = -sign * frictionLimit * triangle / area;
                const double weight = (p.jacobian + q.jacobian + r.jacobian) / 3;
                const double bias = (p.bias + q.bias + r.bias) / 3;
                const auto centerOffset = ((p.position - polygon.front().position) +
                                         (q.position - polygon.front().position) +
                                         (r.position - polygon.front().position)) / 3;
                region.center += triangle * centerOffset;
                region.areaFraction += triangle;
                region.impulse += load;
                integratedArea += triangle;
                result.impulse += load;
                result.jointImpulse += weight * load;
                result.relativeWork += load * (bias + weight * (initialRate + rate) / 2);
            }
            if (region.areaFraction > 0) {
                region.center = origin + (polygon.front().position + region.center / region.areaFraction);
                region.areaFraction /= area;
            }
        }
        // A stationary whole face has a set-valued static friction law.
        // The two closed half-planes then both contain positive area.
        if (std::abs(integratedArea - area) > 1e-10 * area) {
            throw std::domain_error("Sliding regions do not partition the contact area");
        }
        return result;
    }
};

struct SlidingResponse {
    double velocity;
    int evaluations;
    std::vector<PatchTraction> tractions;
};

// Solve the common scalar momentum equation with all patches evaluated at
// the same end rate. Integrated Coulomb reaction is nonincreasing in rate.
template<class DurationRatio>
SlidingResponse solveAxialSliding(double mass, double freeRate, double guess,
                                 const std::vector<AxialSlipPatch>& patches, int budget, DurationRatio ratioAt) {
    if (!(mass > 0)) {
        throw std::domain_error("Positive effective mass required");
    }
    double rate = guess;
    double previous = rate;
    double previousResidual = 0;
    for (int update = 1; update <= budget; ++update) {
        SlidingResponse response{rate, update, {}};
        double residual = mass * (rate - freeRate);
        const auto ratio = ratioAt(rate);
        if (!(ratio > 0 && std::isfinite(ratio))) {
            throw std::domain_error("Invalid sliding load duration");
        }
        for (const auto& patch : patches) {
            auto force = patch.integrate(freeRate, rate);
            force.scale(ratio);
            residual -= force.jointImpulse;
            response.tractions.push_back(force);
        }
        if (std::abs(residual) < 1e-12) {
            return response;
        }
        double slope = mass;
        if (update > 1 && rate != previous) {
            slope = (residual - previousResidual) / (rate - previous);
        }
        if (!(slope > 0) || !std::isfinite(slope)) {
            throw std::domain_error("Nonmonotone patch response");
        }
        previous = rate;
        previousResidual = residual;
        rate -= residual / slope;
    }
    throw std::domain_error("Distributed sliding exhausted update budget");
}

inline SlidingResponse solveAxialSliding(double mass, double freeRate,
                                        const std::vector<AxialSlipPatch>& patches, int budget) {
    return solveAxialSliding(mass, freeRate, freeRate, patches, budget, [](double) { return 1.; });
}
} // namespace material_surface
