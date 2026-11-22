#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace material_surface {
struct StripLoad {
    double witness = 0;
    double normal = 0;
    double friction = 0;
    double axialImpulse = 0;
};

struct StripSample {
    double time;
    double coordinate;
    std::array<StripLoad, 2> loads;
};

struct SupportedRemainder {
    double coordinate;
    double rate;
    double stopImpulse;
    std::array<StripLoad, 2> loads;
    int evaluations;
    std::vector<StripSample> samples;
};

// Split time where a moving support edge crosses an outer end or the
// quadratic fold trajectory. Within each interval the overlapping edges
// are smooth. The nodes only integrate a load over a trial trajectory.
inline void stripCrossings(std::vector<double>& cuts, double a, double b, double c) {
    const auto add = [&](double u) {
        if (u > 0 && u < 1) {
            cuts.push_back(u);
        }
    };
    if (a == 0) {
        if (b != 0) {
            add(-c / b);
        }
        return;
    }
    const double discriminant = std::fma(b, b, -4 * a * c);
    if (discriminant < 0) {
        return;
    }
    const double q = -.5 * (b + std::copysign(std::sqrt(discriminant), b));
    if (q != 0) {
        add(q / a);
        add(c / q);
    }
}

inline void integrateStripLoads(SupportedRemainder& result, double lo, double hi, double q0, double v0,
                                double supportLeft, double supportRight, double speed, double force,
                                double friction, double h) {
    const double linear = h * v0;
    const double quadratic = .5 * h * (result.rate - v0);
    std::vector<double> cuts{0, 1};
    for (const double edge : {supportLeft, supportRight}) {
        stripCrossings(cuts, quadratic, linear - h * speed, q0 - edge);
        for (const double outer : {lo, hi}) {
            stripCrossings(cuts, 0, h * speed, edge - outer);
        }
    }
    std::sort(cuts.begin(), cuts.end());
    // Eight-point Gauss-Legendre rule on each fixed overlap topology.
    constexpr std::array<double, 4> nodes{.1834346424956498, .5255324099163290, .7966664774136267, .9602898564975363};
    constexpr std::array<double, 4> weights{.3626837833783620, .3137066458778873, .2223810344533745, .1012285362903763};
    for (size_t interval = 1; interval < cuts.size(); ++interval) {
        const double half = (cuts[interval] - cuts[interval - 1]) / 2;
        if (half == 0) {
            continue;
        }
        const double center = cuts[interval - 1] + half;
        for (size_t k = 0; k < nodes.size(); ++k) {
            for (int sign : {-1, 1}) {
                const double u = center + sign * half * nodes[k];
                const double t = h * u;
                const double fold = q0 + u * (linear + u * quadratic);
                const double a = std::max(lo, supportLeft + t * speed);
                const double b = std::min(hi, supportRight + t * speed);
                if (!(a < b && fold >= lo && fold <= hi)) {
                    throw std::domain_error("Strip trajectory leaves its support or travel interval");
                }
                StripSample sample{t, fold, {}};
                for (size_t i = 0; i < 2; ++i) {
                    const double outer = i == 0 ? lo : hi;
                    const double begin = std::max(a, std::min(outer, fold));
                    const double end = std::min(b, std::max(outer, fold));
                    if (begin >= end) {
                        continue;
                    }
                    auto& load = sample.loads[i];
                    load.witness = begin + (end - begin) / 2;
                    load.normal = force * h * half * weights[k] * (end - begin) / (b - a);
                    load.friction = speed == 0 ? 0 : std::copysign(friction * load.normal, speed);
                    const double weight = ((begin - outer) + (end - outer)) / (2 * (fold - outer));
                    load.axialImpulse = load.friction * weight;
                    result.loads[i].normal += load.normal;
                    result.loads[i].friction += load.friction;
                    result.loads[i].axialImpulse += load.axialImpulse;
                }
                result.samples.push_back(sample);
            }
        }
    }
}

// Collinear, uniform-width strip over a horizontal rectangular support.
// The vertical guide carries a prescribed normal force. The support moves
// tangentially and all material points slide in one direction throughout
// this interval. Width cancels in each overlap area fraction.
inline SupportedRemainder supportedRemainder(
        double lo, double hi, double coordinate, double velocity, double mass,
        double supportLeft, double supportRight, double supportSpeed,
        double normalForce, double friction, double duration, int budget) {
    if (!(lo < hi && coordinate >= lo && coordinate <= hi && mass > 0 &&
          duration > 0 && friction >= 0 && normalForce > 0 && supportLeft < supportRight)) {
        throw std::domain_error("Invalid guided strip remainder");
    }
    // Every axial weight is in [0,1], so this bounds every relative speed
    // without taking the sign from one pressure centroid.
    const auto maximumChange = friction * normalForce * duration / mass;
    // With stationary support and no axial load, rest is an equilibrium.
    // Normal pressure alone requires no Coulomb reaction or stop impulse.
    const bool atRest = supportSpeed == 0 && velocity == 0;
    if (!atRest && !(std::abs(supportSpeed) > std::abs(velocity) + maximumChange)) {
        throw std::domain_error("Uncertified sliding direction in remainder");
    }
    double rate = velocity;
    double lastRate = rate;
    double lastResidual = 0;
    for (int update = 1; update <= budget; ++update) {
        const double atEnd = coordinate + duration * (velocity + rate) / 2;
        if (atEnd < lo || atEnd > hi) {
            throw std::domain_error("Separate approach event required");
        }
        SupportedRemainder result{atEnd, rate, 0, {}, update, {}};
        integrateStripLoads(result, lo, hi, coordinate, velocity, supportLeft, supportRight,
                            supportSpeed, normalForce, friction, duration);
        const double total = result.loads[0].axialImpulse + result.loads[1].axialImpulse;
        if (velocity == 0 && ((coordinate == hi && total >= 0) || (coordinate == lo && total <= 0))) {
            result.stopImpulse = -total;
            return result;
        }
        const double residual = mass * (rate - velocity) - total;
        if (std::abs(residual) <= 1e-12) {
            return result;
        }
        const double slope = update == 1 ? mass : (residual - lastResidual) / (rate - lastRate);
        if (!(slope > 0 && std::isfinite(slope))) {
            throw std::domain_error("Invalid remainder impulse slope");
        }
        lastRate = rate;
        lastResidual = residual;
        rate -= residual / slope;
    }
    throw std::domain_error("Moving remainder exhausted update budget");
}
} // namespace material_surface
