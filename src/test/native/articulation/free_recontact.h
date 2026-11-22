#pragma once

#include "free_panel_balance.h"

namespace capture_separation {

struct FreeRecontact {
    validated_flow::Interval fraction;
    validated_flow::Values state;
};

// Locate the first descending zero of one gap on a single stored free panel.
// Earlier cells need a strict positive gap or an analytic departure proof.
inline std::optional<FreeRecontact> firstFreeRecontact(const validated_flow::Values& start,
                                                       const Vector& polynomial, double width,
                                                       std::size_t pivot) {
    using namespace validated_flow;
    const auto count = start.size() / 2;
    if (start.size() != 2 * count || pivot >= count || polynomial.empty() || polynomial.size() % count != 0 ||
        !(std::isfinite(width) && width > 0)) {
        throw std::invalid_argument("Invalid free contact panel");
    }
    const auto velocity = count + pivot;
    const auto at = [&](double t) { return freePanelState(start, polynomial, width, t); };
    struct Cell {
        double left;
        double right;
        unsigned depth;
    };
    std::vector<Cell> pending{{0, 1, 0}};
    for (unsigned work = 0; !pending.empty() && work < 4096; ++work) {
        const auto cell = pending.back();
        pending.pop_back();
        const Interval fraction(cell.left, cell.right);
        const auto box = freePanelState(start, polynomial, width, fraction);
        if (box[pivot].lower > 0) {
            continue;
        }
        const auto left = at(cell.left);
        if (box[velocity].lower > 0 && left[pivot].lower >= 0) {
            continue;
        }
        // Initial contact may depart from zero gap and zero speed. Prove
        // positive acceleration over this complete first cell before advancing.
        if (cell.left == 0 && start[pivot].lower >= 0 && start[velocity].lower >= 0) {
            Interval acceleration;
            Interval jerk;
            const auto range = fraction;
            for (std::size_t degree = polynomial.size() / count; degree-- > 0;) {
                acceleration = acceleration * range + polynomial[degree * count + pivot];
                if (degree > 0) {
                    jerk = jerk * range + Interval(polynomial[degree * count + pivot]) * double(degree);
                }
            }
            if (polynomial[pivot] == 0 && jerk.lower > 0) {
                continue;
            }
            if (acceleration.lower > 0) {
                continue;
            }
        }
        if (box[velocity].upper < 0 && left[pivot].lower > 0) {
            const auto right = at(cell.right);
            if (right[pivot].lower > 0) {
                continue;
            }
            if (right[pivot].upper < 0) {
                double lo = cell.left;
                double hi = cell.right;
                for (unsigned refinement = 0; refinement < 52; ++refinement) {
                    const double mid = lo + .5 * (hi - lo);
                    const auto gap = at(mid)[pivot];
                    if (gap.lower > 0) {
                        lo = mid;
                    } else if (gap.upper < 0) {
                        hi = mid;
                    } else {
                        // A zero can fall exactly at mid. Contract each side
                        // separately only when a strict sign was certified.
                        const double a = lo + .5 * (mid - lo);
                        const double b = mid + .5 * (hi - mid);
                        if (at(a)[pivot].lower <= 0 || at(b)[pivot].upper >= 0) {
                            break;
                        }
                        lo = a;
                        hi = b;
                    }
                }
                return FreeRecontact{{lo, hi}, freePanelState(start, polynomial, width, {lo, hi})};
            }
        }
        if (cell.depth == 32) {
            throw std::runtime_error("Unresolved free contact prefix");
        }
        const double mid = cell.left + .5 * (cell.right - cell.left);
        pending.push_back({mid, cell.right, cell.depth + 1});
        pending.push_back({cell.left, mid, cell.depth + 1});
    }
    if (!pending.empty()) {
        throw std::runtime_error("Unresolved free contact work limit");
    }
    return std::nullopt;
}

} // namespace capture_separation
