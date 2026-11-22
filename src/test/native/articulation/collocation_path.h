// Conservative enclosures of a computed Gauss collocation trajectory. This
// audits the continuous polynomial path; it does not advance physical substeps.
// Interval arithmetic rounds outward and rejects unresolved boundary cells.
#pragma once

#include "gauss_tableau.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <vector>

namespace collocation_path {

struct Interval {
    double lower = 0;
    double upper = 0;

    Interval() = default;
    Interval(double value) : lower(value), upper(value) {}
    Interval(double low, double high) : lower(low), upper(high) {}

    static double down(double value) {
        return std::nextafter(value, -std::numeric_limits<double>::infinity());
    }

    static double up(double value) {
        return std::nextafter(value, std::numeric_limits<double>::infinity());
    }

    Interval& operator+=(const Interval& other) {
        lower = down(lower + other.lower);
        upper = up(upper + other.upper);
        return *this;
    }

    Interval& operator-=(const Interval& other) {
        lower = down(lower - other.upper);
        upper = up(upper - other.lower);
        return *this;
    }
};

inline Interval operator+(Interval left, const Interval& right) {
    return left += right;
}

inline Interval operator-(Interval left, const Interval& right) {
    return left -= right;
}

inline Interval operator-(const Interval& value) {
    return {-value.upper, -value.lower};
}

inline Interval operator*(const Interval& left, const Interval& right) {
    const std::array<double, 4> products = {left.lower * right.lower, left.lower * right.upper,
                                           left.upper * right.lower, left.upper * right.upper};
    return {Interval::down(*std::min_element(products.begin(), products.end())),
            Interval::up(*std::max_element(products.begin(), products.end()))};
}

inline Interval operator/(const Interval& value, double denominator) {
    if (denominator == 0 || !std::isfinite(denominator)) {
        throw std::invalid_argument("Finite nonzero interval divisor required");
    }
    const double a = value.lower / denominator;
    const double b = value.upper / denominator;
    return {Interval::down(std::min(a, b)), Interval::up(std::max(a, b))};
}

inline Interval sin(const Interval& angle) {
    constexpr double pi = 3.141592653589793238462643383279502884;
    if (!std::isfinite(angle.lower) || !std::isfinite(angle.upper) ||
        angle.upper - angle.lower >= 2 * pi ||
        std::max(std::abs(angle.lower), std::abs(angle.upper)) > 1e6) {
        return {-1, 1};
    }
    double low = std::min(std::sin(angle.lower), std::sin(angle.upper));
    double high = std::max(std::sin(angle.lower), std::sin(angle.upper));
    if (std::ceil((angle.lower - pi / 2) / (2 * pi)) <=
        std::floor((angle.upper - pi / 2) / (2 * pi))) {
        high = 1;
    }
    if (std::ceil((angle.lower + pi / 2) / (2 * pi)) <=
        std::floor((angle.upper + pi / 2) / (2 * pi))) {
        low = -1;
    }
    // libm is not specified as correctly rounded. Reserve a conservative
    // absolute allowance in addition to outward arithmetic rounding.
    return {std::max(-1., Interval::down(low - 8e-15)),
            std::min(1., Interval::up(high + 8e-15))};
}

inline Interval cos(const Interval& angle) {
    constexpr double halfPi = 1.570796326794896619231321691639751442;
    return sin(angle + Interval(halfPi));
}

// Preserve the common time variable through coordinate and geometry algebra.
// A natural interval evaluation of two correlated coordinates cannot cancel
// their motion. Coefficient-wise Taylor arithmetic can, while all truncated
// terms and roundoff remain enclosed by an explicit interval remainder.
struct Enclosure {
    static constexpr int degree = director_planar::GaussTableau::stages;
    std::array<Interval, degree + 1> coefficient{};
    Interval remainder;

    Enclosure() = default;
    Enclosure(double value) {
        coefficient[0] = Interval(value);
    }
    Enclosure(Interval value) {
        coefficient[0] = value;
    }

    static Interval powerRange(int power) {
        return power == 0 ? Interval(1) : power % 2 == 0 ? Interval(0, 1) : Interval(-1, 1);
    }

    Interval polynomialRange() const {
        auto value = coefficient[0];
        for (int power = 1; power <= degree; ++power) {
            value += coefficient[power] * powerRange(power);
        }
        return value;
    }

    Interval range() const {
        return polynomialRange() + remainder;
    }

    Enclosure& operator+=(const Enclosure& other) {
        for (int power = 0; power <= degree; ++power) {
            coefficient[power] += other.coefficient[power];
        }
        remainder += other.remainder;
        return *this;
    }

    Enclosure& operator-=(const Enclosure& other) {
        for (int power = 0; power <= degree; ++power) {
            coefficient[power] -= other.coefficient[power];
        }
        remainder -= other.remainder;
        return *this;
    }
};

inline Enclosure operator+(Enclosure left, const Enclosure& right) {
    return left += right;
}

inline Enclosure operator-(Enclosure left, const Enclosure& right) {
    return left -= right;
}

inline Enclosure operator-(const Enclosure& value) {
    Enclosure result;
    return result -= value;
}

inline Enclosure operator*(const Enclosure& left, const Enclosure& right) {
    Enclosure result;
    result.remainder = left.remainder * right.polynomialRange() +
                       right.remainder * left.polynomialRange() + left.remainder * right.remainder;
    for (int first = 0; first <= Enclosure::degree; ++first) {
        for (int second = 0; second <= Enclosure::degree; ++second) {
            const auto product = left.coefficient[first] * right.coefficient[second];
            const int power = first + second;
            if (power <= Enclosure::degree) {
                result.coefficient[power] += product;
            } else {
                result.remainder += product * Enclosure::powerRange(power);
            }
        }
    }
    return result;
}

inline Enclosure operator/(const Enclosure& value, double denominator) {
    Enclosure result;
    for (int power = 0; power <= Enclosure::degree; ++power) {
        result.coefficient[power] = value.coefficient[power] / denominator;
    }
    result.remainder = value.remainder / denominator;
    return result;
}

inline Enclosure trigonometric(const Enclosure& value, bool cosine) {
    const double center = .5 * (value.coefficient[0].lower + value.coefficient[0].upper);
    const auto delta = value - Enclosure(center);
    auto power = Enclosure(1);
    Enclosure result;
    const auto sine = sin(Interval(center));
    const auto cosValue = cos(Interval(center));
    double factorial = 1;
    for (int degree = 0; degree <= Enclosure::degree; ++degree) {
        const int derivative = (degree + (cosine ? 1 : 0)) % 4;
        const auto factor = derivative == 0 ? sine : derivative == 1 ? cosValue
                                                       : derivative == 2 ? -sine : -cosValue;
        result += power * Enclosure(factor / factorial);
        power = power * delta;
        factorial *= degree + 1;
    }
    const auto range = delta.range();
    const double radius = std::max(std::abs(range.lower), std::abs(range.upper));
    double remainder = 1;
    for (int degree = 1; degree <= Enclosure::degree + 1; ++degree) {
        remainder = Interval::up(Interval::up(remainder * radius) / degree);
    }
    result.remainder += Interval(-remainder, remainder);
    return result;
}

inline Enclosure sin(const Enclosure& angle) {
    return trigonometric(angle, false);
}

inline Enclosure cos(const Enclosure& angle) {
    return trigonometric(angle, true);
}

// Coefficient reconstruction has cancellation even for an exactly linear rate.
// Enclose its arithmetic in the wider native type, then outward-convert once.
// On platforms where long double equals double this remains safe but may be
// inconclusive; that platform requires separate precision/performance evidence.
struct CoefficientInterval {
    long double lower = 0;
    long double upper = 0;

    CoefficientInterval() = default;
    CoefficientInterval(long double value) : lower(value), upper(value) {}
    CoefficientInterval(long double low, long double high) : lower(low), upper(high) {}

    static long double down(long double value) {
        return std::nextafter(value, -std::numeric_limits<long double>::infinity());
    }

    static long double up(long double value) {
        return std::nextafter(value, std::numeric_limits<long double>::infinity());
    }

    CoefficientInterval& operator+=(const CoefficientInterval& other) {
        lower = down(lower + other.lower);
        upper = up(upper + other.upper);
        return *this;
    }

    Interval narrow() const {
        return {Interval::down(static_cast<double>(lower)),
                Interval::up(static_cast<double>(upper))};
    }
};

inline CoefficientInterval operator-(const CoefficientInterval& left,
                                      const CoefficientInterval& right) {
    return {CoefficientInterval::down(left.lower - right.upper),
            CoefficientInterval::up(left.upper - right.lower)};
}

inline CoefficientInterval operator*(const CoefficientInterval& left,
                                      const CoefficientInterval& right) {
    const std::array<long double, 4> products = {
        left.lower * right.lower, left.lower * right.upper,
        left.upper * right.lower, left.upper * right.upper
    };
    return {CoefficientInterval::down(*std::min_element(products.begin(), products.end())),
            CoefficientInterval::up(*std::max_element(products.begin(), products.end()))};
}

inline CoefficientInterval operator/(const CoefficientInterval& value,
                                      const CoefficientInterval& divisor) {
    if (divisor.lower <= 0 && divisor.upper >= 0) {
        throw std::invalid_argument("Coefficient interval divisor contains zero");
    }
    return value * CoefficientInterval(CoefficientInterval::down(1 / divisor.upper),
                                       CoefficientInterval::up(1 / divisor.lower));
}

class Polynomial {
    static constexpr int degree = director_planar::GaussTableau::stages;
    std::vector<std::array<Interval, degree + 1>> coefficients;

public:
    template <class Evaluations>
    Polynomial(const std::vector<double>& start, const Evaluations& stages, double duration)
        : coefficients(start.size()) {
        const director_planar::GaussTableau table;
        std::vector<std::array<CoefficientInterval, degree + 1>> wide(start.size());
        for (size_t component = 0; component < start.size(); ++component) {
            wide[component][0] = CoefficientInterval(start[component]);
        }
        for (int stage = 0; stage < degree; ++stage) {
            std::array<CoefficientInterval, degree> basis{};
            basis[0] = CoefficientInterval(1);
            int order = 0;
            for (int other = 0; other < degree; ++other) {
                if (other == stage) {
                    continue;
                }
                std::array<CoefficientInterval, degree> next{};
                const auto denominator = CoefficientInterval(table.nodes[stage]) -
                                         CoefficientInterval(table.nodes[other]);
                for (int power = 0; power <= order; ++power) {
                    next[power] += basis[power] * CoefficientInterval(-table.nodes[other]) / denominator;
                    next[power + 1] += basis[power] / denominator;
                }
                basis = next;
                ++order;
            }
            for (size_t component = 0; component < start.size(); ++component) {
                for (int power = 0; power < degree; ++power) {
                    wide[component][power + 1] += basis[power] * CoefficientInterval(duration) *
                        CoefficientInterval(stages[stage].rate[component]) / CoefficientInterval(power + 1);
                }
            }
        }
        for (size_t component = 0; component < start.size(); ++component) {
            for (int power = 0; power <= degree; ++power) {
                coefficients[component][power] = wide[component][power].narrow();
            }
        }
    }

    std::vector<Interval> bounds(double lower, double upper) const {
        std::vector<Interval> result(coefficients.size());
        const Interval time(lower, upper);
        for (size_t component = 0; component < result.size(); ++component) {
            auto value = coefficients[component][degree];
            for (int power = degree; power-- > 0;) {
                value = value * time + coefficients[component][power];
            }
            result[component] = value;
        }
        return result;
    }

    std::vector<Enclosure> enclosures(double lower, double upper) const {
        std::vector<Enclosure> result(coefficients.size());
        Enclosure time(.5 * (lower + upper));
        time.coefficient[1] = Interval(.5 * (upper - lower));
        for (size_t component = 0; component < result.size(); ++component) {
            auto value = Enclosure(coefficients[component][degree]);
            for (int power = degree; power-- > 0;) {
                value = value * time + Enclosure(coefficients[component][power]);
            }
            result[component] = value;
        }
        return result;
    }

    template <class Gaps>
    size_t requireNonpenetration(Gaps gaps, double tolerance) const {
        struct Cell {
            double lower;
            double upper;
            int depth;
        };
        std::vector<Cell> pending = {{0, 1, 0}};
        size_t cells = 0;
        while (!pending.empty()) {
            const auto cell = pending.back();
            pending.pop_back();
            if (++cells > 65536) {
                throw std::runtime_error("Collocation path bound exceeded its audit work budget");
            }
            const auto models = gaps(enclosures(cell.lower, cell.upper));
            std::vector<Interval> values;
            for (const auto& model : models) {
                values.push_back(model.range());
            }
            if (std::getenv("SPARK_PATH_TRACE") && (cells < 8 || cells == 65536)) {
                std::fprintf(stderr, "path_bound cell=%zu depth=%d lower=%.17g upper=%.17g gaps=",
                             cells, cell.depth, cell.lower, cell.upper);
                for (const auto& gap : values) {
                    std::fprintf(stderr, " [%.17g,%.17g]", gap.lower, gap.upper);
                }
                std::fprintf(stderr, "\n");
            }
            bool enclosed = true;
            for (const auto& gap : values) {
                if (!std::isfinite(gap.lower) || !std::isfinite(gap.upper) || gap.upper < -tolerance) {
                    throw std::runtime_error("Collocation path crosses the physical contact boundary");
                }
                enclosed = enclosed && gap.lower >= -tolerance;
            }
            if (enclosed) {
                continue;
            }
            // A point interval can prove a violation without waiting for a
            // depth-first traversal to pass a near-boundary root. This is a
            // rejection witness only; acceptance still requires full enclosures.
            const double middle = .5 * (cell.lower + cell.upper);
            const auto midpoint = gaps(enclosures(middle, middle));
            for (const auto& value : midpoint) {
                if (value.range().upper < -tolerance) {
                    throw std::runtime_error("Collocation path crosses the physical contact boundary");
                }
            }
            if (cell.depth == 20) {
                throw std::runtime_error("Collocation path boundary enclosure unresolved");
            }
            pending.push_back({middle, cell.upper, cell.depth + 1});
            pending.push_back({cell.lower, middle, cell.depth + 1});
        }
        return cells;
    }
};

} // namespace collocation_path
