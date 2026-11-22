#include "phase_block_factor.h"
#include <algorithm>
#include <cfloat>
#include <cfenv>
#include <cmath>
#include <exception>

namespace material_surface {
namespace {
// The mode is thread-local. All exits, including singular factors and
// allocation failures, restore the caller's round-to-nearest environment.
class UpwardRounding {
    bool enabled = false;
#if defined(__GNUC__) && LDBL_MANT_DIG == 64 && (defined(__x86_64__) || defined(__i386__))
    unsigned short previousControl;

    static unsigned short controlWord() {
        unsigned short word;
        asm volatile("fnstcw %0" : "=m"(word));
        return word;
    }

    static void setControlWord(unsigned short word) {
        asm volatile("fldcw %0" : : "m"(word) : "memory");
    }
#endif

public:
    UpwardRounding() {
        if (std::fegetround() != FE_TONEAREST) {
            return;
        }
#if defined(__GNUC__) && LDBL_MANT_DIG == 64 && (defined(__x86_64__) || defined(__i386__))
        previousControl = controlWord();
#endif
        enabled = std::fesetround(FE_UPWARD) == 0;
#if defined(__GNUC__) && LDBL_MANT_DIG == 64 && (defined(__x86_64__) || defined(__i386__))
        if (enabled) {
            // Windows JVM threads can have x87 precision control set to 53 bits.
            // Use the full significand of the compiler's extended long double.
            constexpr unsigned short extendedPrecision = 0x0300;
            setControlWord(controlWord() | extendedPrecision);
        }
#endif
    }

    bool active() const { return enabled; }
    void restore() {
        if (!enabled) {
            return;
        }
        if (std::fesetround(FE_TONEAREST) != 0) {
            std::terminate();
        }
#if defined(__GNUC__) && LDBL_MANT_DIG == 64 && (defined(__x86_64__) || defined(__i386__))
        setControlWord(previousControl);
#endif
        enabled = false;
    }
    ~UpwardRounding() { restore(); }
};

struct Interval {
    long double lower;
    long double upper;
    Interval(long double point) : lower(point), upper(point) {}
    Interval(long double low, long double high) : lower(low), upper(high) {}
};

// Under upward rounding, -ceil(-x) supplies the opposite endpoint.
// In elimination each divisor is a previously verified positive pivot.
Interval operator/(Interval a, Interval b) {
    const auto lowDivisor = a.lower < 0 ? b.lower : b.upper;
    const auto highDivisor = a.upper < 0 ? b.upper : b.lower;
    return {-((-a.lower) / lowDivisor), a.upper / highDivisor};
}

Interval subtractProduct(Interval x, Interval a, Interval b) {
    long double negLow = -INFINITY;
    long double high = -INFINITY;
    for (const auto left : {a.lower, a.upper}) {
        for (const auto right : {b.lower, b.upper}) {
            negLow = std::max(negLow, std::fma(left, right, -x.lower));
            high = std::max(high, std::fma(-left, right, x.upper));
        }
    }
    return {-negLow, high};
}
} // namespace

// Enclose the solution using outward-rounded Gaussian elimination. An
// interval may straddle one binary64 rounding boundary. Its midpoint rounds
// within one representable step of the correctly rounded solution. The
// caller still checks every original equation and impulse bound.
std::optional<std::vector<double>> enclosedPhaseSolution(const std::vector<double>& coefficients,
                                                         const std::vector<double>& rhs) {
    // Convert both endpoints to binary64 only after restoring nearest rounding.
    UpwardRounding rounding;
    if (!rounding.active()) {
        return std::nullopt;
    }
    const size_t n = rhs.size();
    std::vector<Interval> matrix(coefficients.begin(), coefficients.end());
    std::vector<Interval> values(rhs.begin(), rhs.end());
    auto zero = [](const Interval& a) { return a.lower == 0 && a.upper == 0; };
    for (size_t i = 0; i < n; ++i) {
        const auto pivot = matrix[i * n + i];
        if (!(pivot.lower > 0)) {
            return std::nullopt;
        }
        for (size_t j = i + 1; j < n; ++j) {
            if (zero(matrix[j * n + i])) {
                continue;
            }
            const auto ratio = matrix[j * n + i] / pivot;
            for (size_t k = i + 1; k < n; ++k) {
                if (!zero(matrix[i * n + k])) {
                    matrix[j * n + k] = subtractProduct(matrix[j * n + k], ratio, matrix[i * n + k]);
                }
            }
            if (!zero(values[i])) {
                values[j] = subtractProduct(values[j], ratio, values[i]);
            }
        }
    }

    for (size_t i = n; i-- > 0;) {
        for (size_t j = i + 1; j < n; ++j) {
            if (!zero(matrix[i * n + j]) && !zero(values[j])) {
                values[i] = subtractProduct(values[i], matrix[i * n + j], values[j]);
            }
        }
        if (!zero(values[i])) {
            values[i] = values[i] / matrix[i * n + i];
        }
    }
    rounding.restore();
    std::vector<double> solution(n);
    for (size_t i = 0; i < n; ++i) {
        const auto& interval = values[i];
        const auto low = static_cast<double>(interval.lower);
        const auto high = static_cast<double>(interval.upper);
        if (!std::isfinite(low) || !std::isfinite(high) ||
            (low != high && std::nextafter(low, high) != high)) {
            return std::nullopt;
        }
        const auto midpoint = interval.lower + (interval.upper - interval.lower) / 2;
        solution[i] = low == high ? low : static_cast<double>(midpoint);
    }
    return solution;
}
} // namespace material_surface
