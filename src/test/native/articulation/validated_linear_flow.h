#pragma once

#include <algorithm>
#include <array>
#include <cfenv>
#include <cfloat>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

#if defined(__FAST_MATH__) || defined(_M_FP_FAST) || FLT_EVAL_METHOD != 0
#error "Validated flow requires strict binary64 operations"
#endif

namespace validated_flow {

static_assert(std::numeric_limits<double>::is_iec559 && std::numeric_limits<double>::digits == 53);

inline void requireArithmetic() {
    volatile double subnormal = std::numeric_limits<double>::denorm_min();
    volatile double normal = std::numeric_limits<double>::min();
    if (std::fegetround() != FE_TONEAREST || !(subnormal > 0) || normal * .5 == 0) {
        throw std::runtime_error("Validated flow requires round-to-nearest and gradual underflow");
    }
}

class Interval {
    static double outward(double value, double direction) {
        if (!std::isfinite(value)) {
            throw std::runtime_error("Validated flow arithmetic overflow");
        }
        return std::nextafter(value, direction);
    }

public:
    const static inline double infinity = std::numeric_limits<double>::infinity();
    double lower;
    double upper;

    Interval(double point = 0) : Interval(point, point) {}

    Interval(double lower, double upper) : lower(lower), upper(upper) {
        if (!std::isfinite(lower) || !std::isfinite(upper) || lower > upper) {
            throw std::runtime_error("Invalid validated flow enclosure");
        }
    }

    bool zero() const { return lower == 0 && upper == 0; }
    double magnitude() const { return std::max(std::abs(lower), std::abs(upper)); }

    Interval& operator+=(Interval other) {
        return *this = *this + other;
    }

    Interval& operator-=(Interval other) {
        return *this = *this - other;
    }

    friend Interval operator-(Interval value) { return {-value.upper, -value.lower}; }

    friend Interval operator+(Interval a, Interval b) {
        if (a.zero()) {
            return b;
        }
        if (b.zero()) {
            return a;
        }
        return {outward(a.lower + b.lower, -infinity), outward(a.upper + b.upper, infinity)};
    }

    friend Interval operator-(Interval a, Interval b) { return a + (-b); }

    friend Interval operator*(Interval a, Interval b) {
        if (a.zero() || b.zero()) {
            return 0;
        }
        const std::array products{a.lower * b.lower, a.lower * b.upper,
                                  a.upper * b.lower, a.upper * b.upper};
        const auto limits = std::minmax_element(products.begin(), products.end());
        return {outward(*limits.first, -infinity), outward(*limits.second, infinity)};
    }

    friend Interval operator/(Interval a, double divisor) {
        if (!(std::isfinite(divisor) && divisor > 0)) {
            throw std::invalid_argument("Invalid validated flow divisor");
        }
        if (a.zero()) {
            return 0;
        }
        return {outward(a.lower / divisor, -infinity), outward(a.upper / divisor, infinity)};
    }

    friend Interval operator/(Interval a, Interval divisor) {
        if (!(divisor.lower > 0)) {
            throw std::invalid_argument("Validated flow divisor interval must be positive");
        }
        const Interval reciprocal{outward(1 / divisor.upper, -infinity), outward(1 / divisor.lower, infinity)};
        return a * reciprocal;
    }
};

using Values = std::vector<Interval>;

inline double matrixNorm(const Values& matrix, std::size_t size, bool logarithmic = false) {
    double bound = -Interval::infinity;
    for (std::size_t row = 0; row < size; ++row) {
        Interval sum;
        for (std::size_t column = 0; column < size; ++column) {
            const auto element = matrix[row * size + column];
            sum = sum + (logarithmic && row == column ? element : Interval(element.magnitude()));
        }
        bound = std::max(bound, sum.upper);
    }
    return bound;
}

inline Values product(const Values& matrix, const Values& rhs, std::size_t size, std::size_t columns) {
    Values result(size * columns);
    for (std::size_t row = 0; row < size; ++row) {
        for (std::size_t inner = 0; inner < size; ++inner) {
            const auto element = matrix[row * size + inner];
            if (element.zero()) {
                continue;
            }
            for (std::size_t column = 0; column < columns; ++column) {
                auto& value = result[row * columns + column];
                value = value + element * rhs[inner * columns + column];
            }
        }
    }
    return result;
}

// Scale until ||B||_inf <= 1/4, sum the Taylor polynomial, then enclose
// the omitted tail by a geometric bound in the same submultiplicative norm.
inline Values exponential(Values matrix, std::size_t size) {
    int scales = 0;
    double norm = matrixNorm(matrix, size);
    while (norm > .25) {
        for (auto& value : matrix) {
            value = value / 2;
        }
        norm = matrixNorm(matrix, size);
        if (++scales > 32) {
            throw std::runtime_error("Validated flow exponential exceeded scaling budget");
        }
    }
    Values term(size * size);
    for (std::size_t row = 0; row < size; ++row) {
        term[row * size + row] = 1;
    }
    auto sum = term;
    Interval tail = 1;
    constexpr int order = 14;
    for (int index = 1; index <= order; ++index) {
        term = product(term, matrix, size, size);
        for (std::size_t element = 0; element < term.size(); ++element) {
            term[element] = term[element] / index;
            sum[element] = sum[element] + term[element];
        }
        tail = tail * norm / index;
    }
    // Every subsequent term is at most 1/4 of its predecessor.
    const double error = (tail * norm / (order + 1) * 2).upper;
    for (auto& value : sum) {
        value = value + Interval(-error, error);
    }
    while (scales-- > 0) {
        sum = product(sum, sum, size, size);
    }
    return sum;
}

enum class Sign { Nonnegative, Tensile, Unresolved };

struct SignAudit {
    Sign status = Sign::Nonnegative;
    std::size_t cells = 0;
    std::size_t panel = 0;
    double fraction = 0;
    double lower = Interval::infinity;
    double witnessUpper = 0;
    // Contiguous coverage from the initial time, not a count of positive
    // samples. A later tensile witness brackets the first onset of negativity,
    // not necessarily the first zero: a row can touch zero without unloading.
    double certifiedUntil = 0;
    std::size_t certifiedPanel = 0;
    std::size_t witnessRow = std::numeric_limits<std::size_t>::max();
    double witnessRateUpper = Interval::infinity;
    // Diagnostic for the witness row alone, not a new all-row prefix.
    std::optional<std::array<double, 2>> witnessZeroFractions;
    // Physical rates (N/s) throughout the refined witness bracket, if bounded.
    std::optional<std::array<Interval, 2>> refinedCornerRates;
    double otherRowLower = -Interval::infinity;
};

// One constant-coefficient flow x' = A*x + g(s) in normalized panel time.
// All cell anchors descend from the interval initial state, not approximate
// solver nodes. Subdivision changes only the certificate, not the trajectory.
class Panel {
    std::size_t size;
    std::size_t terms;
    Values augmented;
    Values anchor;
    double growth;

    Values transition(double fraction) const {
        auto matrix = augmented;
        for (auto& element : matrix) {
            element = element * fraction;
        }
        return exponential(std::move(matrix), anchor.size());
    }

    Values midpoint(const Values& map, const Values& left, double fraction) const {
        const auto dimension = anchor.size();
        Values state(dimension);
        for (std::size_t row = 0; row < size; ++row) {
            for (std::size_t column = 0; column < dimension; ++column) {
                state[row] = state[row] + map[row * dimension + column] * left[column];
            }
        }
        // Polynomial jet rows are exactly 1,s,s^2,... at the dyadic midpoint.
        // Bound them directly to avoid wrapping on the auxiliary coordinates.
        state[size] = 1;
        for (std::size_t degree = 1; degree < terms; ++degree) {
            state[size + degree] = state[size + degree - 1] * fraction;
        }
        return state;
    }

    static Interval load(const Values& row, Interval constant, const Values& state) {
        for (std::size_t index = 0; index < row.size(); ++index) {
            constant = constant + row[index] * state[index];
        }
        return constant;
    }

    Interval componentRate(std::size_t row, Interval time, const Values& state) const {
        const auto* coefficients = augmented.data() + row * anchor.size();
        Interval rate;
        for (std::size_t degree = terms; degree-- > 0;) {
            rate = rate * time + coefficients[size + degree];
        }
        for (std::size_t column = 0; column < size; ++column) {
            rate = rate + coefficients[column] * state[column];
        }
        return rate;
    }

    // z=x' satisfies z'=A*z+g'. For the infinity logarithmic norm mu,
    // ||exp(A*d)|| <= exp(mu*d). When 0 <= u < 1, exp(u) <= 1/(1-u).
    // This bounds all motion in a cell without interval exponentiation in time.
    double excursion(double left, double right, const Values& start) const {
        const Interval length = Interval(right) - left;
        const double exponent = (Interval(growth) * length).upper;
        if (exponent >= 1) {
            return Interval::infinity;
        }
        const Interval time(left, right);
        const auto dimension = anchor.size();
        double slope = 0;
        double source = 0;
        for (std::size_t row = 0; row < size; ++row) {
            const auto* coefficients = augmented.data() + row * dimension;
            Interval derivative;
            for (std::size_t column = 0; column < dimension; ++column) {
                derivative = derivative + coefficients[column] * start[column];
            }
            slope = std::max(slope, derivative.magnitude());
            Interval differentiated;
            for (std::size_t degree = terms - 1; degree > 0; --degree) {
                differentiated = differentiated * time + coefficients[size + degree] * double(degree);
            }
            source = std::max(source, differentiated.magnitude());
        }
        const double denominator = (Interval(1) - exponent).lower;
        return ((Interval(slope) + length * source) * length / denominator).upper;
    }

public:
    // Matrix and forcing already include the panel width. Coefficients are
    // degree-major and expressed in powers of the normalized panel fraction.
    Panel(const Values& matrix, const Values& initial, const Values& forcing)
        : size(initial.size()), terms(size == 0 ? 0 : forcing.size() / size),
          growth(0) {
        if (size == 0 || terms == 0 || matrix.size() != size * size || forcing.size() != size * terms) {
            throw std::invalid_argument("Invalid validated panel dimensions");
        }
        const auto dimension = size + terms;
        augmented.resize(dimension * dimension);
        anchor = initial;
        anchor.resize(dimension);
        anchor[size] = 1;
        growth = std::max(0., matrixNorm(matrix, size, true));
        for (std::size_t row = 0; row < size; ++row) {
            auto* coefficients = augmented.data() + row * dimension;
            std::copy_n(matrix.data() + row * size, size, coefficients);
            for (std::size_t degree = 0; degree < terms; ++degree) {
                coefficients[size + degree] = forcing[degree * size + row];
            }
        }
        for (std::size_t degree = 1; degree < terms; ++degree) {
            augmented[(size + degree) * dimension + size + degree - 1] = double(degree);
        }
    }

    Values endpoint() const {
        auto map = transition(1);
        auto end = product(map, anchor, anchor.size(), 1);
        end.resize(size);
        return end;
    }

    std::optional<Values> stateRange(double left, double right) const {
        if (!(0 <= left && left <= right && right <= 1)) {
            throw std::invalid_argument("Invalid validated state interval");
        }
        const auto start = left == 0 ? anchor : midpoint(transition(left), anchor, left);
        if (left == right) {
            return Values(start.begin(), start.begin() + size);
        }
        const double travel = excursion(left, right, start);
        if (!std::isfinite(travel)) {
            return std::nullopt;
        }
        Values state(size);
        const Interval motion(-travel, travel);
        for (std::size_t row = 0; row < size; ++row) {
            state[row] = start[row] + motion;
        }
        // Bound each component's derivative over the coarse box, then
        // integrate it from the left endpoint. A fast velocity component
        // must not contribute its excursion directly to position bounds.
        const Interval time(left, right);
        const Interval elapsed(0, (Interval(right) - left).upper);
        Values refined(size);
        for (std::size_t row = 0; row < size; ++row) {
            const auto integrated = start[row] + elapsed * componentRate(row, time, state);
            refined[row] = {std::max(state[row].lower, integrated.lower), std::min(state[row].upper, integrated.upper)};
        }
        return refined;
    }

    // Rates are in normalized panel time. The caller supplies a state box
    // enclosing this entire cell, not just its endpoint.
    Values stateRates(const Values& state, double left, double right) const {
        if (state.size() != size || !(0 <= left && left <= right && right <= 1)) {
            throw std::invalid_argument("Invalid validated state rate interval");
        }
        const Interval time(left, right);
        Values rates(size);
        for (std::size_t row = 0; row < size; ++row) {
            rates[row] = componentRate(row, time, state);
        }
        return rates;
    }

    Interval loadAt(const Values& row, Interval constant, double fraction) const {
        if (row.size() != size || !(0 <= fraction && fraction <= 1)) {
            throw std::invalid_argument("Invalid validated reaction load sample");
        }
        return load(row, constant, fraction == 0 ? anchor : midpoint(transition(fraction), anchor, fraction));
    }

    std::optional<Interval> loadRange(const Values& row, Interval constant, double left, double right) const {
        if (row.size() != size || !(0 <= left && left <= right && right <= 1)) {
            throw std::invalid_argument("Invalid validated reaction load interval");
        }
        const auto start = left == 0 ? anchor : midpoint(transition(left), anchor, left);
        const auto value = load(row, constant, start);
        if (left == right) {
            return value;
        }
        const double travel = excursion(left, right, start);
        if (!std::isfinite(travel)) {
            return std::nullopt;
        }
        Interval rowNorm;
        for (const auto& coefficient : row) {
            rowNorm = rowNorm + coefficient.magnitude();
        }
        return value + rowNorm * Interval(-travel, travel);
    }

    // Range of d(row*x)/ds with s the normalized panel time. As with
    // the sign audit, this encloses the stored flow, not a different solution.
    std::optional<Interval> rateRange(const Values& row, double left, double right) const {
        if (row.size() != size || !(0 <= left && left <= right && right <= 1)) {
            throw std::invalid_argument("Invalid validated reaction rate interval");
        }
        const auto start = left == 0 ? anchor : midpoint(transition(left), anchor, left);
        const double travel = excursion(left, right, start);
        if (!std::isfinite(travel)) {
            return std::nullopt;
        }
        const Interval time(left, right);
        const Interval motion(-travel, travel);
        Values state(size);
        for (std::size_t index = 0; index < size; ++index) {
            state[index] = start[index] + motion;
        }
        Interval rate;
        for (std::size_t index = 0; index < size; ++index) {
            if (row[index].zero()) {
                continue;
            }
            rate = rate + row[index] * componentRate(index, time, state);
        }
        return rate;
    }

    double rateUpper(const Values& row, double left, double right) const {
        const auto range = rateRange(row, left, right);
        return range ? range->upper : Interval::infinity;
    }

    // This work cap is for the read-only certificate, not the physical solve.
    SignAudit audit(const std::vector<Values>& rows, Interval constant, unsigned maxDepth = 20) const {
        struct Cell {
            double left;
            double right;
            unsigned depth;
            Values state;
        };
        // Keep dyadic boundaries exactly representable and working storage bounded.
        if (maxDepth > 20 || rows.empty()) {
            throw std::invalid_argument("Invalid validated reaction audit dimensions");
        }
        std::vector<Interval> rowNorms;
        rowNorms.reserve(rows.size());
        for (const auto& row : rows) {
            if (row.size() != size) {
                throw std::invalid_argument("Invalid validated reaction row dimensions");
            }
            Interval norm;
            for (const auto& coefficient : row) {
                norm = norm + coefficient.magnitude();
            }
            rowNorms.push_back(norm);
        }
        std::vector<Values> halfSteps(maxDepth);
        std::vector<Cell> pending{{0, 1, 0, anchor}};
        SignAudit result;
        constexpr std::size_t workCap = 8192;
        for (std::size_t evaluated = 0; !pending.empty() && evaluated < workCap; ++evaluated) {
            auto cell = std::move(pending.back());
            pending.pop_back();
            const double travel = excursion(cell.left, cell.right, cell.state);
            double lowest = Interval::infinity;
            for (std::size_t index = 0; index < rows.size(); ++index) {
                const auto start = load(rows[index], constant, cell.state);
                if (start.upper < 0) {
                    result.status = Sign::Tensile;
                    result.fraction = cell.left;
                    result.lower = start.lower;
                    result.witnessUpper = start.upper;
                    result.witnessRow = index;
                    return result;
                }
                const double lower = std::isfinite(travel) ? (start - rowNorms[index] * travel).lower
                                                           : -Interval::infinity;
                lowest = std::min(lowest, lower);
            }
            if (lowest >= 0) {
                ++result.cells;
                result.lower = std::min(result.lower, lowest);
                if (result.status == Sign::Nonnegative) {
                    result.certifiedUntil = cell.right;
                }
                continue;
            }
            if (cell.depth == maxDepth) {
                if (result.status == Sign::Nonnegative) {
                    result.fraction = cell.left;
                }
                result.status = Sign::Unresolved;
                result.lower = std::min(result.lower, lowest);
                continue;
            }
            const double middle = (cell.left + cell.right) * .5;
            // The augmented system is autonomous, including its polynomial
            // jet. At a fixed dyadic depth the same half-width map applies to
            // every parent, regardless of its starting fraction.
            auto& halfStep = halfSteps[cell.depth];
            if (halfStep.empty()) {
                halfStep = transition(middle - cell.left);
            }
            pending.push_back({middle, cell.right, cell.depth + 1, midpoint(halfStep, cell.state, middle)});
            pending.push_back({cell.left, middle, cell.depth + 1, std::move(cell.state)});
        }
        if (!pending.empty() && result.status == Sign::Nonnegative) {
            result.status = Sign::Unresolved;
            result.fraction = result.certifiedUntil;
            result.lower = -Interval::infinity;
        }
        // A last cell can contain the crossing even when all tested left
        // endpoints are compressive. A negative final value is still a witness.
        if (result.status == Sign::Unresolved) {
            const auto end = endpoint();
            for (std::size_t index = 0; index < rows.size(); ++index) {
                const auto value = load(rows[index], constant, end);
                if (value.upper < 0) {
                    result.status = Sign::Tensile;
                    result.fraction = 1;
                    result.lower = value.lower;
                    result.witnessUpper = value.upper;
                    result.witnessRow = index;
                    break;
                }
            }
        }
        return result;
    }
};

} // namespace validated_flow
