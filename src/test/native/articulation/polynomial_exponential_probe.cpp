#include "polynomial_exponential.h"
#include "hermite_exponential_path.h"

#include <cstdio>
#include <iostream>
#include <iomanip>
#include <string>

namespace {

using polynomial_exponential::transition;

std::vector<double> apply(const std::vector<double>& map, std::size_t rows,
                          const std::vector<double>& input) {
    if (map.size() != rows * input.size()) {
        throw std::runtime_error("Transition probe dimensions do not match");
    }
    std::vector<double> result(rows, 0);
    for (std::size_t row = 0; row < rows; ++row) {
        for (std::size_t column = 0; column < input.size(); ++column) {
            result[row] += map[row * input.size() + column] * input[column];
        }
    }
    return result;
}

double error(const std::vector<double>& value, const std::vector<double>& expected) {
    double maximum = 0;
    for (std::size_t i = 0; i < expected.size(); ++i) {
        maximum = std::max(maximum, std::abs(value[i] - expected[i]));
    }
    return maximum;
}

void analyticControls() {
    constexpr double width = 1. / 60;
    const std::vector<double> free{0, 1, 0, 0, 0, 0, 0, 0, 0};
    const std::vector<double> coefficients{-9, 3, 2, -4, 7, -5};
    std::vector<double> initial{.1, -1, 1};
    initial.insert(initial.end(), coefficients.begin(), coefficients.end());
    double polynomialError = 0;
    for (double fraction : {0., .01, .19, .875, 1.}) {
        const auto value = apply(transition(free, 3, width, fraction, coefficients.size()), 3, initial);
        double position = .1 - width * fraction;
        double speed = -1;
        for (std::size_t degree = 0; degree < coefficients.size(); ++degree) {
            speed += width * coefficients[degree] * std::pow(fraction, degree + 1) / (degree + 1);
            position += width * width * coefficients[degree] * std::pow(fraction, degree + 2) /
                        ((degree + 1) * (degree + 2));
        }
        polynomialError = std::max(polynomialError, error(value, {position, speed, 1}));
    }

    constexpr double decay = 3414841.716120027;
    auto damped = free;
    damped[4] = -decay;
    double stiffError = 0;
    for (double fraction : {1e-8, 1e-5, .25, 1.}) {
        constexpr double force = -9.81;
        const double time = width * fraction;
        const double equilibrium = force / decay;
        const double transient = -1 - equilibrium;
        const double position = .1 + equilibrium * time - transient * std::expm1(-decay * time) / decay;
        const double speed = equilibrium + transient * std::exp(-decay * time);
        const auto value = apply(transition(damped, 3, width, fraction, 1), 3, {.1, -1, 1, force});
        stiffError = std::max(stiffError, error(value, {position, speed, 1}));
    }

    // Two bodies coupled by a spring. The center moves freely and their
    // relative displacement is a cosine at omega; the generator is singular.
    constexpr double omega = 1200;
    const double k = .5 * omega * omega;
    const std::vector<double> coupled{
        0, 0, 1, 0, 0,
        0, 0, 0, 1, 0,
        -k, k, 0, 0, 0,
        k, -k, 0, 0, 0,
        0, 0, 0, 0, 0,
    };
    double coupledError = 0;
    for (double fraction : {0., .01, .5, 1.}) {
        const double time = width * fraction;
        const double center = .2 * time;
        const double offset = .001 * std::cos(omega * time);
        const double speed = -.001 * omega * std::sin(omega * time);
        const auto value = apply(transition(coupled, 5, width, fraction, 1), 5,
                                 {.001, -.001, .2, .2, 1, 0, 0});
        coupledError = std::max(coupledError,
                                error(value, {center + offset, center - offset, .2 + speed, .2 - speed, 1}));
    }
    std::printf("polynomial_exponential polynomialError=%.17g stiffError=%.17g coupledError=%.17g\n",
                polynomialError, stiffError, coupledError);
    if (std::max({polynomialError, stiffError, coupledError}) > 1e-12) {
        throw std::runtime_error("Polynomial exponential analytic control failed");
    }

    try {
        transition(free, 3, width, -1., 1);
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("Polynomial exponential accepted a negative sample fraction");
}

void transitionRecords() {
    // One reviewed text format for the independent NumPy reference runner.
    std::size_t size = 0;
    std::size_t terms = 0;
    double width = 0;
    double fraction = 0;
    while (std::cin >> size >> terms >> width >> fraction) {
        if (size < 3 || size > 129) {
            throw std::runtime_error("Invalid transition probe size");
        }
        std::vector<double> generator(size * size);
        for (double& value : generator) {
            if (!(std::cin >> value)) {
                throw std::runtime_error("Incomplete transition probe input");
            }
        }
        const auto map = transition(generator, size, width, fraction, terms);
        for (std::size_t index = 0; index < map.size(); ++index) {
            std::printf(index == 0 ? "%.17g" : " %.17g", map[index]);
        }
        std::printf("\n");
    }
    if (!std::cin.eof()) {
        throw std::runtime_error("Invalid transition probe input");
    }
}

void hermiteControls() {
    using namespace polynomial_exponential;
    constexpr double width = 1. / 60;
    const Vector times{0, .01 * width, .07 * width, .19 * width, .52 * width, .75 * width, width};
    const HermitePath path({0, 1, 0, 0, 0, 0, 0, 0, 0}, {.1, -1, 1}, times);
    const Vector polynomial{-9, 3, 2, -4, 7, -5};
    Samples force;
    Samples slope;
    for (double time : times) {
        const double fraction = time / width;
        double value = polynomial[0];
        double derivative = 0;
        for (std::size_t degree = 1; degree < polynomial.size(); ++degree) {
            value += polynomial[degree] * std::pow(fraction, degree);
            derivative += degree * polynomial[degree] * std::pow(fraction, degree - 1) / width;
        }
        force.push_back({value});
        slope.push_back({derivative});
    }
    const auto trial = path.evaluate(force, slope);
    auto queries = times;
    for (std::size_t index = 1; index < times.size(); ++index) {
        queries.push_back(.5 * (times[index - 1] + times[index]));
    }
    double stateError = 0;
    double rateError = 0;
    for (double time : queries) {
        const double fraction = time / width;
        double position = .1 - time;
        double speed = -1;
        double acceleration = 0;
        for (std::size_t degree = 0; degree < polynomial.size(); ++degree) {
            acceleration += polynomial[degree] * std::pow(fraction, degree);
            speed += width * polynomial[degree] * std::pow(fraction, degree + 1) / (degree + 1);
            position += width * width * polynomial[degree] * std::pow(fraction, degree + 2) /
                        ((degree + 1) * (degree + 2));
        }
        const auto actual = path.sample(trial, time);
        stateError = std::max(stateError, error(actual.state, {position, speed, 1}));
        rateError = std::max(rateError, error(actual.rate, {speed, acceleration, 0}));
    }
    std::printf("hermite_path stateError=%.17g rateError=%.17g samples=%zu\n",
                stateError, rateError, queries.size());
    if (std::max(stateError, rateError) > 1e-12) {
        throw std::runtime_error("Hermite analytic control failed");
    }
    slope.pop_back();
    try {
        path.evaluate(force, slope);
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("Hermite evaluation accepted incomplete forcing");
}

void hermiteRecords() {
    using namespace polynomial_exponential;
    std::size_t size = 0;
    std::size_t nodeCount = 0;
    std::size_t queryCount = 0;
    if (!(std::cin >> size >> nodeCount >> queryCount) || size < 3 || size > 129 ||
        nodeCount < 3 || nodeCount > 10000 || queryCount > 10000) {
        throw std::runtime_error("Invalid Hermite record dimensions");
    }
    const auto read = [](std::size_t count) {
        Vector values(count);
        for (double& value : values) {
            if (!(std::cin >> value)) {
                throw std::runtime_error("Incomplete Hermite record input");
            }
        }
        return values;
    };
    auto generator = read(size * size);
    auto initial = read(size);
    auto times = read(nodeCount);
    Samples defects;
    Samples slopes;
    for (std::size_t node = 0; node < nodeCount; ++node) {
        defects.push_back(read(size / 2));
        slopes.push_back(read(size / 2));
    }
    const auto queries = read(queryCount);
    const HermitePath path(std::move(generator), std::move(initial), std::move(times));
    const auto trial = path.evaluate(defects, slopes);
    std::cout << std::setprecision(17);
    for (double time : queries) {
        const auto sample = path.sample(trial, time);
        for (double value : sample.state) {
            std::cout << value << ' ';
        }
        for (double value : sample.rate) {
            std::cout << value << ' ';
        }
        std::cout << '\n';
    }
}

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "transition-records") {
            transitionRecords();
        } else if (argc == 2 && std::string(argv[1]) == "hermite-records") {
            hermiteRecords();
        } else if (argc == 2 && std::string(argv[1]) == "hermite-controls") {
            hermiteControls();
        } else if (argc == 1) {
            analyticControls();
        } else {
            throw std::invalid_argument("Unknown polynomial exponential probe mode");
        }
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
