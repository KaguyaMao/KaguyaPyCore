#pragma once

#include "capture_exponential_field.h"
#include "hermite_exponential_path.h"

#include <iomanip>
#include <ostream>

namespace capture_separation {

// Diagnostic records for independent audits, not a world input or state API.
inline void writeContinuation(std::ostream& output, const Vector& initial,
                              const ExponentialField& field, const Vector& times,
                              const polynomial_exponential::NonlinearPath& trial,
                              bool includeGrid) {
    const auto write = [&output](const Vector& values) {
        for (double value : values) {
            output << value << ' ';
        }
        output << '\n';
    };
    output << std::setprecision(17) << initial.size() << ' ' << trial.changes.size()
           << ' ' << trial.fixedPointDefect;
    if (includeGrid) {
        output << ' ' << times.size();
    }
    output << '\n';
    if (includeGrid) {
        write(times);
    }
    write(initial);
    write(field.frozenGenerator());
    write(trial.changes);
    for (const auto& node : trial.values.nodes) {
        write(node);
    }
    for (const auto& polynomial : trial.values.coefficients) {
        write(polynomial);
    }
    for (const auto& node : trial.values.nodes) {
        const auto [value, slope] = field.valueAndSlope(node);
        write(value);
        write(slope);
    }
}

} // namespace capture_separation
