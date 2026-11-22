#pragma once

#include <optional>
#include <vector>

namespace material_surface {
std::optional<std::vector<double>> enclosedPhaseSolution(const std::vector<double>& coefficients,
                                                         const std::vector<double>& rhs);
} // namespace material_surface
