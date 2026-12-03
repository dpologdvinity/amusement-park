/**
 * @file test_plans.cpp
 * @brief Analytic plan curves for the trackgen tests (see test_plans.hpp).
 */
#include "support/test_plans.hpp"

#include <cmath>
#include <cstddef>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace coaster::test {

trackgen::PlanCurve plan_circle(double radius) {
    if (!(radius > 0.0) || !std::isfinite(radius)) {
        throw std::invalid_argument("plan_circle: radius must be positive and finite");
    }
    // The heading is Σ cᵢ·Bᵢ(σ) + 2π·turns·σ/length: zero coefficients and one turn give the
    // constant heading rate 2π/length = 1/radius, i.e. a circle.
    constexpr std::size_t kCoeffs = 16;
    return trackgen::PlanCurve::from_heading({.coeffs = std::vector<double>(kCoeffs, 0.0),
                                              .turns = 1,
                                              .length = 2.0 * std::numbers::pi * radius,
                                              .start = {.x = 0.0, .y = 0.0}});
}

} // namespace coaster::test
