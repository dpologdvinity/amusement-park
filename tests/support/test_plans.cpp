/**
 * @file test_plans.cpp
 * @brief Analytic plan curves for the trackgen tests (see test_plans.hpp).
 */
#include "support/test_plans.hpp"

#include <algorithm>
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

trackgen::PlanCurve plan_stadium(double straight, double radius) {
    if (!(straight > 0.0) || !std::isfinite(straight) || !(radius > 0.0) ||
        !std::isfinite(radius)) {
        throw std::invalid_argument("plan_stadium: lengths must be positive and finite");
    }
    constexpr double kPi = std::numbers::pi;
    const double half = straight + (kPi * radius);
    const double length = 2.0 * half;
    // Wanted heading over the first half: 0 along the straight, then rising at 1/radius through
    // the half circle to π. The second half repeats it plus π.
    const auto heading = [&](double sig) {
        const double turns = std::floor(sig / half);
        const double local = sig - (turns * half);
        return (turns * kPi) + (std::max(local - straight, 0.0) / radius);
    };
    // About 2 m spans, and an even count so both halves get the same coefficients. Coefficient i
    // is centred on knot i·span (it is active on spans i−2 … i+1, see Spans::active in plan.cpp),
    // and the cubic B-spline reproduces linear functions exactly, so the heading is exactly
    // constant along each straight more than two spans from its ends.
    // Subtracting the linear term 2π·σ/length leaves a periodic coefficient sequence; its
    // half-period symmetry (θ(σ + L/2) = θ(σ) + π) makes the two halves cancel, so the loop
    // closes.
    const auto count = static_cast<std::size_t>(2.0 * std::ceil(half / 2.0));
    const double span = length / static_cast<double>(count);
    std::vector<double> coeffs(count, 0.0);
    for (std::size_t idx = 0; idx < count; ++idx) {
        const double knot = static_cast<double>(idx) * span;
        coeffs[idx] = heading(knot) - (2.0 * kPi * knot / length);
    }
    return trackgen::PlanCurve::from_heading(
        {.coeffs = coeffs, .turns = 1, .length = length, .start = {.x = 0.0, .y = 0.0}});
}

} // namespace coaster::test
