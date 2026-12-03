/**
 * @file test_plans.hpp
 * @brief Analytic plan curves for the trackgen tests, built on the public
 *        `PlanCurve::from_heading` factory (the PlanCurve constructor is private by design).
 */
#pragma once

#include "trackgen/plan.hpp"

namespace coaster::test {

/// Counter-clockwise (left-turning) plan circle of radius @p radius: one turn of constant
/// heading rate, length `2π·radius`, starting at the origin heading east (+x), so the centre is
/// at `(0, radius)`.
/// @throws std::invalid_argument if @p radius is not positive and finite.
trackgen::PlanCurve plan_circle(double radius);

} // namespace coaster::test
