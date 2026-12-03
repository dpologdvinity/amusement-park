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

/// Counter-clockwise "stadium": two straights of @p straight metres joined by two half circles of
/// radius @p radius, length `2·straight + 2π·radius`. Starts at the origin at the beginning of
/// the first straight (`sh ∈ [0, straight]`), which heads east; the second straight is
/// `sh ∈ [straight + π·radius, 2·straight + π·radius]`. The heading spline rounds the
/// straight-to-curve corners over about two metres, so stay a few metres inside each straight
/// to see exactly straight track.
/// @throws std::invalid_argument unless both lengths are positive and finite.
trackgen::PlanCurve plan_stadium(double straight, double radius);

} // namespace coaster::test
