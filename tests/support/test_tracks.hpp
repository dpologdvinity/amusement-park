/**
 * @file test_tracks.hpp
 * @brief Analytic test tracks with exact derivatives, shared by the core unit tests.
 *
 * Every generator returns a closed, uniformly sampled `coaster::Track` (spacing about 0.25 m)
 * built from an exact closed-form heartline and "up" vector. Straight and inclined tracks are
 * open-ended in spirit: their wrap seam is discontinuous, and tests never ride across it.
 */
#pragma once

#include <functional>

#include "coaster/track.hpp"

namespace coaster::test {

/// Nominal sample spacing (m) of the generated tracks.
inline constexpr double kTestSpacing = 0.25;

/// Arc length (m) of `parabola_crest`; the apex sits at `kParabolaApexS`.
inline constexpr double kParabolaLength = 100.0;
inline constexpr double kParabolaApexS = 50.0;

/// Sample @p func uniformly into a closed Track of the given @p length.
/// The sample count is `ceil(length / ds)` (at least 4), so the true spacing is `<= ds`.
Track make_track(const std::function<TrackPoint(double)> &func, double length, double ds);

/// Straight line along +x, up = +z.
Track straight(double length);

/// Straight line climbing at @p angle_rad above +x; up is perpendicular to the track in the xz
/// plane.
Track incline(double angle_rad, double length = 1000.0);

/// Counter-clockwise (left-turning) circle of radius @p radius in the xy plane, starting at the
/// origin heading +x. up = +z. Length is `2 pi radius`.
Track flat_circle(double radius);

/// As `flat_circle`, with "up" rolled @p bank_rad toward the circle centre (banked into the turn).
Track banked_circle(double radius, double bank_rad);

/// `banked_circle` rotated by @p tilt_rad about the +x axis, so the circle plane is inclined:
/// the start (`s = 0`) is the lowest point and `s = pi radius` the highest, `2 radius sin(tilt)`
/// above it. A rigid rotation keeps every derivative exact.
Track tilted_circle(double radius, double bank_rad, double tilt_rad);

/// Free-fall arc: a particle leaving the apex horizontally at @p speed under gravity @p grav.
/// The apex is at `s = kParabolaApexS`, height 0, heading +x; length is `kParabolaLength`.
Track parabola_crest(double speed, double grav);

} // namespace coaster::test
