/**
 * @file test_tracks.hpp
 * @brief Analytic test tracks with exact derivatives, shared by the core unit tests.
 *
 * Every generator returns a closed, uniformly sampled `coaster::Track` (spacing about 0.25 m)
 * built from an exact closed-form heartline and "up" vector. The straight, inclined and
 * parabola-crest tracks are open-ended in spirit: their wrap seam is discontinuous (the parabola's
 * last segment jumps from x about +47 back to -47), and tests never ride across it.
 *
 * Each generator is built from a `*_point` function returning the exact `TrackPoint` at any arc
 * length. Tests can use those directly, e.g. to finite-difference the analytic derivatives, with
 * no Hermite interpolation or wrap seam in the way.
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

/// Exact track state (value and derivatives) as a function of arc length.
using PointFn = std::function<TrackPoint(double)>;

/// Sample @p func uniformly into a closed Track of the given @p length.
/// The sample count is `ceil(length / ds)` (at least 4), so the true spacing is `<= ds`.
Track make_track(const PointFn &func, double length, double ds);

/// Exact point functions behind the generators below; each is valid for any real arc length.
PointFn straight_point();
PointFn incline_point(double angle_rad);
PointFn banked_circle_point(double radius, double bank_rad);
PointFn tilted_circle_point(double radius, double bank_rad, double tilt_rad);
PointFn parabola_crest_point(double speed, double grav);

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
