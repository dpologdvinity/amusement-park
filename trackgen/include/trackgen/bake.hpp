/**
 * @file bake.hpp
 * @brief Bake the 3D heartline track: combine the plan curve and the elevation profile into a
 *        closed, uniformly arc-length-sampled coaster::Track with rotation-minimizing "up"
 *        frames, and convert the profile's zones and markers from `sh` to `s`.
 *
 * The heartline is `H(sh) = (x(sh), y(sh), z(sh))`: plan position from the PlanCurve and
 * heartline height from the Elevation. The plan has unit horizontal speed, so
 * `|dH/dsh| = J = √(1 + z'²)` and the 3D arc length is `s(sh) = ∫₀^sh J`. The track is
 * resampled uniformly in `s` with spacing `ds = L / ceil(L / ds_max)`, where `L = s(plan length)`.
 *
 * Frames. "Up" starts from a rotation-minimizing frame (RMF, no twist about the tangent) seeded
 * with world-up projected perpendicular to the tangent at `s = 0`. An RMF around a closed
 * non-planar loop comes back rotated by a closure twist `Θ` about the tangent, so a linear roll
 * `−Θ·s/L` is added to close it. The user bank `bank_rad(s)` is then a pure roll on top:
 * `up = cos φ·u0 + sin φ·(T × u0)` with `φ = bank_rad(s) − Θ·s/L`, where `u0` is the RMF vector.
 * A positive bank therefore rotates up toward `T × u0` (the rider's right on an upright track).
 * With `bank_rad ≡ 0`, `up` is exactly the closed RMF, i.e. the unbanked frame.
 *
 * Seam requirement. `up'` and `up''` are finite differences on a periodic grid that straddles
 * `s = 0 / L`, so `bank_rad` must define a smooth periodic *rotation* across the seam: the
 * angles at `s → L` and `s = 0` may differ by whole turns (2πk), but the rotation and its
 * derivatives must match. A bank that jumps at the seam (e.g. `0.3·s/L`) still passes the
 * orthonormality checks, but gives wrong `up'`/`up''` there, growing as `ds_max` shrinks.
 */
#pragma once

#include <functional>

#include "coaster/baked.hpp"
#include "trackgen/plan.hpp"
#include "trackgen/profile.hpp"

namespace coaster::trackgen {

/// Bake @p plan and @p profile into a closed track sampled every `ds ≤ ds_max` metres of 3D
/// arc length, with the user bank @p bank_rad (radians, a function of `s`) rolled on top of the
/// closed rotation-minimizing frame. Zones (sorted by `s_begin`) and markers are converted from
/// `sh` to `s` with bake_sh_to_s.
/// @p bank_rad must be periodic and smooth (C2) across the seam `s = 0 / L`, because the 5-point
/// stencils for up′ and up″ wrap across it (trackgen::bank_function builds such a bank).
///
/// Every output sample is checked to be orthonormal: `|d1| = 1` within 1e-9, `|up| = 1` within
/// 1e-6 and `up·d1 = 0` within 1e-6.
/// @throws std::invalid_argument if @p bank_rad is empty, @p ds_max is not positive and finite,
///         or the track would get fewer than 4 or more than 10⁷ samples.
/// @throws std::runtime_error naming `s` if @p bank_rad returns a non-finite value at any fine
///         grid point, a sample fails the orthonormality check, or the arc-length inversion does
///         not converge; std::runtime_error if the elevation's slope is not finite somewhere
///         (e.g. Hermite overflow); also anything Elevation, validate_zone or validate_marker
///         throw.
BakedTrack bake_track(const PlanCurve &plan, const Profile &profile,
                      const std::function<double(double)> &bank_rad, double ds_max = 0.25);

/// 3D heartline arc length `s` from the lift crest (`sh = 0`) to horizontal arc length @p arc,
/// by adaptive Simpson integration of `√(1 + z'(sh)²)` to 1e-9, split at every elevation knot.
/// @throws std::invalid_argument unless `0 ≤ arc ≤ plan.length()`.
/// @throws std::runtime_error if the integrand is not finite somewhere on [0, arc].
double bake_sh_to_s(const PlanCurve &plan, const Elevation &elevation, double arc);

} // namespace coaster::trackgen
