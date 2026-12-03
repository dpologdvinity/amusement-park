/**
 * @file zones.hpp
 * @brief Feature zones (force elements) and named markers along the track, with validation.
 */
#pragma once

#include <cstdint>
#include <limits>
#include <string>

namespace coaster {

/// Largest accepted zone `gain` (1/s). Near a zone's target speed the force acts as a linear
/// damper on `v` with rate `≈ gain · total_mass / M(s)`, and `M(s) ≈ total_mass` (the heartline is
/// arc-length parameterized, so `|p'| ≈ 1`). Explicit RK4 is stable on `v' = −λv` only for
/// `λ·dt < 2.785`, i.e. `gain < 2785` at `dt = 1e-3`. The plan's largest gain is 20; 100 leaves a
/// 27x margin for `|p'|` well below 1 in tight valleys, and keeps untrusted baked zones from
/// blowing up the integrator.
inline constexpr double kMaxZoneGain = 100.0;

/// Kind of force element acting on the train inside a zone. Values are part of the baked format.
enum class ZoneKind : std::uint8_t { TireDrive = 1, Chain = 2, Brake = 3, Station = 4 };

/// A stretch of track `[s_begin, s_end)` with a speed-regulating force element.
///
/// Per kind, with `e = gain · total_mass · (target_speed − v)` and `|force| ≤ max_force`:
///  - Chain: `max(e, 0)`; pushes only, which gives anti-rollback.
///  - TireDrive: `e`; pushes or retards toward the target.
///  - Brake: `−sign(v) · gain · total_mass · max(|v| − target_speed, 0)`; eddy-current style, so it
///    opposes the motion in either direction (including rolling backward), never pushes, and is
///    zero once `|v| ≤ target_speed`.
///  - Station: `e` with the target forced to 0 until the train is dispatched (and on laps after
///    the first). It only damps speed, so it holds a train still on *level* track; on a slope an
///    undispatched train creeps at about `g·sin(θ) / gain`. Stations are assumed level.
struct Zone {
    ZoneKind kind = ZoneKind::Chain;
    double s_begin = 0.0;
    double s_end = 0.0;
    double target_speed = 0.0; ///< m/s the element drives or brakes the train toward.
    double max_force = 0.0;    ///< Saturation of the element force (N).
    /// Proportional gain on speed error, per second: the element force is
    /// `gain · total_mass · (target_speed − v)` before saturation (1/s).
    double gain = 0.0;
};

/// Named point on the track with an optional calibration target time since the lift crest.
struct Marker {
    std::string name;
    double s = 0.0;
    /// Seconds since lift crest; NaN means no target.
    double target_t_crest = std::numeric_limits<double>::quiet_NaN();
};

/// Check a zone against a track of length @p track_length. `kind` must be one of the four
/// ZoneKind values (so a validated zone always round-trips through the baked format). Bounds must
/// be finite and inside [0, track_length]; their order isn't constrained here. `target_speed` must
/// be finite (and non-negative unless the kind is TireDrive: a negative Brake target makes its
/// force jump at `v = 0`, a Chain would let the train roll back, a Station would drive it
/// backward), and `max_force` and `gain` finite and non-negative, and `gain` at most
/// `kMaxZoneGain`.
/// @throws std::invalid_argument naming the first bad field.
void validate_zone(const Zone &zone, double track_length);

/// Check a marker: `s` must be finite and inside [0, track_length). A NaN `target_t_crest`
/// means "no target" and is allowed.
/// @throws std::invalid_argument if `s` is out of range.
void validate_marker(const Marker &marker, double track_length);

} // namespace coaster
