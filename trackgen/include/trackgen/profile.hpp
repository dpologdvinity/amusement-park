/**
 * @file profile.hpp
 * @brief The authored ride profile (`data/ride-of-steel/profile.json`): heartline elevation
 *        knots, feature zones, calibration markers, bank overrides and train parameters, all
 *        keyed by horizontal arc length `sh` along the fitted plan curve.
 *
 * JSON layout (top-level keys; every key except `knots` is optional):
 * ```
 * {
 *   "knots":   [[sh, z, slope, z2], ...],       // z2 may be omitted (0); sorted by sh
 *   "zones":   [{"kind": "Chain", "sh_begin": 1375, "sh_end": 1495,
 *                "target_speed": 3.3, "max_force": 120000, "gain": 20}, ...],
 *   "markers": [{"name": "lift_crest", "sh": 0, "t_crest": 0}, ...],  // t_crest may be null
 *   "bank_overrides": [{"sh_begin": 10, "sh_end": 40,
 *                       "sh_bank_deg": [[10, 0], [25, 45], [40, 0]]}, ...],
 *   "plan_overrides": [{"osm_s_begin": 930, "osm_s_end": 1010, "offset_m_left": -6}, ...],
 *   "train":   {"car_mass_empty": 850, "mu_r": 0.004, "cda": 1.5, ...}   // TrainParams fields
 * }
 * ```
 * `z` is the heartline height above station rail level (m), `slope = dz/dsh` and
 * `z2 = d²z/dsh²` (1/m).
 *
 * `plan_overrides` are the one part keyed by the raw OSM polyline (`osm_s`, horizontal metres
 * from the lift crest), not by `sh`: they move the OSM points before the plan is fitted (see
 * apply_plan_overrides), so they are read first, with load_plan_overrides().
 *
 * Bank override angles are measured from the bake's rotation-minimizing frame (the `u0` of
 * bake_track), not from true upright: in a curve that frame can drift up to ~26° from vertical,
 * so an override is easiest to author on a near-straight stretch, where `u0` is close to upright.
 */
#pragma once

#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "coaster/train.hpp"
#include "coaster/zones.hpp"
#include "trackgen/plan.hpp"

namespace coaster::trackgen {

/// Elevation control point: heartline height and its first two derivatives at `sh`.
struct ElevationKnot {
    double sh = 0.0;
    double z = 0.0;
    double slope = 0.0;
    double z2 = 0.0;
};

/// A feature zone over `[sh_begin, sh_end)`; see coaster::Zone for the force law.
struct ZoneSpec {
    ZoneKind kind = ZoneKind::Chain;
    double sh_begin = 0.0;
    double sh_end = 0.0;
    double target_speed = 0.0;
    double max_force = 0.0;
    double gain = 0.0;
};

/// A named calibration point; `target_t_crest` is seconds after the lift crest, NaN if none.
struct MarkerSpec {
    std::string name;
    double sh = 0.0;
    double target_t_crest = std::numeric_limits<double>::quiet_NaN();
};

/// Manual bank angle over `[sh_begin, sh_end]`, as `(sh, degrees)` points (positive = rolled
/// left, i.e. into a left turn). Replaces the physics-derived bank there (Task 9).
struct BankOverride {
    double sh_begin = 0.0;
    double sh_end = 0.0;
    std::vector<std::pair<double, double>> sh_bank_deg;
};

/// Parsed and validated profile.
struct Profile {
    std::vector<ElevationKnot> knots;
    std::vector<ZoneSpec> zones;
    std::vector<MarkerSpec> markers;
    std::vector<BankOverride> bank_overrides;
    /// Calibrated plan deviations from OSM, sorted and non-overlapping (may be empty).
    std::vector<PlanOverride> plan_overrides;
    TrainParams train;
};

/// Parse and validate only the optional `plan_overrides` array of the profile @p json (other
/// keys are left to load_profile). Needs no plan length, so the pipeline can apply the
/// overrides to the OSM points before fitting the plan whose length load_profile needs.
/// Rejects, naming `plan_overrides[i]` and the key: a missing, unknown or non-finite field,
/// `osm_s_begin < 0`, `osm_s_begin ≥ osm_s_end`, a range starting before the previous one ends,
/// and `|offset_m_left| > kMaxPlanOverrideOffset`. Whether a range fits the OSM loop is checked
/// by apply_plan_overrides.
/// @throws std::runtime_error describing the first problem found.
std::vector<PlanOverride> load_plan_overrides(std::string_view json);

/// Every check load_profile() makes on @p json except those against the plan length (every `sh`
/// is only required to be non-negative). Cheap, so the pipeline runs it before the plan fit and
/// a malformed profile is rejected in milliseconds rather than after the fit.
/// @throws std::runtime_error describing the first problem found, as load_profile() would.
void validate_profile(std::string_view json);

/// Parse and validate @p json for a plan curve of length @p plan_length.
///
/// Rejects, with a message naming the offending key and index (e.g. `knots[3].sh`): malformed
/// JSON or wrong value types; unknown keys; fewer than 2 knots; unsorted or duplicate knot `sh`;
/// any `sh` outside `[0, plan_length)`; `sh_begin ≥ sh_end`; an unknown zone `kind` or zone
/// values coaster::validate_zone() refuses; duplicate marker names; unsorted or out-of-range bank
/// override points; invalid `plan_overrides` (see load_plan_overrides); and train parameters
/// outside the calibration ranges (`mu_r ∈ [0.002, 0.015]`, `cda ∈ [1, 2]` m², `car_mass_empty ∈
/// [700, 1000]` kg) or otherwise unphysical. `train.gravity`, if present, must be exactly standard
/// gravity, 9.80665 m/s² (ruling FR-gravity: g is a model constant, not a calibration input).
/// @throws std::runtime_error describing the first problem found.
Profile load_profile(std::string_view json, double plan_length);

/// Heartline elevation `z(sh)`: a periodic piecewise quintic Hermite through the knots. Each
/// knot fixes `z`, `dz/dsh` and `d²z/dsh²`, so the interpolant is C2 everywhere, including
/// across the wrap from the last knot to the first (at `sh + plan_length`).
class Elevation {
  public:
    /// @throws std::invalid_argument on fewer than 2 knots, non-finite values, unsorted or
    ///         duplicate `sh`, `sh` outside [0, plan_length), or a non-positive plan length.
    explicit Elevation(std::vector<ElevationKnot> knots, double plan_length);

    /// Heartline height at @p arc (wraps).
    [[nodiscard]] double z(double arc) const;
    /// `dz/dsh` at @p arc.
    [[nodiscard]] double dz(double arc) const;
    /// `d²z/dsh²` at @p arc.
    [[nodiscard]] double d2z(double arc) const;
    /// The knots, sorted by `sh`. Between consecutive knots (and across the wrap) the elevation
    /// is one quintic, so quadrature can split there.
    [[nodiscard]] const std::vector<ElevationKnot> &knots() const { return knots_; }

  private:
    struct Eval {
        double z = 0.0;
        double dz = 0.0;
        double d2z = 0.0;
    };
    [[nodiscard]] Eval eval(double arc) const;

    std::vector<ElevationKnot> knots_;
    double length_ = 0.0;
};

} // namespace coaster::trackgen
