/**
 * @file plan.hpp
 * @brief Smooth closed plan-view curve fitted to the OSM centreline, parameterized by horizontal
 *        arc length `sh`.
 *
 * The curve is represented by its heading: `θ(sh)` is a periodic cubic B-spline plus a linear
 * term `2π·turns·sh/L`, and the position is the integral of the unit tangent
 * `(cos θ, sin θ)`. Speed is therefore exactly 1 (sh *is* arc length), the heading is C2, curvature
 * `κ = θ'` is C1 (continuous, with a continuous rate of change), and the position is C3. This is
 * the "smoothing spline on curvature" option of spec section 11: curvature is what riders feel, so
 * it is what the fit controls directly. `fit_plan` caps `|κ|` at `1/min_radius` and penalizes
 * `∫(dκ/dsh)² dsh`, which spreads curvature changes into clothoid-like transitions.
 */
#pragma once

#include <vector>

#include "trackgen/osm.hpp"

namespace coaster::trackgen {

/// Tuning for fit_plan().
struct PlanFitOptions {
    /// Smallest allowed plan radius (m). The fit never curves tighter, deviating from OSM where
    /// the map demands it (the station hairpin).
    double min_radius = 12.0;
    /// Largest allowed distance (m) of an OSM point from the curve, except near spots where the
    /// radius cap is active.
    double max_deviation = 5.0;
};

/// Heading-spline data defining a closed plan curve (see PlanCurve::from_heading).
struct HeadingSpline {
    /// Control values (radians) of a periodic uniform cubic B-spline over the internal arc
    /// length `σ ∈ [0, length)`, one per knot span.
    std::vector<double> coeffs;
    /// Turning number of the loop: the heading is `Σ cᵢ·Bᵢ(σ) + 2π·turns·σ/length`.
    int turns = 0;
    /// Total horizontal length of the loop (m).
    double length = 0.0;
    /// Position at `σ = 0`.
    PlanPoint start;
};

/// Closed plan curve, C2 in `sh` (hence G2) with unit horizontal speed. `sh = 0` is the point
/// nearest the first OSM point (the lift crest); `sh` increases in the direction of travel and
/// wraps modulo length().
class PlanCurve {
  public:
    /// Build from @p spline, with `sh = σ − sh_origin` (mod length). The heading must close the
    /// loop to within 1e-6 m; that residual gap is spread linearly over the loop so point() is
    /// continuous across the wrap.
    /// @throws std::invalid_argument on fewer than 4 coefficients, a non-finite value, a
    ///         length that is not positive (or too small to split into spans), or a loop that
    ///         doesn't close.
    static PlanCurve from_heading(HeadingSpline spline, double sh_origin = 0.0);

    [[nodiscard]] double length() const { return length_; }
    /// Position at @p arc (wraps).
    [[nodiscard]] PlanPoint point(double arc) const;
    /// Unit tangent `dP/dsh` at @p arc.
    [[nodiscard]] PlanPoint d1(double arc) const;
    /// `d²P/dsh²` at @p arc: the left normal scaled by curvature.
    [[nodiscard]] PlanPoint d2(double arc) const;
    /// Signed curvature at @p arc (1/m); positive is a left turn.
    [[nodiscard]] double curvature(double arc) const;
    /// Heading `θ(arc)` in radians, counter-clockwise from +x (east), continuous along the loop
    /// (not wrapped to (−π, π]), so differences give the total turning between two points.
    [[nodiscard]] double heading(double arc) const;
    /// The `sh` in [0, length) of the curve point nearest @p query (global search, then refined).
    [[nodiscard]] double nearest_sh(PlanPoint query) const;

  private:
    PlanCurve() = default;
    /// Internal arc length `σ ∈ [0, length)` for @p arc.
    [[nodiscard]] double sigma(double arc) const;
    /// `θ(σ)` for σ in [0, length).
    [[nodiscard]] double theta(double sig) const;
    /// `dθ/dσ` (the signed curvature) for σ in [0, length).
    [[nodiscard]] double turn_rate(double sig) const;

    std::vector<double> coeffs_;
    std::vector<PlanPoint> span_start_; ///< Position at the start of every knot span (+ end).
    int turns_ = 0;
    double length_ = 0.0;
    double span_ = 0.0; ///< Knot spacing in σ.
    double origin_ = 0.0;
    PlanPoint gap_{0.0, 0.0}; ///< Closure gap spread over the loop (see from_heading).
};

/// A calibrated departure from the OSM centreline (spec section 7, priority 2: the video wins
/// over the map). Keyed by horizontal distance along the *raw* OSM polyline from the lift crest
/// (OSM point 0), not by the fitted `sh`, so applying it doesn't depend on the fit it feeds.
struct PlanOverride {
    double osm_s_begin = 0.0;   ///< Start of the range along the OSM polyline (m).
    double osm_s_end = 0.0;     ///< End of the range (m), greater than osm_s_begin.
    double offset_m_left = 0.0; ///< Full lateral offset (m); positive moves to the left of travel.
};

/// Largest accepted |offset_m_left| (m). Larger moves are a redesign, not a calibration.
inline constexpr double kMaxPlanOverrideOffset = 30.0;

/// Move the OSM loop @p osm by @p overrides before fit_plan.
///
/// Each override shifts points along the left normal of the original polyline by
/// `offset_m_left · w(a)`, where `a` is the point's arc length along the closed polyline from
/// point 0 and `w` is a cosine-ramped plateau: 0 outside `[b, e]`, rising as
/// `½(1 − cos(π(a − b)/r))` over the first `r = (e − b)/4`, 1 in the middle half, and falling
/// symmetrically over the last quarter. So the offset and its slope start and end at zero, but
/// its second derivative does not: `w'' = ½(π/r)²` at the outer end of each ramp (and `−½(π/r)²`
/// at the inner end), so the moved points carry a curvature step of up to
/// `|offset_m_left|·½(π/r)²` there. fit_plan's curve is G2 whatever it is given, so this only
/// shapes what it fits. Polyline segments overlapping a range get extra points at most
/// 5 m apart inside it (sparse OSM straights would otherwise skip the ramps); vertices use the
/// bisector of their two segments as the normal. Points outside every range are returned
/// unchanged, in order. A range can't span the loop seam (OSM point 0, the lift crest): it must
/// lie within `[0, loop length]`, so split a deviation across the crest into two overrides.
/// @throws std::invalid_argument on fewer than 3 points, a range that is not finite, has
///         `b < 0`, `b ≥ e`, ends past the loop length, overlaps (or precedes) the previous
///         range, or an offset that is not finite or larger than kMaxPlanOverrideOffset.
std::vector<PlanPoint> apply_plan_overrides(const std::vector<PlanPoint> &osm,
                                            const std::vector<PlanOverride> &overrides);

/// Fit a closed plan curve through the OSM loop @p osm (as returned by load_osm_plan).
///
/// Least squares on the normal distances of the OSM nodes (and of points along long straight
/// OSM segments, so sparse straights stay straight), plus `∫(dκ/dsh)² dsh` smoothing, with
/// `|κ| ≤ 1/min_radius` as a stiff penalty and exact loop closure as a constraint, solved by
/// Levenberg–Marquardt. OSM points near spots where the radius cap binds are then down-weighted
/// so the curve can leave the over-tight mapped corner, and any other point still farther than
/// max_deviation is up-weighted and the fit repeated.
/// @throws std::invalid_argument on fewer than 4 points, non-finite points or bad options.
/// LM stops when the objective stops improving or after a fixed iteration budget; the result
/// is then checked rather than the iteration count.
/// @throws std::runtime_error if the loop closure does not converge, a point away from a
///         radius-capped spot stays farther than max_deviation, or the curve strays more than
///         max_deviation + min_radius from the OSM polyline (min_radius too large for the map),
///         or its curvature anywhere exceeds 1/min_radius.
PlanCurve fit_plan(const std::vector<PlanPoint> &osm, const PlanFitOptions &opt);

/// A plan-view self-crossing: the curve passes the same (x, y) at `sh_a < sh_b`.
struct Crossing {
    double sh_a = 0.0;
    double sh_b = 0.0;
};

/// Every self-crossing of @p curve, sorted by `sh_a`. The curve is sampled every
/// @p sample_step metres, segment pairs are intersected, and each hit is refined by Newton's
/// method on `P(sh_a) = P(sh_b)`; unconverged hits are dropped and duplicates (a crossing on a
/// shared chord endpoint) merged.
/// @throws std::invalid_argument if @p sample_step is not positive and finite, or would need
///         more than 10⁷ samples.
std::vector<Crossing> find_plan_crossings(const PlanCurve &curve, double sample_step = 0.5);

} // namespace coaster::trackgen
