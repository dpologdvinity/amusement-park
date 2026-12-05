/**
 * @file bake.cpp
 * @brief Heartline baking: analytic arc-length derivatives of the plan + elevation curve,
 *        adaptive-Simpson arc length with Newton inversion to a uniform `s` grid, a closed
 *        double-reflection rotation-minimizing frame, the user bank, and `sh → s` conversion of
 *        zones and markers (see bake.hpp).
 *
 * Pipeline. The frame is built on a fine grid of `M = 5·N` points spaced `h = L/M` (five per
 * output sample): the double-reflection RMF is fourth-order accurate in `h`, and the fine grid
 * also feeds the 5-point finite differences of up. Every fifth fine point is an output sample.
 */
#include "trackgen/bake.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "coaster/vec3.hpp"

namespace coaster::trackgen {

namespace {

/// Absolute tolerance (m) of every arc-length integral over the whole loop.
constexpr double kArcTolerance = 1e-9;
/// Recursion cap of the adaptive Simpson rule (a panel 2⁻³⁰ of the interval is far below any
/// feature of the profile).
constexpr int kSimpsonDepth = 30;
/// Widest initial Simpson panel (m of sh); see arc_length().
constexpr double kMaxPanel = 1.0;
/// Fine grid points per output sample.
constexpr std::size_t kFinePerSample = 5;
/// Largest accepted output sample count.
constexpr double kMaxSamples = 1e7;
/// Fewest samples a Track accepts.
constexpr std::size_t kMinSamples = 4;
/// Newton on s(sh) stops when the arc-length residual is below this (m).
constexpr double kNewtonTolerance = 1e-10;
/// Iteration cap of the inversion. Bisection alone narrows a 2 km bracket to 1e-13 m in about
/// 55 steps, so this is reached only if s(sh) is broken.
constexpr int kInversionIterations = 200;
/// Orthonormality tolerances of the output samples.
constexpr double kTangentTolerance = 1e-9;
constexpr double kUpTolerance = 1e-6;

/// Heartline position and its first two derivatives with respect to 3D arc length `s`.
struct Heartline {
    Vec3 pos, d1, d2;
};

/// `ds/dsh = |dH/dsh| = √(1 + z'²)`: the plan has unit horizontal speed, so only the slope adds
/// length.
double jacobian(const Elevation &elev, double arc) { return std::hypot(1.0, elev.dz(arc)); }

/// Heartline at horizontal arc length @p arc (`sh`), with analytic derivatives in `s`.
///
/// With `H(sh) = (x, y, z)`, `H_sh = (x', y', z')` and `|H_sh| = J`, the chain rule
/// `d/ds = (1/J)·d/dsh` gives the unit tangent `H' = H_sh/J` and
/// `H'' = (1/J)·d/dsh(H_sh/J) = (H_sh,sh·J − H_sh·J_sh)/J³` with `J_sh = z'·z''/J`
/// (differentiate `J² = 1 + z'²`). `(x'', y'')` is the plan's curvature vector.
Heartline heartline(const PlanCurve &plan, const Elevation &elev, double arc) {
    const PlanPoint pos = plan.point(arc);
    const PlanPoint tan = plan.d1(arc);
    const PlanPoint bend = plan.d2(arc);
    const double slope = elev.dz(arc);
    const double slope_rate = elev.d2z(arc);
    const double jac = std::hypot(1.0, slope);
    const double jac_sh = slope * slope_rate / jac;
    const Vec3 h_sh{.x = tan.x, .y = tan.y, .z = slope};
    const Vec3 h_shsh{.x = bend.x, .y = bend.y, .z = slope_rate};
    return {.pos = {.x = pos.x, .y = pos.y, .z = elev.z(arc)},
            .d1 = h_sh / jac,
            .d2 = ((h_shsh * jac) - (h_sh * jac_sh)) / (jac * jac * jac)};
}

/// One adaptive-Simpson panel `[low, high]`: the integrand at both ends and the midpoint, and the
/// panel's Simpson estimate.
struct Panel {
    double low, high;
    double f_lo, f_mid, f_hi;
    double area;
};

/// Error budget of a panel: absolute tolerance and remaining recursion depth.
struct Budget {
    double tol;
    int depth;
};

/// Simpson estimate of `∫J` over [low, high] given the endpoint and midpoint values.
Panel make_panel(const Elevation &elev, double low, double high, double f_lo, double f_hi) {
    const double f_mid = jacobian(elev, 0.5 * (low + high));
    return {.low = low,
            .high = high,
            .f_lo = f_lo,
            .f_mid = f_mid,
            .f_hi = f_hi,
            .area = (high - low) / 6.0 * (f_lo + (4.0 * f_mid) + f_hi)};
}

/// Adaptive Simpson: split the panel in two; if the halves' sum differs from the whole by at
/// most 15·tol, accept it with the Richardson correction `δ/15` (Simpson's error is O(h⁵), so
/// halving cuts it 16-fold); otherwise recurse with half the tolerance on each half.
double refine(const Elevation &elev, const Panel &pan, Budget budget) {
    const double mid = 0.5 * (pan.low + pan.high);
    const Panel left = make_panel(elev, pan.low, mid, pan.f_lo, pan.f_mid);
    const Panel right = make_panel(elev, mid, pan.high, pan.f_mid, pan.f_hi);
    const double delta = left.area + right.area - pan.area;
    // A NaN estimate never meets the tolerance, so it would recurse to full depth (2³⁰ panels).
    if (!std::isfinite(delta)) {
        throw std::runtime_error("bake: non-finite arc-length integrand on sh in [" +
                                 std::to_string(pan.low) + ", " + std::to_string(pan.high) + "]");
    }
    if (budget.depth <= 0 || std::abs(delta) <= 15.0 * budget.tol) {
        return left.area + right.area + (delta / 15.0);
    }
    const Budget half{.tol = 0.5 * budget.tol, .depth = budget.depth - 1};
    return refine(elev, left, half) + refine(elev, right, half);
}

/// Horizontal interval `[from, to]` of `sh`.
struct ShRange {
    double from, to;
};

/// `∫J dsh` over one knot-free @p range, cut into equal panels no wider than kMaxPanel, each
/// refined adaptively with its share of @p tol.
double piece_length(const Elevation &elev, ShRange range, double tol) {
    const double span = range.to - range.from;
    const auto panels = static_cast<std::size_t>(std::max(1.0, std::ceil(span / kMaxPanel)));
    const double width = span / static_cast<double>(panels);
    const Budget budget{.tol = tol / static_cast<double>(panels), .depth = kSimpsonDepth};
    double sum = 0.0;
    double low = range.from;
    double f_lo = jacobian(elev, low);
    for (std::size_t idx = 1; idx <= panels; ++idx) {
        // The last panel ends exactly at range.to, free of accumulated round-off.
        const double high =
            idx == panels ? range.to : range.from + (static_cast<double>(idx) * width);
        const double f_hi = jacobian(elev, high);
        sum += refine(elev, make_panel(elev, low, high, f_lo, f_hi), budget);
        low = high;
        f_lo = f_hi;
    }
    return sum;
}

/// Arc length `∫J dsh` over @p range, which must satisfy `0 ≤ from ≤ to ≤ plan length`, to
/// absolute tolerance @p tol.
///
/// Adaptive Simpson judges convergence from a handful of samples, so it can be fooled: if every
/// sample of a panel sees the same J while a hill sits between them, it accepts a badly wrong
/// estimate at once. So the range is first split at every elevation knot inside it (each piece is
/// then a single quintic, with no knot-to-knot feature to hide) and each piece is cut into
/// panels no wider than kMaxPanel. The tolerance is shared out in proportion to width.
double arc_length(const Elevation &elev, ShRange range, double tol) {
    const double span = range.to - range.from;
    if (!(span > 0.0)) {
        return 0.0;
    }
    const auto &knots = elev.knots();
    auto next =
        std::upper_bound(knots.begin(), knots.end(), range.from,
                         [](double arc, const ElevationKnot &knot) { return arc < knot.sh; });
    double sum = 0.0;
    double piece_start = range.from;
    while (piece_start < range.to) {
        const double piece_end = (next != knots.end() && next->sh < range.to) ? next->sh : range.to;
        sum += piece_length(elev, {.from = piece_start, .to = piece_end},
                            tol * (piece_end - piece_start) / span);
        piece_start = piece_end;
        if (next != knots.end()) {
            ++next;
        }
    }
    return sum;
}

/// `"s = <arc>"` at full precision, for error messages.
std::string at_s(double arc) {
    std::ostringstream out;
    out.precision(17);
    out << "s = " << arc;
    return out.str();
}

/// `sh` of every fine grid point `j·L/M`, j = 0..M−1, by marching: each point solves
/// `s(sh) = s_target` starting from the previous point, where `s(sh)` is increasing (`ds/dsh =
/// J ≥ 1`).
///
/// The solve is a safeguarded Newton iteration. It keeps a bracket `[low, high]` with
/// `s(low) ≤ s_target ≤ s(high)`, starting from the previous point and the end of the loop, and
/// shrinks it with every evaluation. A Newton step `sh − (s(sh) − s_target)/J(sh)` that would
/// leave the bracket is replaced by bisection. Plain Newton can cycle: over a hill narrower than
/// a fine step, a guess past the hill overshoots back before it and returns. `s(sh)` is
/// accumulated from `low`, the highest point known to fall short. Each integral gets its share of
/// the whole-loop tolerance, so the accumulated arc length stays within kArcTolerance.
std::vector<double> invert_arc_length(const PlanCurve &plan, const Elevation &elev, double length,
                                      std::size_t count) {
    std::vector<double> out(count, 0.0);
    const double plan_len = plan.length();
    double sh_prev = 0.0;
    double s_prev = 0.0;
    for (std::size_t idx = 1; idx < count; ++idx) {
        const double target = length * static_cast<double>(idx) / static_cast<double>(count);
        double low = sh_prev;
        double s_low = s_prev;
        double high = plan_len;
        double guess = sh_prev + ((target - s_prev) / jacobian(elev, sh_prev));
        bool converged = false;
        for (int iter = 0; iter < kInversionIterations; ++iter) {
            // Also catches a NaN step (a non-finite J).
            if (std::isnan(guess) || guess <= low || guess >= high) {
                guess = 0.5 * (low + high);
            }
            const double tol = kArcTolerance * (guess - low) / plan_len;
            const double s_here = s_low + arc_length(elev, {.from = low, .to = guess}, tol);
            const double miss = s_here - target;
            if (std::abs(miss) <= kNewtonTolerance) {
                s_prev = s_here;
                converged = true;
                break;
            }
            if (miss < 0.0) {
                low = guess;
                s_low = s_here;
            } else {
                high = guess;
            }
            guess -= miss / jacobian(elev, guess);
        }
        if (!converged) {
            throw std::runtime_error("bake: arc-length inversion did not converge at " +
                                     at_s(target));
        }
        sh_prev = guess;
        out[idx] = guess;
    }
    return out;
}

/// Output of rotation_minimizing().
struct RmfResult {
    std::vector<Vec3> up; ///< RMF up vector at every fine point.
    Vec3 back;            ///< The frame carried once round the loop, back at `s = L`.
};

/// Reflect @p vec in the plane through the origin with normal @p normal (`normal_sq = |normal|²`).
Vec3 reflect(const Vec3 &vec, const Vec3 &normal, double normal_sq) {
    return vec - (normal * (2.0 * dot(normal, vec) / normal_sq));
}

/// Rotation-minimizing "up" at every fine point, by double reflection (Wang, Jüttler, Zheng and
/// Liu 2008, "Computation of rotation minimizing frames"), plus the vector the frame carries
/// round to the end of the loop (`back`, at `s = L`, where the tangent is the start tangent).
///
/// Step i → i+1: reflect the frame in the plane bisecting the chord `v₁ = xᵢ₊₁ − xᵢ` (this maps
/// xᵢ onto xᵢ₊₁ and approximately aligns the tangents), then reflect in the plane perpendicular
/// to `v₂ = tᵢ₊₁ − tᴸ` (the remaining tangent mismatch), which maps the reflected tangent `tᴸ`
/// exactly onto `tᵢ₊₁`. Two reflections make a rotation, so orthonormality is preserved, and
/// the global error is O(h⁴).
RmfResult rotation_minimizing(const std::vector<Heartline> &fine) {
    const std::size_t count = fine.size();
    RmfResult out{.up = std::vector<Vec3>(count, Vec3{}), .back = {}};
    // Seed: world up projected perpendicular to the start tangent. The plan has unit horizontal
    // speed, so the tangent is never vertical and the projection never vanishes.
    const Vec3 world_up{.x = 0.0, .y = 0.0, .z = 1.0};
    const Vec3 tan0 = fine.front().d1;
    Vec3 frame = normalized(world_up - (tan0 * dot(world_up, tan0)));
    for (std::size_t idx = 0; idx < count; ++idx) {
        out.up[idx] = frame;
        // The loop is closed: the point after the last is the first again.
        const Heartline &here = fine[idx];
        const Heartline &next = fine[(idx + 1) % count];
        const Vec3 chord = next.pos - here.pos;
        const double chord_sq = dot(chord, chord);
        Vec3 frame_l = frame;
        Vec3 tan_l = here.d1;
        if (chord_sq > 0.0) {
            frame_l = reflect(frame, chord, chord_sq);
            tan_l = reflect(here.d1, chord, chord_sq);
        }
        const Vec3 mismatch = next.d1 - tan_l;
        const double mismatch_sq = dot(mismatch, mismatch);
        frame = mismatch_sq > 0.0 ? reflect(frame_l, mismatch, mismatch_sq) : frame_l;
        // Strip round-off: keep the frame exactly unit and perpendicular to the tangent.
        frame = normalized(frame - (next.d1 * dot(frame, next.d1)));
    }
    out.back = frame;
    return out;
}

/// Rotate @p vec (perpendicular to the unit @p axis) by @p angle about @p axis.
Vec3 roll(const Vec3 &vec, const Vec3 &axis, double angle) {
    return (std::cos(angle) * vec) + (std::sin(angle) * cross(axis, vec));
}

/// Fail unless @p smp is orthonormal (see bake_track).
void check_orthonormal(const TrackSample &smp) {
    const bool unit_tangent = std::abs(norm(smp.d1) - 1.0) <= kTangentTolerance;
    const bool unit_up = std::abs(norm(smp.up) - 1.0) <= kUpTolerance;
    const bool perpendicular = std::abs(dot(smp.up, smp.d1)) <= kUpTolerance;
    if (!(unit_tangent && unit_up && perpendicular)) {
        throw std::runtime_error("bake: frame is not orthonormal at " + at_s(smp.s) +
                                 " (|d1| = " + std::to_string(norm(smp.d1)) +
                                 ", |up| = " + std::to_string(norm(smp.up)) +
                                 ", up·d1 = " + std::to_string(dot(smp.up, smp.d1)) + ")");
    }
}

} // namespace

double bake_sh_to_s(const PlanCurve &plan, const Elevation &elevation, double arc) {
    if (std::isnan(arc) || arc < 0.0 || arc > plan.length()) {
        throw std::invalid_argument("bake_sh_to_s: sh = " + std::to_string(arc) +
                                    " is outside [0, plan length]");
    }
    if (arc == 0.0) {
        return 0.0;
    }
    return arc_length(elevation, {.from = 0.0, .to = arc}, kArcTolerance);
}

BakedTrack bake_track(const PlanCurve &plan, const Profile &profile,
                      const std::function<double(double)> &bank_rad, double ds_max) {
    if (!bank_rad) {
        throw std::invalid_argument("bake_track: bank_rad is empty");
    }
    if (!(ds_max > 0.0) || !std::isfinite(ds_max)) {
        throw std::invalid_argument("bake_track: ds_max must be positive and finite");
    }
    const Elevation elev(profile.knots, plan.length());
    const double length = bake_sh_to_s(plan, elev, plan.length());
    const double wanted = std::ceil(length / ds_max);
    if (!(wanted <= kMaxSamples)) {
        throw std::invalid_argument("bake_track: ds_max needs more than 1e7 samples");
    }
    const auto samples = static_cast<std::size_t>(wanted);
    if (samples < kMinSamples) {
        throw std::invalid_argument("bake_track: ds_max gives fewer than 4 samples");
    }
    const double spacing = length / static_cast<double>(samples);
    const std::size_t fine_count = samples * kFinePerSample;
    const double step = length / static_cast<double>(fine_count);

    // 1–2. Heartline on the uniform fine grid in s.
    const std::vector<double> fine_sh = invert_arc_length(plan, elev, length, fine_count);
    std::vector<Heartline> fine;
    fine.reserve(fine_count);
    for (const double horiz : fine_sh) {
        fine.push_back(heartline(plan, elev, horiz));
    }

    // 3. Closed RMF. Carried once round the loop, the frame returns rotated about the start
    // tangent by the closure twist Θ (the holonomy of the non-planar loop); the roll −Θ·s/L
    // spreads its removal evenly. Θ is taken in (−π, π], the smallest correcting roll.
    const RmfResult rmf = rotation_minimizing(fine);
    const Vec3 start = rmf.up.front();
    const double twist =
        std::atan2(dot(cross(start, rmf.back), fine.front().d1), dot(start, rmf.back));

    // 4. up = cos φ·u0 + sin φ·(T × u0), φ = closure roll + user bank. The closure roll is
    // applied first and the bank on top, so bank_rad ≡ 0 gives exactly the closed RMF.
    std::vector<Vec3> fine_up(fine_count);
    for (std::size_t idx = 0; idx < fine_count; ++idx) {
        const double arc = static_cast<double>(idx) * step;
        const Vec3 &tan = fine[idx].d1;
        const Vec3 closed = roll(rmf.up[idx], tan, -twist * arc / length);
        const double bank = bank_rad(arc);
        // Checked here, at the fine coordinate: a NaN between output samples would otherwise
        // reach only the derivative stencils, which the sample checks don't see.
        if (!std::isfinite(bank)) {
            throw std::runtime_error("bake: bank_rad is not finite at " + at_s(arc));
        }
        fine_up[idx] = roll(closed, tan, bank);
    }

    // up' and up'' by 5-point central differences on the periodic fine grid:
    // f' ≈ (−f₂ + 8f₁ − 8f₋₁ + f₋₂)/(12h), f'' ≈ (−f₂ + 16f₁ − 30f₀ + 16f₋₁ − f₋₂)/(12h²),
    // both O(h⁴).
    const auto up_at = [&](std::size_t idx, std::ptrdiff_t off) -> const Vec3 & {
        const auto len = static_cast<std::ptrdiff_t>(fine_count);
        const auto wrapped = ((static_cast<std::ptrdiff_t>(idx) + off) % len + len) % len;
        return fine_up[static_cast<std::size_t>(wrapped)];
    };
    std::vector<TrackSample> out;
    out.reserve(samples);
    for (std::size_t smp = 0; smp < samples; ++smp) {
        const std::size_t idx = smp * kFinePerSample;
        const Vec3 &up_m2 = up_at(idx, -2);
        const Vec3 &up_m1 = up_at(idx, -1);
        const Vec3 &up_0 = up_at(idx, 0);
        const Vec3 &up_p1 = up_at(idx, 1);
        const Vec3 &up_p2 = up_at(idx, 2);
        const Vec3 up_d1 = ((8.0 * (up_p1 - up_m1)) - (up_p2 - up_m2)) / (12.0 * step);
        const Vec3 up_d2 =
            ((16.0 * (up_p1 + up_m1)) - (up_p2 + up_m2) - (30.0 * up_0)) / (12.0 * step * step);
        const Heartline &geo = fine[idx];
        out.push_back({.s = static_cast<double>(smp) * spacing,
                       .pos = geo.pos,
                       .d1 = geo.d1,
                       .d2 = geo.d2,
                       .up = up_0,
                       .up_d1 = up_d1,
                       .up_d2 = up_d2});
        check_orthonormal(out.back());
    }

    // 5. Zones and markers from sh to s.
    BakedTrack baked{
        .track = Track(std::move(out), length), .zones = {}, .markers = {}, .train = profile.train};
    for (const ZoneSpec &spec : profile.zones) {
        Zone zone{.kind = spec.kind,
                  .s_begin = bake_sh_to_s(plan, elev, spec.sh_begin),
                  .s_end = bake_sh_to_s(plan, elev, spec.sh_end),
                  .target_speed = spec.target_speed,
                  .max_force = spec.max_force,
                  .gain = spec.gain};
        validate_zone(zone, length);
        baked.zones.push_back(zone);
    }
    std::stable_sort(baked.zones.begin(), baked.zones.end(),
                     [](const Zone &lhs, const Zone &rhs) { return lhs.s_begin < rhs.s_begin; });
    for (const MarkerSpec &spec : profile.markers) {
        Marker mark{.name = spec.name,
                    .s = bake_sh_to_s(plan, elev, spec.sh),
                    .target_t_crest = spec.target_t_crest};
        validate_marker(mark, length);
        baked.markers.push_back(std::move(mark));
    }
    return baked;
}

} // namespace coaster::trackgen
