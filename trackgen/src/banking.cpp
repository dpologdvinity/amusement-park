/**
 * @file banking.cpp
 * @brief Physics-derived banking (see banking.hpp): first-pass lap recording, the zero-lateral
 *        target bank, the fill of undefined (negative-g) stretches, unwrapping, Gaussian
 *        smoothing, the roll-rate clamp, authored overrides, the periodic spline handed to
 *        bake_track, and the simulate/re-bank fixed-point iteration.
 *
 * Every per-sample step works on a uniform periodic grid `s_k = k·h`, `h = L/N ≤ 1 m`.
 *
 * Target bank. For speed `v` and tangential acceleration `a` the seat must supply the specific
 * force `f = H''·v² + H'·a + (0, 0, g)` (rider.hpp). The rider feels no lateral force when `up`
 * lies along the part of `f` perpendicular to the tangent. With the unbanked frame `u0` (the
 * closed rotation-minimizing frame from a bank-0 bake) and `l0 = T × u0`, a bank φ gives
 * `up = cos φ·u0 + sin φ·l0` (bake.hpp), so the zero-lateral bank is `φ* = atan2(f·l0, f·u0)`.
 *
 * Undefined stretches. Where the felt force is weak or points out of the seat (an airtime
 * crest), `atan2` answers "roll the car over" (up to 180°), and near the threshold its answer
 * swings wildly with tiny force changes. A sample is undefined when `f·n < 0.2·g`, with `n` the
 * upright direction (world up projected perpendicular to `T`), i.e. when an unbanked upright car
 * would feel less than 0.2 g into its seat. `n` rather than `u0`: the rotation-minimizing `u0`
 * drifts from upright through a climbing or descending helix (by up to 26° on Ride of Steel), so
 * in a steeply banked helix `f·u0` can fall below the threshold, or go negative, while the rider
 * is pressed firmly into the seat; that would discard the very samples that most need banking.
 * Samples the lead car never reached (on Ride of Steel, the station metres between where the
 * returning train stops and the dispatch point) have no measurement and are undefined too.
 * Undefined samples are never given the `atan2` value; they are filled by linear interpolation
 * between the nearest defined samples on either side (cyclically), so the bank holds its
 * neighbours' value through the crest. The bank itself is still measured from `u0`.
 *
 * Unwrap. `atan2` jumps by 2π at ±π; each defined sample is moved by the multiple of 2π that
 * brings it closest to the previous one, so a steep helix bank never snaps by a full turn. The
 * loop must then close: the unwrapped bank may not wind a whole turn round the track.
 *
 * Shaping (in order): Gaussian smoothing of width `smooth_sigma_m` (periodic convolution, cut at
 * 4σ), then the roll-rate clamp, a 1 m Gaussian that rounds the clamp's kinks, then the authored
 * overrides. Overrides come last because they are authored geometry (a twisted hill rolls far
 * faster than the solved-bank limit, and smoothing would shave its peak): inside its range an
 * override replaces the bank outright, and a 10 m cosine ramp outside each end blends the solved
 * bank into it.
 *
 * Roll-rate clamp. With `r` the largest bank step between neighbouring samples, the lower
 * envelope `lo_i = min_j (x_j + r·d(i,j))` is the largest r-Lipschitz function below the bank
 * and the upper envelope `hi_i = max_j (x_j − r·d(i,j))` the smallest above it (d is the cyclic
 * sample distance). Each alone shifts a too-fast transition to one side (under-banking the entry
 * or over-banking the approach); their mean is still r-Lipschitz and centres the transition on
 * the original. A bank that respects the limit everywhere comes through unchanged (then
 * `lo = hi = x`), but a compliant stretch near a too-fast one is reshaped too: the envelopes
 * spread each clamped transition over its neighbours, up to about `|jump|/r` metres away. Where
 * it engages it leaves kinks (roll-acceleration impulses), and the C2 spline handed to bake_track
 * overshoots the slope next to a kink (by about 2% on Ride of Steel). A 1 m Gaussian rounds them; a
 * normalized non-negative kernel can't enlarge the largest step between samples, so the limit
 * still holds, and the baked track's roll rate then stays within it too.
 *
 * Convergence. Banking moves each car's centre of mass (it sits below the heartline along
 * `up`), which changes the generalized mass, the potential energy and the wheel loads, and
 * hence the simulated speeds, which change the target bank. The bank is re-solved from a fresh
 * bake and lap until no sample changes by `tol_deg` in one pass.
 */
#include "trackgen/banking.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <limits>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "coaster/sim.hpp"
#include "coaster/stall.hpp"
#include "coaster/track.hpp"
#include "coaster/vec3.hpp"
#include "trackgen/bake.hpp"

namespace coaster::trackgen {

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kTwoPi = 2.0 * std::numbers::pi;
constexpr double kDegToRad = kPi / 180.0;
/// Widest bank sample spacing (m).
constexpr double kMaxSpacing = 1.0;
/// The target bank is undefined where `f·n` (n = upright) is below this fraction of g.
constexpr double kDefinedFraction = 0.2;
/// Length of the cosine ramp that blends the solved bank into an override (m).
constexpr double kOverrideRamp = 10.0;
/// Width (m) of the Gaussian that rounds the kinks the roll-rate clamp leaves (see the file
/// comment).
constexpr double kKinkRounding = 1.0;
/// Gaussian kernel cut-off, in standard deviations.
constexpr double kGaussianReach = 4.0;
/// Longest lap simulation (simulated seconds).
constexpr double kMaxLapTime = 600.0;
/// Fewest grid samples accepted.
constexpr std::size_t kMinSamples = 4;
/// Relative tolerance on a bank grid's sample positions.
constexpr double kGridTolerance = 1e-6;

/// `"<name> = <value>"` at full precision, for error messages.
std::string describe(const char *name, double value) {
    std::ostringstream out;
    out.precision(17);
    out << name << " = " << value;
    return out.str();
}

/// @p arc wrapped into [0, @p length).
double wrap(double arc, double length) {
    double out = std::fmod(arc, length);
    if (out < 0.0) {
        out += length;
    }
    return out < length ? out : 0.0;
}

/// Periodic C2 interpolating cubic spline on the uniform grid `k·h`, `h = length/N`.
///
/// The second derivatives `m_k` at the knots solve the cyclic tridiagonal system
/// `m_{k−1} + 4·m_k + m_{k+1} = 6·(y_{k+1} − 2·y_k + y_{k−1})/h²` (continuity of the first
/// derivative at every knot, the seam included). It is solved by the Thomas algorithm with the
/// Sherman–Morrison correction for the two corner entries.
class PeriodicSpline {
  public:
    PeriodicSpline(std::vector<double> values, double length)
        : values_(std::move(values)), second_(values_.size(), 0.0), length_(length),
          spacing_(length / static_cast<double>(values_.size())) {
        const std::size_t count = values_.size();
        std::vector<double> rhs(count);
        for (std::size_t idx = 0; idx < count; ++idx) {
            const double prev = values_[(idx + count - 1) % count];
            const double next = values_[(idx + 1) % count];
            rhs[idx] = 6.0 * (next - (2.0 * values_[idx]) + prev) / (spacing_ * spacing_);
        }
        // Sherman–Morrison: A = T + u·vᵀ with T tridiagonal (diagonal 4, except the corners
        // shifted by −γ and −1/γ), u = (γ, 0, …, 0, 1), v = (1, 0, …, 0, 1/γ).
        constexpr double kGamma = -4.0;
        std::vector<double> diag(count, 4.0);
        diag.front() -= kGamma;
        diag.back() -= 1.0 / kGamma;
        std::vector<double> corr(count, 0.0);
        corr.front() = kGamma;
        corr.back() = 1.0;
        const std::vector<double> sol = solve_tridiagonal(diag, rhs);
        const std::vector<double> zed = solve_tridiagonal(diag, corr);
        const double fact =
            (sol.front() + (sol.back() / kGamma)) / (1.0 + zed.front() + (zed.back() / kGamma));
        for (std::size_t idx = 0; idx < count; ++idx) {
            second_[idx] = sol[idx] - (fact * zed[idx]);
        }
    }

    /// Spline value at @p arc (wrapped into [0, length)).
    [[nodiscard]] double operator()(double arc) const {
        const std::size_t count = values_.size();
        const double pos = wrap(arc, length_) / spacing_;
        const std::size_t idx = std::min(static_cast<std::size_t>(pos), count - 1);
        const std::size_t next = (idx + 1) % count;
        const double frac = pos - static_cast<double>(idx);
        const double rest = 1.0 - frac;
        return (rest * values_[idx]) + (frac * values_[next]) +
               (spacing_ * spacing_ / 6.0 *
                ((((rest * rest * rest) - rest) * second_[idx]) +
                 (((frac * frac * frac) - frac) * second_[next])));
    }

  private:
    /// Solve the tridiagonal system with unit off-diagonals and diagonal @p diag (Thomas).
    static std::vector<double> solve_tridiagonal(const std::vector<double> &diag,
                                                 std::vector<double> rhs) {
        const std::size_t count = diag.size();
        std::vector<double> upper(count, 0.0);
        double pivot = diag.front();
        upper.front() = 1.0 / pivot;
        rhs.front() /= pivot;
        for (std::size_t idx = 1; idx < count; ++idx) {
            pivot = diag[idx] - upper[idx - 1];
            upper[idx] = 1.0 / pivot;
            rhs[idx] = (rhs[idx] - rhs[idx - 1]) / pivot;
        }
        for (std::size_t idx = count - 1; idx > 0; --idx) {
            rhs[idx - 1] -= upper[idx - 1] * rhs[idx];
        }
        return rhs;
    }

    std::vector<double> values_;
    std::vector<double> second_;
    double length_;
    double spacing_;
};

/// An override in `s`, ready to compose: the range, and the bank points in radians (bake
/// convention, i.e. negated from the profile's "positive = left").
struct OverrideS {
    double s_begin = 0.0;
    double s_end = 0.0;
    std::vector<std::pair<double, double>> points;

    /// Override bank at @p arc: constant outside the first and last points, and joined by a
    /// half cosine between neighbouring points, so the roll rate is continuous and zero at each
    /// authored point.
    [[nodiscard]] double value(double arc) const {
        if (arc <= points.front().first) {
            return points.front().second;
        }
        for (std::size_t idx = 1; idx < points.size(); ++idx) {
            const auto &[s_hi, bank_hi] = points[idx];
            if (arc <= s_hi) {
                const auto &[s_lo, bank_lo] = points[idx - 1];
                const double frac = (arc - s_lo) / (s_hi - s_lo);
                const double ease = 0.5 * (1.0 - std::cos(kPi * frac));
                return bank_lo + ((bank_hi - bank_lo) * ease);
            }
        }
        return points.back().second;
    }
};

/// Convert the profile's bank overrides from `sh` and degrees to `s` and radians.
std::vector<OverrideS> overrides_in_s(const PlanCurve &plan, const Profile &profile) {
    const Elevation elev(profile.knots, plan.length());
    std::vector<OverrideS> out;
    for (const BankOverride &spec : profile.bank_overrides) {
        if (spec.sh_bank_deg.empty()) {
            throw std::invalid_argument("solve_banking: a bank override has no points");
        }
        OverrideS over{.s_begin = bake_sh_to_s(plan, elev, spec.sh_begin),
                       .s_end = bake_sh_to_s(plan, elev, spec.sh_end),
                       .points = {}};
        for (const auto &[arc, deg] : spec.sh_bank_deg) {
            over.points.emplace_back(bake_sh_to_s(plan, elev, arc), -deg * kDegToRad);
        }
        out.push_back(std::move(over));
    }
    return out;
}

/// The bank sample grid: `s_k = k·spacing` on a loop of `length`.
struct Grid {
    double spacing;
    double length;
};

/// Compose @p overrides onto @p bank (sampled on @p grid), in order (a later
/// override wins where they overlap): replaced inside each range, cosine-blended over
/// kOverrideRamp metres outside each end, `w = ½(1 − cos(π·x/ramp))` rising from 0 to 1.
void apply_overrides(std::vector<double> &bank, const std::vector<OverrideS> &overrides,
                     const Grid &grid) {
    for (const OverrideS &over : overrides) {
        const double width = over.s_end - over.s_begin;
        const double ramp_start = over.s_begin - kOverrideRamp;
        for (std::size_t idx = 0; idx < bank.size(); ++idx) {
            const double arc = static_cast<double>(idx) * grid.spacing;
            // Distance past the start of the leading ramp, cyclically.
            const double off = wrap(arc - ramp_start, grid.length);
            if (off < kOverrideRamp) {
                const double weight = 0.5 * (1.0 - std::cos(kPi * off / kOverrideRamp));
                bank[idx] += weight * (over.value(over.s_begin) - bank[idx]);
            } else if (off <= kOverrideRamp + width) {
                bank[idx] = over.value(over.s_begin + (off - kOverrideRamp));
            } else if (off < (2.0 * kOverrideRamp) + width) {
                const double past = off - kOverrideRamp - width;
                const double weight = 0.5 * (1.0 + std::cos(kPi * past / kOverrideRamp));
                bank[idx] += weight * (over.value(over.s_end) - bank[idx]);
            }
        }
    }
}

/// Zero-lateral bank at every sample of @p lap, measured from the unbanked frame of @p unbanked,
/// with the undefined samples (negative g, or never reached by the lead car) filled and the
/// result unwrapped (see the file comment).
std::vector<double> target_bank(const Track &unbanked, const LapRecord &lap, double gravity) {
    const std::size_t count = lap.s.size();
    if (count < kMinSamples || lap.v.size() != count || lap.a.size() != count ||
        lap.reached.size() != count) {
        throw std::invalid_argument("solve_banking: need at least " + std::to_string(kMinSamples) +
                                    " complete lap samples");
    }
    std::vector<double> raw(count, 0.0);
    std::vector<std::size_t> defined;
    for (std::size_t idx = 0; idx < count; ++idx) {
        const TrackPoint point = unbanked.eval(lap.s[idx]);
        const Vec3 tan = normalized(point.d1);
        const Vec3 up0 = normalized(point.up - (tan * dot(point.up, tan)));
        const Vec3 right = cross(tan, up0);
        const Vec3 world_up{.x = 0.0, .y = 0.0, .z = 1.0};
        const Vec3 upright = normalized(world_up - (tan * dot(world_up, tan)));
        const Vec3 felt =
            (point.d2 * (lap.v[idx] * lap.v[idx])) + (point.d1 * lap.a[idx]) + (world_up * gravity);
        raw[idx] = std::atan2(dot(felt, right), dot(felt, up0));
        // Points the lead car never passed carry no measurement (v = a = 0 is a placeholder),
        // so they are filled like the negative-g stretches.
        if (lap.reached[idx] && dot(felt, upright) >= kDefinedFraction * gravity) {
            defined.push_back(idx);
        }
    }
    if (defined.empty()) {
        throw std::runtime_error(
            "solve_banking: the felt force points out of the seat everywhere; no bank is defined");
    }
    // Unwrap the defined samples in order of s.
    std::vector<double> bank(count, 0.0);
    bank[defined.front()] = raw[defined.front()];
    for (std::size_t pos = 1; pos < defined.size(); ++pos) {
        const double prev = bank[defined[pos - 1]];
        bank[defined[pos]] = prev + std::remainder(raw[defined[pos]] - prev, kTwoPi);
    }
    // Round the seam: the last defined sample continues into the first one.
    const double last = bank[defined.back()];
    const double wrapped_first = last + std::remainder(bank[defined.front()] - last, kTwoPi);
    if (std::abs(wrapped_first - bank[defined.front()]) > kPi) {
        throw std::runtime_error(
            "solve_banking: the solved bank winds a whole turn round the loop (" +
            describe("turns", (wrapped_first - bank[defined.front()]) / kTwoPi) + ")");
    }
    // Fill each undefined run linearly between the defined samples around it (cyclically; a
    // single defined sample fills the whole loop with its value).
    for (std::size_t pos = 0; pos < defined.size(); ++pos) {
        const std::size_t from = defined[pos];
        const bool wraps = pos + 1 == defined.size();
        const std::size_t upto = wraps ? defined.front() + count : defined[pos + 1];
        const double from_bank = bank[from];
        const double to_bank = wraps ? wrapped_first : bank[upto];
        for (std::size_t idx = from + 1; idx < upto; ++idx) {
            const double frac = static_cast<double>(idx - from) / static_cast<double>(upto - from);
            bank[idx % count] = from_bank + (frac * (to_bank - from_bank));
        }
    }
    return bank;
}

/// Periodic Gaussian smoothing of @p bank (spacing @p spacing) with standard deviation
/// @p sigma metres; the kernel is cut at kGaussianReach·σ and renormalized. The reach is also
/// capped at half the loop (N/2 samples) each side, and the sample opposite (offset N/2 on an
/// even loop) is counted once, so every sample enters at most once: a kernel wider than the loop
/// would only re-add the same samples through the wrap. A huge σ therefore costs one pass over
/// the loop per sample and gives exactly the loop mean.
std::vector<double> smooth(const std::vector<double> &bank, double sigma, double spacing) {
    if (sigma == 0.0) {
        return bank;
    }
    const std::size_t count = bank.size();
    // Compared in floating point before converting: a huge σ/spacing doesn't fit a size_t.
    const std::size_t half_loop = count / 2;
    const double wanted = std::ceil(kGaussianReach * sigma / spacing);
    const std::size_t reach =
        wanted < static_cast<double>(half_loop) ? static_cast<std::size_t>(wanted) : half_loop;
    std::vector<double> weights(reach + 1);
    double total = 0.0;
    for (std::size_t off = 0; off <= reach; ++off) {
        const double dist = static_cast<double>(off) * spacing / sigma;
        weights[off] = std::exp(-0.5 * dist * dist);
        // Offset 0, and offset N/2 on an even loop, name one sample; the others name two.
        const bool single = off == 0 || 2 * off == count;
        total += single ? weights[off] : 2.0 * weights[off];
    }
    std::vector<double> out(count, 0.0);
    for (std::size_t idx = 0; idx < count; ++idx) {
        double sum = weights.front() * bank[idx];
        for (std::size_t off = 1; off <= reach; ++off) {
            const std::size_t ahead = (idx + off) % count;
            const std::size_t behind = (idx + count - off) % count;
            sum += weights[off] * (ahead == behind ? bank[ahead] : bank[ahead] + bank[behind]);
        }
        out[idx] = sum / total;
    }
    return out;
}

/// Clamp the bank step between neighbouring samples of @p bank to @p max_step radians: the mean
/// of the lower and upper max_step-Lipschitz envelopes (see the file comment). Each envelope is
/// a cyclic distance transform: two laps forward then two backward relax every sample against
/// its neighbour, which is exact for the cyclic sample distance.
std::vector<double> clamp_roll_rate(const std::vector<double> &bank, double max_step) {
    const std::size_t count = bank.size();
    std::vector<double> lower = bank;
    std::vector<double> upper = bank;
    for (std::size_t step = 1; step < 2 * count; ++step) {
        const std::size_t idx = step % count;
        const std::size_t prev = (step - 1) % count;
        lower[idx] = std::min(lower[idx], lower[prev] + max_step);
        upper[idx] = std::max(upper[idx], upper[prev] - max_step);
    }
    for (std::size_t step = 2 * count; step > 1; --step) {
        const std::size_t idx = (step - 2) % count;
        const std::size_t next = (step - 1) % count;
        lower[idx] = std::min(lower[idx], lower[next] + max_step);
        upper[idx] = std::max(upper[idx], upper[next] - max_step);
    }
    std::vector<double> out(count);
    for (std::size_t idx = 0; idx < count; ++idx) {
        out[idx] = 0.5 * (lower[idx] + upper[idx]);
    }
    return out;
}

/// Reject options solve_banking can't use (see banking.hpp).
void validate_options(const BankingOptions &options) {
    if (!std::isfinite(options.smooth_sigma_m) || options.smooth_sigma_m < 0.0) {
        throw std::invalid_argument("solve_banking: smooth_sigma_m must be finite and >= 0");
    }
    if (!std::isfinite(options.max_roll_rate_deg_per_m) ||
        !(options.max_roll_rate_deg_per_m > 0.0)) {
        throw std::invalid_argument(
            "solve_banking: max_roll_rate_deg_per_m must be finite and positive");
    }
    if (!std::isfinite(options.tol_deg) || !(options.tol_deg > 0.0)) {
        throw std::invalid_argument("solve_banking: tol_deg must be finite and positive");
    }
    if (options.max_iters < 1) {
        throw std::invalid_argument("solve_banking: max_iters must be at least 1");
    }
}

/// Where the lead car starts: the midpoint of the first Station zone of @p baked, else
/// `start_sh` converted to `s`.
double start_arc(const PlanCurve &plan, const Profile &profile, const BakedTrack &baked,
                 double start_sh) {
    const auto station = std::ranges::find_if(
        baked.zones, [](const Zone &zone) { return zone.kind == ZoneKind::Station; });
    if (station != baked.zones.end()) {
        return 0.5 * (station->s_begin + station->s_end);
    }
    if (!std::isfinite(start_sh) || start_sh < 0.0 || start_sh > plan.length()) {
        throw std::invalid_argument("solve_banking: start_sh must lie on the plan (" +
                                    describe("start_sh", start_sh) + ")");
    }
    return bake_sh_to_s(plan, Elevation(profile.knots, plan.length()), start_sh);
}

} // namespace

LapRecord record_first_pass(const BakedTrack &baked, std::size_t samples, const TrainParams &train,
                            double start_s) {
    if (samples < kMinSamples) {
        throw std::invalid_argument("record_first_pass: need at least " +
                                    std::to_string(kMinSamples) + " samples");
    }
    const Track &track = baked.track;
    const double length = track.length();
    const double spacing = length / static_cast<double>(samples);
    LapRecord out{.s = std::vector<double>(samples),
                  .v = std::vector<double>(samples, 0.0),
                  .a = std::vector<double>(samples, 0.0),
                  .reached = std::vector<bool>(samples, false)};
    for (std::size_t idx = 0; idx < samples; ++idx) {
        out.s[idx] = static_cast<double>(idx) * spacing;
    }

    Simulator sim(track, train, baked.zones, start_s);
    sim.dispatch();
    // The lead car starts at `start` on lap 0, so grid points at or after it are first reached
    // on lap 0 and the others on lap 1. Visit them in that order, by unwrapped position
    // `lap·L + s`, recording each the first time the lead car reaches it.
    const double start = track.wrap(start_s);
    const auto first = std::min(static_cast<std::size_t>(std::ceil(start / spacing)), samples);
    std::size_t done = 0;
    const auto target = [&](std::size_t order) {
        const std::size_t idx = (first + order) % samples;
        return std::pair{idx, out.s[idx] + (first + order >= samples ? length : 0.0)};
    };
    const auto unwrapped = [length](const TrainState &state) {
        return (static_cast<double>(state.lap) * length) + state.s;
    };
    // Record every grid point between the previous and the current state, interpolating v and a
    // linearly in position.
    const auto record = [&](const TrainState &prev, const TrainState &now) {
        const double from = unwrapped(prev);
        const double upto = unwrapped(now);
        while (done < samples && target(done).second <= upto) {
            const auto [idx, pos] = target(done);
            const double frac =
                upto > from ? std::clamp((pos - from) / (upto - from), 0.0, 1.0) : 1.0;
            out.v[idx] = prev.v + (frac * (now.v - prev.v));
            out.a[idx] = prev.a + (frac * (now.a - prev.a));
            out.reached[idx] = true;
            ++done;
        }
    };
    record(sim.state(), sim.state());
    StallDetector stall;
    while (done < samples && !sim.stopped_in_station()) {
        if (sim.state().t >= kMaxLapTime) {
            throw std::runtime_error("record_first_pass: the lap did not finish within " +
                                     std::to_string(static_cast<int>(kMaxLapTime)) +
                                     " simulated seconds (" +
                                     describe("lead car at s", sim.state().s) + ", " +
                                     describe("v", sim.state().v) + ")");
        }
        const TrainState prev = sim.state();
        sim.step();
        record(prev, sim.state());
        // The calibrate stall rule: a train rolling back from a hill it can't clear would
        // otherwise oscillate in the valley until the time cap.
        if (stall.record(sim)) {
            std::ostringstream msg;
            msg << std::fixed << std::setprecision(1)
                << "record_first_pass: STALL at s=" << sim.state().s
                << " (the train rolled back after " << sim.state().t
                << " simulated seconds; a hill is taller than the energy that reaches it)";
            throw std::runtime_error(msg.str());
        }
    }
    return out;
}

std::function<double(double)> bank_function(const BankingResult &result) {
    const std::size_t count = result.s.size();
    if (count < kMinSamples || result.bank_rad.size() != count) {
        throw std::invalid_argument("bank_function: need at least " + std::to_string(kMinSamples) +
                                    " samples and one bank per sample");
    }
    if (!std::isfinite(result.length) || !(result.length > 0.0)) {
        throw std::invalid_argument("bank_function: length must be positive and finite");
    }
    const double spacing = result.length / static_cast<double>(count);
    for (std::size_t idx = 0; idx < count; ++idx) {
        if (!(std::abs(result.s[idx] - (static_cast<double>(idx) * spacing)) <=
              kGridTolerance * spacing)) {
            throw std::invalid_argument("bank_function: the grid is not uniform from 0 (" +
                                        describe("s", result.s[idx]) + ")");
        }
    }
    return PeriodicSpline(result.bank_rad, result.length);
}

BankingResult solve_banking(const PlanCurve &plan, const Profile &profile,
                            const BankingOptions &options) {
    validate_options(options);
    // The heartline (hence s) doesn't depend on the bank, so this bake's frame is the unbanked
    // u0 for every later bake.
    const BakedTrack unbanked = bake_track(plan, profile, [](double /*arc*/) { return 0.0; });
    const double length = unbanked.track.length();
    const auto count = static_cast<std::size_t>(std::ceil(length / kMaxSpacing));
    const double spacing = length / static_cast<double>(count);
    const double start = start_arc(plan, profile, unbanked, options.start_sh);
    const std::vector<OverrideS> overrides = overrides_in_s(plan, profile);
    const double max_step = options.max_roll_rate_deg_per_m * kDegToRad * spacing;
    const Grid grid{.spacing = spacing, .length = length};

    BankingResult result{.s = std::vector<double>(count),
                         .bank_rad = std::vector<double>(count, 0.0),
                         .iterations = 0,
                         .max_change_deg = std::numeric_limits<double>::infinity(),
                         .length = length};
    for (std::size_t idx = 0; idx < count; ++idx) {
        result.s[idx] = static_cast<double>(idx) * spacing;
    }
    // First pass: the overrides on an otherwise unbanked track.
    apply_overrides(result.bank_rad, overrides, grid);

    for (int iter = 1; iter <= options.max_iters; ++iter) {
        const bool flat =
            std::ranges::all_of(result.bank_rad, [](double bank) { return bank == 0.0; });
        const BakedTrack banked =
            flat ? unbanked : bake_track(plan, profile, bank_function(result));
        const LapRecord lap = record_first_pass(banked, count, profile.train, start);
        std::vector<double> bank = target_bank(unbanked.track, lap, profile.train.gravity);
        bank = smooth(bank, options.smooth_sigma_m, spacing);
        bank = smooth(clamp_roll_rate(bank, max_step), kKinkRounding, spacing);
        apply_overrides(bank, overrides, grid);

        double change = 0.0;
        for (std::size_t idx = 0; idx < count; ++idx) {
            change = std::max(change, std::abs(bank[idx] - result.bank_rad[idx]));
        }
        result.bank_rad = std::move(bank);
        result.iterations = iter;
        result.max_change_deg = change / kDegToRad;
        if (result.max_change_deg < options.tol_deg) {
            return result;
        }
    }
    throw std::runtime_error("solve_banking: the bank did not converge in " +
                             std::to_string(options.max_iters) + " passes (" +
                             describe("last max change (deg)", result.max_change_deg) + ")");
}

} // namespace coaster::trackgen
