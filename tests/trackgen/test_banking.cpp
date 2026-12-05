/**
 * @file test_banking.cpp
 * @brief Tests for the physics-derived banking solver: the analytic zero-lateral bank of a
 *        constant-speed flat circle, a negative-g crest that must not flip the bank, a
 *        descending helix whose rotation-minimizing frame drifts from upright, authored overrides
 *        (honoured, with the profile's "positive = left" sign), the roll-rate clamp, a lap that
 *        stalls or never ends, and the real Ride of Steel track through build_track_from_text
 *        (contents, convergence, roll rate, seam smoothness; one shared build).
 */
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "coaster/baked.hpp"
#include "coaster/rider.hpp"
#include "coaster/track.hpp"
#include "coaster/vec3.hpp"
#include "coaster/zones.hpp"
#include "doctest/doctest.h"
#include "fixtures.hpp"
#include "support/test_plans.hpp"
#include "trackgen/bake.hpp"
#include "trackgen/banking.hpp"
#include "trackgen/pipeline.hpp"
#include "trackgen/plan.hpp"
#include "trackgen/profile.hpp"

using namespace coaster;
using namespace coaster::trackgen;
using coaster::test::plan_circle;
using coaster::test::plan_stadium;
using coaster::test::read_repo_file;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kDeg = 180.0 / kPi;
constexpr double kGravity = 9.80665;
/// Heartline height of level track at station rail level.
constexpr double kLevel = 1.1;
/// Test-track speed held by the full-length tire drive (m/s).
constexpr double kSpeed = 20.0;

double zero_bank(double /*arc*/) { return 0.0; }

/// A tire drive over the whole plan that holds kSpeed. The force cap is high enough to reach
/// speed within about two metres of the start, and the gain keeps it within millimetres per
/// second of the target against drag, friction and the crest's grades.
ZoneSpec full_length_drive(double plan_length) {
    return {.kind = ZoneKind::TireDrive,
            .sh_begin = 0.0,
            .sh_end = plan_length,
            .target_speed = kSpeed,
            .max_force = 1e7,
            .gain = 50.0};
}

/// Periodic distance between arc lengths @p lhs and @p rhs on a loop of length @p length.
double loop_distance(double lhs, double rhs, double length) {
    const double gap = std::fmod(std::abs(lhs - rhs), length);
    return std::min(gap, length - gap);
}

/// Bank angle of @p up relative to the unbanked frame at @p point (bake convention: positive
/// rolls toward `T × u0`, the rider's right).
double frame_bank(const TrackPoint &unbanked, const Vec3 &up) {
    const Vec3 tan = normalized(unbanked.d1);
    const Vec3 up0 = normalized(unbanked.up - (tan * dot(unbanked.up, tan)));
    const Vec3 right = cross(tan, up0);
    return std::atan2(dot(up, right), dot(up, up0));
}

/// Largest roll rate (deg/m) between consecutive samples of @p result (periodic), skipping
/// steps where @p skip returns true for either end.
double max_roll_rate_deg(const BankingResult &result,
                         const std::function<bool(double)> &skip = nullptr) {
    const std::size_t count = result.s.size();
    const double spacing = result.length / static_cast<double>(count);
    double worst = 0.0;
    for (std::size_t idx = 0; idx < count; ++idx) {
        const std::size_t next = (idx + 1) % count;
        if (skip && (skip(result.s[idx]) || skip(result.s[next]))) {
            continue;
        }
        worst = std::max(worst,
                         std::abs(result.bank_rad[next] - result.bank_rad[idx]) * kDeg / spacing);
    }
    return worst;
}

// --- Flat circle at constant speed -----------------------------------------------------------

constexpr double kCircleRadius = 40.0;

const PlanCurve &circle_plan() {
    static const PlanCurve plan = plan_circle(kCircleRadius);
    return plan;
}

Profile circle_profile() {
    const double plan_len = circle_plan().length();
    Profile prof;
    prof.knots = {{.sh = 0.0, .z = kLevel, .slope = 0.0, .z2 = 0.0},
                  {.sh = 0.5 * plan_len, .z = kLevel, .slope = 0.0, .z2 = 0.0}};
    prof.zones = {full_length_drive(plan_len)};
    return prof;
}

BankingOptions circle_options() {
    BankingOptions opt;
    opt.start_sh = 0.0;
    return opt;
}

const BankingResult &circle_banking() {
    static const BankingResult result =
        solve_banking(circle_plan(), circle_profile(), circle_options());
    return result;
}

/// The train starts from rest at s = 0 and is only at speed a couple of metres later, so the
/// first-pass speeds (and hence the solved bank, after smoothing) differ from the steady state
/// within a few smoothing widths of the start.
constexpr double kStartMargin = 40.0;

// --- Descending helix whose rotation-minimizing frame drifts from upright --------------------

// A left helix of radius 25 m descending at 0.15 m/m over the first three quarters of the loop
// (the last quarter climbs back). At 26 m/s the zero-lateral bank is about 70°, and the
// rotation-minimizing frame drifts about 33° from upright toward the outside of the turn, so the
// felt force makes more than 90° with u0 (f·u0 < 0) although the rider is pressed firmly into the
// seat.
constexpr double kHelixRadius = 25.0;
constexpr double kHelixSlope = -0.15;
constexpr double kHelixFraction = 0.75;
constexpr double kHelixSpeed = 26.0;

const PlanCurve &helix_plan() {
    static const PlanCurve plan = plan_circle(kHelixRadius);
    return plan;
}

Profile helix_profile() {
    const double plan_len = helix_plan().length();
    const double bottom = kHelixFraction * plan_len;
    Profile prof;
    prof.knots = {
        {.sh = 0.0, .z = 40.0, .slope = kHelixSlope, .z2 = 0.0},
        {.sh = bottom, .z = 40.0 + (kHelixSlope * bottom), .slope = kHelixSlope, .z2 = 0.0}};
    ZoneSpec drive = full_length_drive(plan_len);
    drive.target_speed = kHelixSpeed;
    prof.zones = {drive};
    return prof;
}

// --- Stadium with a negative-g crest and two overrides -----------------------------------------

constexpr double kStraight = 160.0;
constexpr double kStadiumRadius = 40.0;
// Crest on the first straight: flat at 40 m, top at 80 m, flat again at 120 m. The top's
// z'' = −0.04 /m is steeper than free fall at 20 m/s (g/v² ≈ 0.0245 /m), so the seat pulls the
// rider down there: f·u0 ≈ g − 0.04·v² ≈ −6.2 m/s².
constexpr double kCrestBegin = 40.0;
constexpr double kCrestTop = 80.0;
constexpr double kCrestEnd = 120.0;
constexpr double kCrestHeight = 8.0;
constexpr double kCrestCurvature = -0.04;
// Overrides on the second straight (sh ∈ [285.7, 445.7]): a 180° twist over 40 m (upright,
// inverted at the midpoint, upright), and a 30° roll to the left held over 30 m.
constexpr double kTwistBegin = 300.0;
constexpr double kTwistEnd = 340.0;
constexpr double kHoldBegin = 380.0;
constexpr double kHoldEnd = 410.0;
constexpr double kHoldDeg = 30.0;
constexpr double kOverrideRamp = 10.0;
/// Start on the second half circle, away from the crest and the overrides.
constexpr double kStadiumStart = 500.0;

const PlanCurve &stadium_plan() {
    static const PlanCurve plan = plan_stadium(kStraight, kStadiumRadius);
    return plan;
}

Profile stadium_profile() {
    Profile prof;
    prof.knots = {
        {.sh = kCrestBegin, .z = kLevel, .slope = 0.0, .z2 = 0.0},
        {.sh = kCrestTop, .z = kLevel + kCrestHeight, .slope = 0.0, .z2 = kCrestCurvature},
        {.sh = kCrestEnd, .z = kLevel, .slope = 0.0, .z2 = 0.0}};
    prof.zones = {full_length_drive(stadium_plan().length())};
    const double twist_mid = 0.5 * (kTwistBegin + kTwistEnd);
    prof.bank_overrides = {
        {.sh_begin = kTwistBegin,
         .sh_end = kTwistEnd,
         .sh_bank_deg = {{kTwistBegin, 0.0}, {twist_mid, 180.0}, {kTwistEnd, 0.0}}},
        {.sh_begin = kHoldBegin,
         .sh_end = kHoldEnd,
         .sh_bank_deg = {{kHoldBegin, kHoldDeg}, {kHoldEnd, kHoldDeg}}}};
    return prof;
}

BankingOptions stadium_options() {
    BankingOptions opt;
    opt.start_sh = kStadiumStart;
    return opt;
}

const BankingResult &stadium_banking() {
    static const BankingResult result =
        solve_banking(stadium_plan(), stadium_profile(), stadium_options());
    return result;
}

const BakedTrack &stadium_unbanked() {
    static const BakedTrack baked = bake_track(stadium_plan(), stadium_profile(), zero_bank);
    return baked;
}

const BakedTrack &stadium_banked() {
    static const BakedTrack baked =
        bake_track(stadium_plan(), stadium_profile(), bank_function(stadium_banking()));
    return baked;
}

/// `s` of horizontal arc length @p arc on the stadium track.
double stadium_s(double arc) {
    static const Elevation elev(stadium_profile().knots, stadium_plan().length());
    return bake_sh_to_s(stadium_plan(), elev, arc);
}

/// True inside an override or its blend ramps.
bool near_override(double arc) {
    const double margin = kOverrideRamp + 1.0;
    return (arc > stadium_s(kTwistBegin) - margin && arc < stadium_s(kTwistEnd) + margin) ||
           (arc > stadium_s(kHoldBegin) - margin && arc < stadium_s(kHoldEnd) + margin);
}

// --- Ride of Steel ----------------------------------------------------------------------------

/// The repository track through the whole pipeline, built once per process. Under ASan the fit
/// and banking solve take minutes, and doctest_discover_tests runs every TEST_CASE in its own
/// process, so all the Ride of Steel build checks share one TEST_CASE (with SUBCASEs) and this
/// cache.
const BuiltTrack &ride_built() {
    static const BuiltTrack built =
        build_track_from_text({.osm_geojson = read_repo_file("docs/research/osm-track.geojson"),
                               .profile_json = read_repo_file("data/ride-of-steel/profile.json")});
    return built;
}

} // namespace

TEST_CASE("trackgen banking: a constant-speed flat circle gets the analytic bank") {
    const BankingResult &result = circle_banking();
    REQUIRE(result.s.size() == result.bank_rad.size());
    CHECK(result.iterations >= 1);
    CHECK(result.max_change_deg < circle_options().tol_deg);
    // Spacing at most 1 m, uniform from 0.
    REQUIRE(result.s.size() >= 4);
    CHECK(result.s.front() == 0.0);
    CHECK(result.length / static_cast<double>(result.s.size()) <= 1.0);
    // tan φ = v²/(r·g). The circle turns left, so the bank rolls up toward the rider's left:
    // negative in the bake convention.
    const double want = -std::atan(kSpeed * kSpeed / (kCircleRadius * kGravity));
    for (std::size_t idx = 0; idx < result.s.size(); ++idx) {
        if (loop_distance(result.s[idx], 0.0, result.length) < kStartMargin) {
            continue;
        }
        INFO("s = " << result.s[idx]);
        // The drive holds v within 2 mm/s of 20 m/s (drag and friction over gain·mass), which
        // moves the bank by about 0.006°; 0.05° leaves room for that and still catches a wrong
        // radius, speed or sign (a sign error is 91° off). The brief allows 0.5°.
        CHECK(std::abs(result.bank_rad[idx] - want) * kDeg <= 0.05);
    }
}

TEST_CASE("trackgen banking: the banked flat circle has no lateral g at speed") {
    const BakedTrack baked =
        bake_track(circle_plan(), circle_profile(), bank_function(circle_banking()));
    const LapRecord lap =
        record_first_pass(baked, circle_banking().s.size(), circle_profile().train, 0.0);
    REQUIRE(lap.s.size() == circle_banking().s.size());
    for (std::size_t idx = 0; idx < lap.s.size(); ++idx) {
        if (loop_distance(lap.s[idx], 0.0, baked.track.length()) < kStartMargin) {
            continue;
        }
        INFO("s = " << lap.s[idx]);
        // Steady-state drive error is about 2 mm/s (see above).
        CHECK(std::abs(lap.v[idx] - kSpeed) < 0.01);
        // The brief allows 0.02 g. The bank is within 0.006° of ideal, leaving about 1e-4 g;
        // 1e-3 g catches a bank 0.04° off.
        const RiderG felt = rider_g(baked.track.eval(lap.s[idx]), lap.v[idx], lap.a[idx], kGravity);
        CHECK(std::abs(felt.lateral) < 1e-3);
    }
}

TEST_CASE("trackgen banking: a helix that drifts from upright still gets its zero-lateral bank") {
    BankingOptions opt;
    opt.start_sh = 0.0;
    const BankingResult result = solve_banking(helix_plan(), helix_profile(), opt);
    const BakedTrack unbanked = bake_track(helix_plan(), helix_profile(), zero_bank);
    const BakedTrack baked = bake_track(helix_plan(), helix_profile(), bank_function(result));
    const LapRecord lap = record_first_pass(baked, result.s.size(), helix_profile().train, 0.0);
    // Mid-descent: past the start's speed-up, and three smoothing widths clear of the bottom knot.
    const double bottom = kHelixFraction * helix_plan().length();
    const double from = kStartMargin + 5.0;
    const double upto = bake_sh_to_s(
        helix_plan(), Elevation(helix_profile().knots, helix_plan().length()), bottom - 25.0);
    REQUIRE(upto - from > 40.0);
    bool premise = false;
    for (std::size_t idx = 0; idx < lap.s.size(); ++idx) {
        const double arc = lap.s[idx];
        if (arc < from || arc > upto) {
            continue;
        }
        INFO("s = " << arc);
        // The premise: the felt force points away from u0, yet the seat pushes hard.
        const TrackPoint flat = unbanked.track.eval(arc);
        const Vec3 felt = (flat.d2 * (lap.v[idx] * lap.v[idx])) + (flat.d1 * lap.a[idx]) +
                          Vec3{.x = 0.0, .y = 0.0, .z = kGravity};
        premise = premise || dot(felt, normalized(flat.up)) < 0.0;
        const RiderG seat = rider_g(baked.track.eval(arc), lap.v[idx], lap.a[idx], kGravity);
        // v²/(r·g) ≈ 2.8 sideways and about 1 g down make |f| ≈ 2.9 g, all of it into the seat
        // once banked; > 2 g shows the rider is pressed into the seat, not in airtime.
        CHECK(seat.vertical > 2.0);
        // The brief's 0.02 g circle limit. Treating these samples as undefined (the bug this
        // pins) leaves 0.8–1.0 g.
        CHECK(std::abs(seat.lateral) < 0.02);
    }
    CHECK(premise);
}

TEST_CASE("trackgen banking: the stadium fixture heads east at sh = 0 with its corners in place") {
    const PlanCurve &plan = stadium_plan();
    // sh = 0 is itself a corner (the second half circle ends there), so the heading is checked
    // along the straight below, where it must be exactly east.
    CHECK(std::abs(plan.point(0.0).x) <= 1e-9);
    CHECK(std::abs(plan.point(0.0).y) <= 1e-9);
    // Knot spans are under 2 m and the cubic B-spline blends four coefficients, so each corner
    // is rounded over at most ±4 m about its nominal sh. Outside that the first straight is
    // exactly straight and the half circle exactly of radius kStadiumRadius. A corner shifted
    // by one span puts curvature inside the straight's checked range.
    for (double arc = 4.0; arc <= kStraight - 4.0; arc += 0.5) {
        INFO("sh = " << arc);
        CHECK(std::abs(std::remainder(plan.heading(arc), 2.0 * kPi)) <= 1e-12);
        CHECK(std::abs(plan.curvature(arc)) <= 1e-12);
    }
    const double turn_end = kStraight + (kPi * kStadiumRadius);
    for (double arc = kStraight + 4.0; arc <= turn_end - 4.0; arc += 0.5) {
        INFO("sh = " << arc);
        CHECK(std::abs(plan.curvature(arc) - (1.0 / kStadiumRadius)) <= 1e-12);
    }
}

TEST_CASE("trackgen banking: a negative-g crest holds its neighbours' bank, no 180° flip") {
    const BankingResult &result = stadium_banking();
    // The premise: at the top the felt force points out of the seat of the unbanked car.
    const TrackPoint top = stadium_unbanked().track.eval(stadium_s(kCrestTop));
    const Vec3 felt = (top.d2 * (kSpeed * kSpeed)) + Vec3{.x = 0.0, .y = 0.0, .z = kGravity};
    REQUIRE(dot(felt, top.up) < 0.0);

    const auto bank_at = bank_function(result);
    const double before = bank_at(stadium_s(kCrestBegin - 10.0));
    const double after = bank_at(stadium_s(kCrestEnd + 10.0));
    for (std::size_t idx = 0; idx < result.s.size(); ++idx) {
        const double arc = result.s[idx];
        INFO("s = " << arc << ", bank = " << result.bank_rad[idx] * kDeg << " deg");
        if (arc >= stadium_s(kCrestBegin) && arc <= stadium_s(kCrestEnd)) {
            // The brief's 5°. On the straight the defined neighbours bank about 0°, so the fill
            // gives about 0°; the failure this catches is a flip toward 180°.
            CHECK(std::abs(result.bank_rad[idx] - before) * kDeg <= 5.0);
            CHECK(std::abs(result.bank_rad[idx] - after) * kDeg <= 5.0);
        }
        // Nowhere outside the inverted twist does the solved bank flip over.
        if (!near_override(arc)) {
            CHECK(std::abs(result.bank_rad[idx]) < 0.5 * kPi);
        }
    }
}

TEST_CASE("trackgen banking: a 180° twist override is honoured at its midpoint") {
    const double mid = stadium_s(0.5 * (kTwistBegin + kTwistEnd));
    // Positive override angles roll left, i.e. negative in the bake convention.
    CHECK(std::abs((bank_function(stadium_banking())(mid) * kDeg) + 180.0) <= 1.0);
    const double rolled = frame_bank(stadium_unbanked().track.eval(mid),
                                     normalized(stadium_banked().track.eval(mid).up));
    CHECK(std::abs(std::abs(rolled * kDeg) - 180.0) <= 1.0);
}

TEST_CASE("trackgen banking: a positive override rolls up toward the rider's left") {
    const double mid = stadium_s(0.5 * (kHoldBegin + kHoldEnd));
    const TrackPoint flat = stadium_unbanked().track.eval(mid);
    const Vec3 up = normalized(stadium_banked().track.eval(mid).up);
    const Vec3 tan = normalized(flat.d1);
    const Vec3 l0 = cross(tan, normalized(flat.up));
    CHECK(dot(up, l0) < 0.0);
    // Rider's left in rider.hpp terms is up × t; up leans that way.
    CHECK(dot(up, cross(normalized(flat.up), tan)) > 0.0);
    CHECK(std::abs((frame_bank(flat, up) * kDeg) + kHoldDeg) <= 1.0);
}

TEST_CASE("trackgen banking: the solved roll rate never exceeds the limit") {
    // The clamp bounds every sample step exactly, and the kink rounding can't enlarge one, so
    // only floating-point rounding is left; 0.01°/m (the brief's margin) is far above that.
    const double limit = BankingOptions{}.max_roll_rate_deg_per_m + 0.01;
    CHECK(max_roll_rate_deg(circle_banking()) <= limit);
    // Authored overrides may roll faster (the twist rolls 9°/m); the solved bank may not.
    CHECK(max_roll_rate_deg(stadium_banking(), near_override) <= limit);
    // The Ride of Steel bank is checked in the shared-build test case below.
}

namespace {

/// The converged Ride of Steel bank is smooth across the seam, and the baked track's roll rate
/// (the spline between samples included) stays within the limit.
void check_ride_bank_smooth(const BuiltTrack &built) {
    const BankingResult &result = built.banking;
    CHECK(result.iterations <= BankingOptions{}.max_iters);
    CHECK(result.max_change_deg < BankingOptions{}.tol_deg);
    // build_track_from_text baked exactly bake_track(plan, profile, bank_function(banking)).
    const BakedTrack &baked = built.baked;
    // up' across the seam (last sample to first) steps no more than its neighbouring steps do.
    // For a C2 bank, consecutive up' steps differ only by O(h²·up⁗), so twice the larger
    // neighbour is ample headroom. A kink in the bank at the seam adds its whole jump in slope
    // to this one step (0.035 rad/m for a 2°/m jump, against neighbour steps of about 1e-3).
    const auto &smp = baked.track.samples();
    const std::size_t last = smp.size() - 1;
    const double seam = norm(smp.front().up_d1 - smp[last].up_d1);
    const double before = norm(smp[last].up_d1 - smp[last - 1].up_d1);
    const double after = norm(smp[1].up_d1 - smp.front().up_d1);
    INFO("seam step " << seam << ", neighbours " << before << ", " << after);
    CHECK(seam <= (2.0 * std::max(before, after)) + 1e-9);
    // The baked track's own roll rate (the spline between the samples included) respects the
    // limit too. The unbanked frame rolls at the constant closure rate, which the bank adds to.
    const BakedTrack unbanked = bake_track(built.plan, built.profile, zero_bank);
    const TrackSample &flat = unbanked.track.samples().front();
    const double closure_rate = dot(flat.up_d1, cross(flat.d1, flat.up));
    double worst = 0.0;
    for (const TrackSample &sample : smp) {
        const double rate = dot(sample.up_d1, cross(sample.d1, sample.up)) - closure_rate;
        worst = std::max(worst, std::abs(rate) * kDeg);
    }
    // The same 0.01°/m margin as the sample check. Without the kink rounding the spline
    // overshoots to 2.03–2.25°/m.
    CHECK(worst <= BankingOptions{}.max_roll_rate_deg_per_m + 0.01);
}

} // namespace

TEST_CASE("trackgen banking: Ride of Steel builds once from the repository files") {
    const BuiltTrack &built = ride_built();

    SUBCASE("build_track_from_text bakes the right length, zones and markers") {
        CHECK(std::abs(built.baked.track.length() - 1640.0) <= 50.0);
        CHECK(built.baked.zones.size() == 5);
        CHECK(built.baked.markers.size() == 11);
        CHECK(built.profile.zones.size() == 5);
        CHECK(built.banking.iterations >= 1);
        CHECK(built.banking.length == doctest::Approx(built.baked.track.length()));
    }

    SUBCASE("the solved roll rate never exceeds the limit") {
        // As in the circle and stadium case above: 0.01°/m over the limit is far above rounding.
        CHECK(max_roll_rate_deg(built.banking) <= BankingOptions{}.max_roll_rate_deg_per_m + 0.01);
    }

    SUBCASE("it converges with a smooth bank across the seam") { check_ride_bank_smooth(built); }
}

TEST_CASE("trackgen banking: bank_function is a periodic C2 spline through the samples") {
    // cos over one period of 8 samples: f'' = −(2π/8)² ≠ 0 at the seam, so a natural or
    // clamped (non-periodic) spline gets the seam wrong.
    BankingResult result;
    result.length = 8.0;
    constexpr std::size_t kSamples = 8;
    const double freq = 2.0 * kPi / result.length;
    for (std::size_t idx = 0; idx < kSamples; ++idx) {
        const double arc = static_cast<double>(idx);
        result.s.push_back(arc);
        result.bank_rad.push_back(std::cos(freq * arc));
    }
    const auto bank = bank_function(result);
    for (std::size_t idx = 0; idx < kSamples; ++idx) {
        // Interpolates: exact at the knots up to rounding.
        CHECK(std::abs(bank(result.s[idx]) - result.bank_rad[idx]) <= 1e-12);
    }
    // Between the knots it follows cos to the cubic-spline bound h⁴·max|f⁗|/384 ≈ 1e-3
    // (h = 1, f⁗ = (2π/8)⁴ ≈ 0.38); wrong second derivatives anywhere break this.
    for (double arc = -4.0; arc < 12.0; arc += 0.125) {
        INFO("s = " << arc);
        CHECK(std::abs(bank(arc) - std::cos(freq * arc)) <= 1.5e-3);
    }
    // C1 and C2 across the seam: one-sided differences just below and above s = 0 (≡ L) agree.
    // For a C2 spline they differ by O(δ·f'') and O(δ·f‴); a kink or a curvature jump at the
    // seam shows up as an O(0.1–1) difference.
    const double step = 1e-3;
    const double right_d1 = (bank(step) - bank(0.0)) / step;
    const double left_d1 = (bank(0.0) - bank(-step)) / step;
    CHECK(std::abs(right_d1 - left_d1) <= 1e-3);
    const double right_d2 = (bank(2.0 * step) - (2.0 * bank(step)) + bank(0.0)) / (step * step);
    const double left_d2 = (bank(0.0) - (2.0 * bank(-step)) + bank(-2.0 * step)) / (step * step);
    CHECK(std::abs(right_d2 - left_d2) <= 1e-2);
    // And they match cos at the seam, f' = 0 and f'' = −(2π/8)² ≈ −0.62, to the spline's
    // accuracy (a few percent on 8 samples per period).
    CHECK(std::abs(right_d1) <= 1e-2);
    CHECK(std::abs(right_d2 + (freq * freq)) <= 0.05);
    // Bad grids are rejected.
    BankingResult short_grid = result;
    short_grid.s.resize(3);
    short_grid.bank_rad.resize(3);
    CHECK_THROWS_AS(static_cast<void>(bank_function(short_grid)), std::invalid_argument);
    BankingResult mismatch = result;
    mismatch.bank_rad.pop_back();
    CHECK_THROWS_AS(static_cast<void>(bank_function(mismatch)), std::invalid_argument);
    BankingResult uneven = result;
    uneven.s[3] += 0.25;
    CHECK_THROWS_AS(static_cast<void>(bank_function(uneven)), std::invalid_argument);
    BankingResult no_length = result;
    no_length.length = 0.0;
    CHECK_THROWS_AS(static_cast<void>(bank_function(no_length)), std::invalid_argument);
}

TEST_CASE("trackgen banking: bad options are rejected") {
    const auto rejects = [](const BankingOptions &opt) {
        CHECK_THROWS_AS(static_cast<void>(solve_banking(circle_plan(), circle_profile(), opt)),
                        std::invalid_argument);
    };
    BankingOptions opt = circle_options();
    opt.smooth_sigma_m = -1.0;
    rejects(opt);
    opt = circle_options();
    opt.max_roll_rate_deg_per_m = 0.0;
    rejects(opt);
    opt = circle_options();
    opt.tol_deg = 0.0;
    rejects(opt);
    opt = circle_options();
    opt.max_iters = 0;
    rejects(opt);
    // No Station zone: the train starts at start_sh, which must lie on the plan.
    opt = circle_options();
    opt.start_sh = circle_plan().length() + 1.0;
    rejects(opt);
}

TEST_CASE("trackgen banking: a bank that hasn't converged within max_iters throws") {
    // The first pass moves the circle's bank from 0 to about −45.6°, far above tol_deg.
    BankingOptions opt = circle_options();
    opt.max_iters = 1;
    CHECK_THROWS_AS(static_cast<void>(solve_banking(circle_plan(), circle_profile(), opt)),
                    std::runtime_error);
}

TEST_CASE("trackgen banking: a smoothing width beyond the loop averages over the whole loop") {
    // The kernel's reach is capped at half the loop on each side, so even an absurd width costs
    // one pass over the loop per sample and tends to the loop mean: on the circle, a constant
    // bank.
    for (const double sigma : {1e6, 1e300}) {
        INFO("sigma = " << sigma);
        BankingOptions opt = circle_options();
        opt.smooth_sigma_m = sigma;
        const BankingResult result = solve_banking(circle_plan(), circle_profile(), opt);
        const auto [low, high] = std::ranges::minmax(result.bank_rad);
        // The kernel is flat to 1e-12 (σ = 1e6) or exactly (σ = 1e300) and covers every sample
        // once, so every sample gets the same mean up to rounding.
        CHECK((high - low) * kDeg <= 1e-6);
        // The mean is the steady-state bank, pulled by under 1° by the slow first metres.
        const double want = -std::atan(kSpeed * kSpeed / (kCircleRadius * kGravity));
        CHECK(std::abs(high - want) * kDeg <= 1.0);
    }
}

TEST_CASE("trackgen banking: a lap that never ends is cut off at 600 simulated seconds") {
    // A chain held at 0 m/s over the whole level loop: the train never leaves its start, so it
    // can neither pass every point nor stop in a station. A chain is a driving zone, so standing
    // still on it isn't a stall, and only the time cap ends the lap.
    Profile prof = circle_profile();
    prof.zones = {{.kind = ZoneKind::Chain,
                   .sh_begin = 0.0,
                   .sh_end = circle_plan().length(),
                   .target_speed = 0.0,
                   .max_force = 1e6,
                   .gain = 20.0}};
    prof.train.cars = 1;
    const BakedTrack baked = bake_track(circle_plan(), prof, zero_bank);
    try {
        static_cast<void>(record_first_pass(baked, 64, prof.train, 0.0));
        FAIL("an endless lap was accepted");
    } catch (const std::runtime_error &err) {
        CHECK(std::string(err.what()).find("600") != std::string::npos);
    }
}

TEST_CASE("trackgen banking: a hill the train can't clear is reported as a STALL, not a timeout") {
    // The station pushes a one-car train out at 5 m/s (1.3 m of climb) towards a 9 m hill
    // halfway round the level circle. It rolls back on the approach; with no Chain, TireDrive or
    // Station zone acting, v <= 0 for over 0.5 s is the calibrate stall rule, and the banking
    // lap must stop there and name the place instead of running to the 600 s cap.
    const double plan_len = circle_plan().length();
    Profile prof = circle_profile();
    prof.knots = {{.sh = 0.0, .z = kLevel, .slope = 0.0, .z2 = 0.0},
                  {.sh = 0.3 * plan_len, .z = kLevel, .slope = 0.0, .z2 = 0.0},
                  {.sh = 0.5 * plan_len, .z = kLevel + 9.0, .slope = 0.0, .z2 = 0.0},
                  {.sh = 0.7 * plan_len, .z = kLevel, .slope = 0.0, .z2 = 0.0}};
    prof.zones = {{.kind = ZoneKind::Station,
                   .sh_begin = 0.0,
                   .sh_end = 30.0,
                   .target_speed = 5.0,
                   .max_force = 1e6,
                   .gain = 2.0}};
    prof.train.cars = 1;
    try {
        static_cast<void>(solve_banking(circle_plan(), prof, {}));
        FAIL("a lap that rolls back from the hill was accepted");
    } catch (const std::runtime_error &err) {
        const std::string what = err.what();
        INFO(what);
        const std::string tag = "STALL at s=";
        const auto at = what.find(tag);
        REQUIRE(at != std::string::npos);
        // It rolls back on the climb: past the station, short of the crest.
        const double stall_s = std::stod(what.substr(at + tag.size()));
        CHECK(stall_s > 30.0);
        CHECK(stall_s < 0.5 * plan_len);
    }
}

TEST_CASE("trackgen banking: samples the lead car never reaches are flagged, not zero-speed data") {
    // A station at sh [0, 40) on the flat circle, a tire drive at 10 m/s from 40 m to 30 m
    // before the loop closes (so no car is driven while the train stops), and free rolling in
    // between. The last car is short of the platform at dispatch, so the tires hold the
    // returning train at the station entrance. The lead car stops about 5 m in (10/2 m),
    // short of its 20 m starting position.
    const double plan_len = circle_plan().length();
    Profile prof = circle_profile();
    prof.train.car_pitch = 3.25;
    prof.zones = {{.kind = ZoneKind::Station,
                   .sh_begin = 0.0,
                   .sh_end = 40.0,
                   .target_speed = 10.0,
                   .max_force = 1e6,
                   .gain = 2.0},
                  {.kind = ZoneKind::TireDrive,
                   .sh_begin = 40.0,
                   .sh_end = plan_len - 30.0,
                   .target_speed = 10.0,
                   .max_force = 1e6,
                   .gain = 50.0}};
    const BakedTrack baked = bake_track(circle_plan(), prof, zero_bank);
    const double start = 20.0;
    const LapRecord lap = record_first_pass(baked, circle_banking().s.size(), prof.train, start);
    REQUIRE(lap.reached.size() == lap.s.size());
    std::size_t unreached = 0;
    for (std::size_t idx = 0; idx < lap.s.size(); ++idx) {
        INFO("s = " << lap.s[idx] << ", v = " << lap.v[idx]);
        if (!lap.reached[idx]) {
            ++unreached;
            // Only the station metres between the stop and the start are never passed.
            CHECK(lap.s[idx] > 1.0);
            CHECK(lap.s[idx] < start);
        } else if (lap.s[idx] > start + 1.0) {
            // Everything else was really passed, at speed.
            CHECK(lap.v[idx] > 0.1);
        }
    }
    // About 15 of the 20 metres between the stop and the start (1 m samples).
    CHECK(unreached >= 10);
    CHECK(unreached <= 18);
    // The solver fills them from their neighbours instead of reading v = 0, and converges.
    const BankingOptions opt;
    const BankingResult result = solve_banking(circle_plan(), prof, opt);
    CHECK(result.max_change_deg < opt.tol_deg);
}
