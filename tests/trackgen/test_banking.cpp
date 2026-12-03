/**
 * @file test_banking.cpp
 * @brief Tests for the physics-derived banking solver: the analytic zero-lateral bank of a
 *        constant-speed flat circle, a negative-g crest that must not flip the bank, a
 *        descending helix whose rotation-minimizing frame drifts from upright, authored overrides
 *        (honoured, with the profile's "positive = left" sign), the roll-rate clamp, and the real
 *        Ride of Steel profile (convergence, roll rate, seam smoothness).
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
#include "trackgen/plan.hpp"
#include "trackgen/profile.hpp"

using namespace coaster;
using namespace coaster::trackgen;
using coaster::test::plan_circle;
using coaster::test::plan_stadium;
using coaster::test::read_repo_file;
using coaster::test::ride_plan;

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

const Profile &ride_profile() {
    static const Profile profile =
        load_profile(read_repo_file("data/ride-of-steel/profile.json"), ride_plan().length());
    return profile;
}

const BankingResult &ride_banking() {
    static const BankingResult result = solve_banking(ride_plan(), ride_profile(), {});
    return result;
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
        CHECK(std::abs(result.bank_rad[idx] - want) * kDeg <= 0.5);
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
        CHECK(std::abs(lap.v[idx] - kSpeed) < 0.01);
        const RiderG felt = rider_g(baked.track.eval(lap.s[idx]), lap.v[idx], lap.a[idx], kGravity);
        CHECK(std::abs(felt.lateral) < 0.02);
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
        CHECK(seat.vertical > 2.0);
        CHECK(std::abs(seat.lateral) < 0.02);
    }
    CHECK(premise);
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
    const double limit = BankingOptions{}.max_roll_rate_deg_per_m + 0.01;
    CHECK(max_roll_rate_deg(circle_banking()) <= limit);
    // Authored overrides may roll faster (the twist rolls 9°/m); the solved bank may not.
    CHECK(max_roll_rate_deg(stadium_banking(), near_override) <= limit);
    CHECK(max_roll_rate_deg(ride_banking()) <= limit);
}

TEST_CASE("trackgen banking: Ride of Steel converges with a smooth bank across the seam") {
    const BankingResult &result = ride_banking();
    CHECK(result.iterations <= BankingOptions{}.max_iters);
    CHECK(result.max_change_deg < BankingOptions{}.tol_deg);
    const BakedTrack baked = bake_track(ride_plan(), ride_profile(), bank_function(result));
    // up' across the seam (last sample to first) steps no more than its neighbouring steps do:
    // a bank that wasn't smooth and periodic at s = 0 / L would kink up there.
    const auto &smp = baked.track.samples();
    const std::size_t last = smp.size() - 1;
    const double seam = norm(smp.front().up_d1 - smp[last].up_d1);
    const double before = norm(smp[last].up_d1 - smp[last - 1].up_d1);
    const double after = norm(smp[1].up_d1 - smp.front().up_d1);
    INFO("seam step " << seam << ", neighbours " << before << ", " << after);
    CHECK(seam <= (2.0 * std::max(before, after)) + 1e-9);
    // The baked track's own roll rate (the spline between the samples included) respects the
    // limit too. The unbanked frame rolls at the constant closure rate, which the bank adds to.
    const BakedTrack unbanked = bake_track(ride_plan(), ride_profile(), zero_bank);
    const TrackSample &flat = unbanked.track.samples().front();
    const double closure_rate = dot(flat.up_d1, cross(flat.d1, flat.up));
    double worst = 0.0;
    for (const TrackSample &sample : smp) {
        const double rate = dot(sample.up_d1, cross(sample.d1, sample.up)) - closure_rate;
        worst = std::max(worst, std::abs(rate) * kDeg);
    }
    CHECK(worst <= BankingOptions{}.max_roll_rate_deg_per_m + 0.01);
}

TEST_CASE("trackgen banking: bank_function is a periodic spline through the samples") {
    BankingResult result;
    result.length = 8.0;
    constexpr std::size_t kSamples = 8;
    for (std::size_t idx = 0; idx < kSamples; ++idx) {
        const double arc = static_cast<double>(idx);
        result.s.push_back(arc);
        result.bank_rad.push_back(std::sin(2.0 * kPi * arc / result.length));
    }
    const auto bank = bank_function(result);
    for (std::size_t idx = 0; idx < kSamples; ++idx) {
        CHECK(bank(result.s[idx]) == doctest::Approx(result.bank_rad[idx]).epsilon(1e-12));
    }
    // Periodic: wraps beyond [0, L) and is continuous at the seam.
    CHECK(bank(8.0 + 1.0) == doctest::Approx(bank(1.0)).epsilon(1e-12));
    CHECK(bank(-1e-9) == doctest::Approx(bank(0.0)).epsilon(1e-6));
    // Bad grids are rejected.
    BankingResult short_grid = result;
    short_grid.s.resize(3);
    short_grid.bank_rad.resize(3);
    CHECK_THROWS_AS(static_cast<void>(bank_function(short_grid)), std::invalid_argument);
    BankingResult mismatch = result;
    mismatch.bank_rad.pop_back();
    CHECK_THROWS_AS(static_cast<void>(bank_function(mismatch)), std::invalid_argument);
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

TEST_CASE("trackgen banking: a lap that never ends is cut off at 600 simulated seconds") {
    // No zones on level track: the train never leaves its start, so it can neither pass every
    // point nor stop in a station.
    Profile prof = circle_profile();
    prof.zones.clear();
    prof.train.cars = 1;
    const BakedTrack baked = bake_track(circle_plan(), prof, zero_bank);
    try {
        static_cast<void>(record_first_pass(baked, 64, prof.train, 0.0));
        FAIL("an endless lap was accepted");
    } catch (const std::runtime_error &err) {
        CHECK(std::string(err.what()).find("600") != std::string::npos);
    }
}
