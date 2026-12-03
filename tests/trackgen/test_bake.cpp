/**
 * @file test_bake.cpp
 * @brief Tests for the heartline bake: an analytic helix (unit tangent, exact curvature and
 *        position, orthonormal closed frames, the bank as a pure roll on the rotation-minimizing
 *        frame), the Ride of Steel bake at bank 0 (length, frames, zones, markers), and input
 *        validation.
 */
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "coaster/baked.hpp"
#include "coaster/vec3.hpp"
#include "doctest/doctest.h"
#include "fixtures.hpp"
#include "support/test_plans.hpp"
#include "trackgen/bake.hpp"
#include "trackgen/plan.hpp"
#include "trackgen/profile.hpp"

using namespace coaster;
using namespace coaster::trackgen;
using coaster::test::plan_circle;
using coaster::test::read_repo_file;
using coaster::test::ride_plan;

namespace {

constexpr double kPi = std::numbers::pi;

// Helix: plan circle of radius 30 m, heartline rising 8 m per revolution (z' = 8 / 2πr) over the
// first three quarters of the loop. The elevation is periodic, so the last quarter is a smooth
// quintic return to z = 0; the analytic helix checks stay on the rising part.
constexpr double kRadius = 30.0;
constexpr double kRisePerRev = 8.0;
constexpr double kHelixFraction = 0.75;

double helix_slope() { return kRisePerRev / (2.0 * kPi * kRadius); }

const PlanCurve &helix_plan() {
    static const PlanCurve plan = plan_circle(kRadius);
    return plan;
}

Profile helix_profile() {
    const double plan_len = helix_plan().length();
    const double top_sh = kHelixFraction * plan_len;
    Profile prof;
    // Equal slopes and zero curvature at both knots: the quintic Hermite reproduces the line.
    prof.knots = {{.sh = 0.0, .z = 0.0, .slope = helix_slope(), .z2 = 0.0},
                  {.sh = top_sh, .z = helix_slope() * top_sh, .slope = helix_slope(), .z2 = 0.0}};
    return prof;
}

double zero_bank(double /*arc*/) { return 0.0; }

const BakedTrack &helix_bake() {
    static const BakedTrack baked = bake_track(helix_plan(), helix_profile(), zero_bank);
    return baked;
}

/// `|J|` along the rising helix: s = J·sh there.
double helix_jacobian() { return std::sqrt(1.0 + (helix_slope() * helix_slope())); }

const Profile &ride_profile() {
    static const Profile profile =
        load_profile(read_repo_file("data/ride-of-steel/profile.json"), ride_plan().length());
    return profile;
}

const BakedTrack &ride_bake() {
    static const BakedTrack baked = bake_track(ride_plan(), ride_profile(), zero_bank);
    return baked;
}

/// Every stored sample has a unit tangent (1e-9) and a unit up perpendicular to it (1e-6).
void check_orthonormal(const Track &track) {
    for (const TrackSample &smp : track.samples()) {
        INFO("s = " << smp.s);
        CHECK(std::abs(norm(smp.d1) - 1.0) <= 1e-9);
        CHECK(std::abs(norm(smp.up) - 1.0) <= 1e-6);
        CHECK(std::abs(dot(smp.up, smp.d1)) <= 1e-6);
    }
}

/// Roll rate of up about the tangent, `up'·(T × up)`. A rotation-minimizing frame has none; the
/// closure correction adds the constant `−Θ/L`.
double roll_rate(const TrackSample &smp) { return dot(smp.up_d1, cross(smp.d1, smp.up)); }

} // namespace

TEST_CASE("trackgen bake: helix has a unit tangent and the analytic curvature") {
    const Track &track = helix_bake().track;
    const double cee = kRisePerRev / (2.0 * kPi);
    const double curvature = kRadius / ((kRadius * kRadius) + (cee * cee));
    const double rise_end = kHelixFraction * helix_plan().length() * helix_jacobian();
    for (const TrackSample &smp : track.samples()) {
        INFO("s = " << smp.s);
        CHECK(std::abs(norm(smp.d1) - 1.0) <= 1e-9);
        // Away from the knots (where z''' jumps) on the rising part.
        if (smp.s > 1.0 && smp.s < rise_end - 1.0) {
            CHECK(std::abs(norm(smp.d2) - curvature) <= 1e-6);
        }
    }
}

TEST_CASE("trackgen bake: helix samples sit at the analytic arc length") {
    const Track &track = helix_bake().track;
    const double jac = helix_jacobian();
    const double rise_end = kHelixFraction * helix_plan().length() * jac;
    for (double arc = 0.0; arc < rise_end; arc += 7.3) {
        INFO("s = " << arc);
        // On the helix, s = J·sh with constant J; Hermite evaluation between samples included.
        const double sh = arc / jac;
        const PlanPoint plan_pos = helix_plan().point(sh);
        const Vec3 want{.x = plan_pos.x, .y = plan_pos.y, .z = helix_slope() * sh};
        CHECK(norm(track.eval(arc).pos - want) <= 1e-9);
    }
    // bake_sh_to_s integrates the same J.
    const double top_sh = kHelixFraction * helix_plan().length();
    CHECK(std::abs(bake_sh_to_s(helix_plan(),
                                Elevation(helix_profile().knots, helix_plan().length()), top_sh) -
                   (top_sh * jac)) <= 1e-9);
    // Over the whole loop it matches a fine composite Simpson rule. The adaptive rule's first
    // samples (sh = 0, L/4, L/2, 3L/4, L) all land on the helix with equal J, so this also guards
    // against accepting a falsely converged estimate that misses the return segment.
    const Elevation elev(helix_profile().knots, helix_plan().length());
    const auto jac_at = [&elev](double sh) { return std::hypot(1.0, elev.dz(sh)); };
    const int panels = 200000;
    const double width = helix_plan().length() / panels;
    double sum = 0.0;
    for (int idx = 0; idx < panels; ++idx) {
        const double lo = idx * width;
        sum += (jac_at(lo) + (4.0 * jac_at(lo + (0.5 * width))) + jac_at(lo + width)) * width / 6.0;
    }
    CHECK(std::abs(bake_sh_to_s(helix_plan(), elev, helix_plan().length()) - sum) <= 1e-8);
    CHECK(std::abs(track.length() - sum) <= 1e-8);
    // Uniform spacing no larger than ds_max, and the loop closes.
    CHECK(track.spacing() <= 0.25);
    CHECK(std::abs((static_cast<double>(track.samples().size()) * track.spacing()) -
                   track.length()) <= 1e-9);
}

TEST_CASE("trackgen bake: helix frames are orthonormal and close at s = L") {
    const Track &track = helix_bake().track;
    check_orthonormal(track);
    const double eps = 1e-7;
    CHECK(norm(track.eval(0.0).up - track.eval(track.length() - eps).up) <= 1e-6);
    CHECK(norm(track.eval(0.0).pos - track.eval(track.length() - eps).pos) <= 1e-6);
}

TEST_CASE("trackgen bake: the zero-bank frame is rotation-minimizing plus a constant roll") {
    // With bank 0, up is the RMF (no roll about the tangent) plus the closure roll −Θ·s/L, so
    // its roll rate is the same constant everywhere.
    const Track &track = helix_bake().track;
    const double rate0 = roll_rate(track.samples().front());
    for (const TrackSample &smp : track.samples()) {
        INFO("s = " << smp.s);
        CHECK(std::abs(roll_rate(smp) - rate0) <= 1e-6);
    }
    // A non-planar loop has a closure twist, so the roll is really there.
    CHECK(std::abs(rate0) > 1e-6);
}

TEST_CASE("trackgen bake: the bank is a pure roll on top of the zero-bank frame") {
    const double bank = 0.3;
    const BakedTrack banked =
        bake_track(helix_plan(), helix_profile(), [bank](double /*arc*/) { return bank; });
    const auto &flat = helix_bake().track.samples();
    const auto &rolled = banked.track.samples();
    REQUIRE(flat.size() == rolled.size());
    for (std::size_t idx = 0; idx < flat.size(); ++idx) {
        INFO("s = " << flat[idx].s);
        const Vec3 base = flat[idx].up;
        const Vec3 want = (std::cos(bank) * base) + (std::sin(bank) * cross(flat[idx].d1, base));
        CHECK(norm(rolled[idx].up - want) <= 1e-12);
        CHECK(norm(rolled[idx].pos - flat[idx].pos) == 0.0);
    }
}

TEST_CASE("trackgen bake: Ride of Steel at bank 0 has the expected length and valid frames") {
    const Track &track = ride_bake().track;
    INFO("L = " << track.length());
    CHECK(std::abs(track.length() - 1640.0) <= 50.0);
    CHECK(track.spacing() <= 0.25);
    check_orthonormal(track);
    // The zero-bank frame closes and keeps a constant roll rate on the real track too.
    const double eps = 1e-7;
    CHECK(norm(track.eval(0.0).up - track.eval(track.length() - eps).up) <= 1e-6);
    const double rate0 = roll_rate(track.samples().front());
    for (const TrackSample &smp : track.samples()) {
        INFO("s = " << smp.s);
        CHECK(std::abs(roll_rate(smp) - rate0) <= 1e-6);
    }
}

TEST_CASE("trackgen bake: Ride of Steel zones and markers are converted to s") {
    const BakedTrack &baked = ride_bake();
    const double len = baked.track.length();
    REQUIRE(baked.zones.size() == ride_profile().zones.size());
    CHECK(
        std::is_sorted(baked.zones.begin(), baked.zones.end(),
                       [](const Zone &lhs, const Zone &rhs) { return lhs.s_begin < rhs.s_begin; }));
    for (const Zone &zone : baked.zones) {
        INFO("zone [" << zone.s_begin << ", " << zone.s_end << ")");
        CHECK(zone.s_begin >= 0.0);
        CHECK(zone.s_begin < zone.s_end);
        CHECK(zone.s_end < len);
    }
    const auto chain = std::find_if(baked.zones.begin(), baked.zones.end(),
                                    [](const Zone &zone) { return zone.kind == ZoneKind::Chain; });
    REQUIRE(chain != baked.zones.end());
    CHECK(chain->s_end < len);

    REQUIRE(baked.markers.size() == ride_profile().markers.size());
    const auto crest = std::find_if(baked.markers.begin(), baked.markers.end(),
                                    [](const Marker &mark) { return mark.name == "lift_crest"; });
    REQUIRE(crest != baked.markers.end());
    CHECK((crest->s < 1.0 || crest->s > len - 1.0));
    // Markers keep their targets, and their s is the converted sh.
    const Elevation elev(ride_profile().knots, ride_plan().length());
    for (std::size_t idx = 0; idx < baked.markers.size(); ++idx) {
        const MarkerSpec &spec = ride_profile().markers[idx];
        INFO("marker " << spec.name);
        CHECK(baked.markers[idx].name == spec.name);
        CHECK(baked.markers[idx].s == bake_sh_to_s(ride_plan(), elev, spec.sh));
        CHECK(baked.markers[idx].target_t_crest == spec.target_t_crest);
    }
}

TEST_CASE("trackgen bake: zones are sorted by s and converted at the helix arc length") {
    Profile prof = helix_profile();
    // Listed out of order; both lie on the rising helix, where s = J·sh exactly.
    prof.zones = {{.kind = ZoneKind::Brake,
                   .sh_begin = 80.0,
                   .sh_end = 100.0,
                   .target_speed = 2.0,
                   .max_force = 1000.0,
                   .gain = 1.0},
                  {.kind = ZoneKind::Chain,
                   .sh_begin = 10.0,
                   .sh_end = 30.0,
                   .target_speed = 3.0,
                   .max_force = 2000.0,
                   .gain = 2.0}};
    prof.markers = {{.name = "mid", .sh = 50.0, .target_t_crest = 4.0}};
    const BakedTrack baked = bake_track(helix_plan(), prof, zero_bank);
    const double jac = helix_jacobian();
    REQUIRE(baked.zones.size() == 2);
    CHECK(baked.zones[0].kind == ZoneKind::Chain);
    CHECK(std::abs(baked.zones[0].s_begin - (10.0 * jac)) <= 1e-9);
    CHECK(std::abs(baked.zones[0].s_end - (30.0 * jac)) <= 1e-9);
    CHECK(baked.zones[0].target_speed == 3.0);
    CHECK(baked.zones[0].max_force == 2000.0);
    CHECK(baked.zones[0].gain == 2.0);
    CHECK(baked.zones[1].kind == ZoneKind::Brake);
    CHECK(std::abs(baked.zones[1].s_begin - (80.0 * jac)) <= 1e-9);
    REQUIRE(baked.markers.size() == 1);
    CHECK(std::abs(baked.markers[0].s - (50.0 * jac)) <= 1e-9);
    CHECK(baked.markers[0].target_t_crest == 4.0);
}

TEST_CASE("trackgen bake: bad input is rejected") {
    // A non-finite bank yields a non-unit up; the orthonormality check names s.
    const auto nan_bank = [](double arc) {
        return arc > 50.0 ? std::numeric_limits<double>::quiet_NaN() : 0.0;
    };
    try {
        static_cast<void>(bake_track(helix_plan(), helix_profile(), nan_bank));
        FAIL("a NaN bank was accepted");
    } catch (const std::runtime_error &err) {
        CHECK(std::string(err.what()).find("s = ") != std::string::npos);
    }
    CHECK_THROWS_AS(static_cast<void>(bake_track(helix_plan(), helix_profile(), {})),
                    std::invalid_argument);
    for (const double bad : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                             std::numeric_limits<double>::quiet_NaN(), 1e-9, 1e6}) {
        INFO("ds_max = " << bad);
        CHECK_THROWS_AS(
            static_cast<void>(bake_track(helix_plan(), helix_profile(), zero_bank, bad)),
            std::invalid_argument);
    }
    const Elevation elev(helix_profile().knots, helix_plan().length());
    CHECK(bake_sh_to_s(helix_plan(), elev, 0.0) == 0.0);
    CHECK_THROWS_AS(static_cast<void>(bake_sh_to_s(helix_plan(), elev, -0.1)),
                    std::invalid_argument);
    CHECK_THROWS_AS(
        static_cast<void>(bake_sh_to_s(helix_plan(), elev, helix_plan().length() + 0.1)),
        std::invalid_argument);
    CHECK_THROWS_AS(static_cast<void>(
                        bake_sh_to_s(helix_plan(), elev, std::numeric_limits<double>::quiet_NaN())),
                    std::invalid_argument);
}
