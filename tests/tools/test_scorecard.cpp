/**
 * @file test_scorecard.cpp
 * @brief Tests for the calibrate scorecard: every hard check (C9-zones included, ruling FR-P5)
 *        flips exactly at its bound, the calibration targets C3–C5 only gate with
 *        `calibration_gates` (C2 doesn't, until better energy-loss data exists), and `run_ride`
 *        reports a stall, rather than looping, when a hill is taller than the lift (Review
 *        Focus 2).
 */
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "calibrate/scorecard.hpp"
#include "coaster/baked.hpp"
#include "doctest/doctest.h"
#include "fixtures.hpp"
#include "nlohmann/json.hpp"
#include "support/test_tracks.hpp"
#include "trackgen/bake.hpp"
#include "trackgen/plan.hpp"
#include "trackgen/profile.hpp"

using coaster::BakedTrack;
using coaster::Marker;
using coaster::calibrate::Check;
using coaster::calibrate::RideRun;
using coaster::calibrate::score;

namespace {

constexpr double kEps = 1e-9;
constexpr double kMph = 0.44704; // m/s per mph

/// A 1640 m straight carrying the ride's timed markers (the track shape doesn't matter to score).
BakedTrack marker_track() {
    BakedTrack baked{.track = coaster::test::straight(1640.0), .zones = {}, .markers = {}};
    baked.markers = {Marker{.name = "lift_crest", .s = 0.0, .target_t_crest = 0.0},
                     Marker{.name = "drop_bottom", .s = 95.0, .target_t_crest = 9.5},
                     Marker{.name = "hill2_crest", .s = 265.0, .target_t_crest = 16.0},
                     Marker{.name = "brakes_begin",
                            .s = 1280.0,
                            .target_t_crest = std::numeric_limits<double>::quiet_NaN()}};
    return baked;
}

/// A run that meets every criterion, with margin.
RideRun good_run() {
    RideRun run;
    run.completed = true;
    run.chain_seconds = 43.0;
    run.max_speed = 73.0 * kMph;
    run.length = 1640.0;
    run.max_vertical_g = 3.5;
    run.min_vertical_g = -0.5;
    run.max_sustained_lateral_g = 0.1;
    run.max_g_step = 0.05;
    run.max_zone_g_step = 0.1;
    run.energy_drift_conservative = 1e-6;
    run.marker_t_crest = {
        {"lift_crest", 0.0}, {"drop_bottom", 9.5}, {"hill2_crest", 16.0}, {"brakes_begin", 66.0}};
    run.crest_min_vertical_g = {{"hill2_crest", -0.4}};
    return run;
}

const Check &find(const std::vector<Check> &checks, const std::string &id) {
    const auto it = std::ranges::find_if(checks, [&](const Check &chk) { return chk.id == id; });
    if (it == checks.end()) {
        throw std::runtime_error("no check " + id);
    }
    return *it;
}

} // namespace

TEST_CASE("a run meeting every criterion passes every check, gated or not") {
    const BakedTrack baked = marker_track();
    for (const bool gates : {false, true}) {
        const std::vector<Check> checks = score(good_run(), baked, gates);
        for (const char *id : {"C1", "C2", "C3", "C4-drop_bottom", "C4-hill2_crest", "C5", "C7-max",
                               "C7-min", "C7-airtime", "C8", "C9", "C9-zones", "C10"}) {
            CHECK_NOTHROW(static_cast<void>(find(checks, id)));
        }
        for (const Check &chk : checks) {
            CHECK_MESSAGE(chk.pass, chk.id << ": " << chk.detail);
        }
    }
}

TEST_CASE("the physics invariants are hard and fail just past their bounds") {
    const BakedTrack baked = marker_track();
    struct Case {
        const char *id;
        void (*at_bound)(RideRun &);
        void (*past_bound)(RideRun &);
    };
    const std::vector<Case> cases = {
        {"C1", [](RideRun &r) { r.energy_drift_conservative = 1e-3 - kEps; },
         [](RideRun &r) { r.energy_drift_conservative = 1e-3 + kEps; }},
        {"C7-max", [](RideRun &r) { r.max_vertical_g = 4.5; },
         [](RideRun &r) { r.max_vertical_g = 4.5 + kEps; }},
        {"C7-min", [](RideRun &r) { r.min_vertical_g = -1.0; },
         [](RideRun &r) { r.min_vertical_g = -1.0 - kEps; }},
        {"C8", [](RideRun &r) { r.max_sustained_lateral_g = 0.3; },
         [](RideRun &r) { r.max_sustained_lateral_g = 0.3 + kEps; }},
        {"C9", [](RideRun &r) { r.max_g_step = 0.5; },
         [](RideRun &r) { r.max_g_step = 0.5 + kEps; }},
        // Ruling FR-P5: the g step while a force zone acts gates with the same 0.5 g bound.
        {"C9-zones", [](RideRun &r) { r.max_zone_g_step = 0.5; },
         [](RideRun &r) { r.max_zone_g_step = 0.5 + kEps; }},
    };
    for (const bool gates : {false, true}) {
        for (const Case &cse : cases) {
            CAPTURE(cse.id);
            CAPTURE(gates);
            RideRun run = good_run();
            cse.at_bound(run);
            CHECK(find(score(run, baked, gates), cse.id).pass);
            cse.past_bound(run);
            const std::vector<Check> checks = score(run, baked, gates);
            CHECK(find(checks, cse.id).hard);
            CHECK_FALSE(find(checks, cse.id).pass);
            CHECK_FALSE(coaster::calibrate::hard_checks_pass(checks));
        }
    }
}

TEST_CASE("the strict bounds fail exactly on the bound: C1 drift < 1e-3, airtime < 0.3 g") {
    const BakedTrack baked = marker_track();
    for (const bool gates : {false, true}) {
        CAPTURE(gates);
        RideRun run = good_run();
        run.energy_drift_conservative = 1e-3;
        const std::vector<Check> checks = score(run, baked, gates);
        CHECK(find(checks, "C1").hard);
        CHECK_FALSE(find(checks, "C1").pass);
        CHECK_FALSE(coaster::calibrate::hard_checks_pass(checks));

        run = good_run();
        run.crest_min_vertical_g = {{"hill2_crest", 0.3}};
        CHECK_FALSE(find(score(run, baked, gates), "C7-airtime").pass);
    }
}

TEST_CASE("a non-finite energy drift or an incomplete ride fails its hard check") {
    const BakedTrack baked = marker_track();
    RideRun run = good_run();
    run.energy_drift_conservative = std::numeric_limits<double>::quiet_NaN();
    CHECK_FALSE(find(score(run, baked, false), "C1").pass);

    run = good_run();
    run.completed = false;
    run.failure = "STALL at s=300.0";
    const std::vector<Check> checks = score(run, baked, false);
    CHECK(find(checks, "C10").hard);
    CHECK_FALSE(find(checks, "C10").pass);
    CHECK(find(checks, "C10").detail.find("STALL at s=300.0") != std::string::npos);
}

TEST_CASE("the soft airtime check never gates") {
    const BakedTrack baked = marker_track();
    RideRun run = good_run();
    run.crest_min_vertical_g = {{"hill2_crest", 0.3}};
    for (const bool gates : {false, true}) {
        const std::vector<Check> checks = score(run, baked, gates);
        CHECK_FALSE(find(checks, "C7-airtime").hard);
        CHECK_FALSE(find(checks, "C7-airtime").pass);
        CHECK(coaster::calibrate::hard_checks_pass(checks));
    }
    run.crest_min_vertical_g = {{"hill2_crest", 0.3 - kEps}};
    CHECK(find(score(run, baked, false), "C7-airtime").pass);
}

TEST_CASE("calibration targets C3-C5 are soft without gates and hard with them") {
    const BakedTrack baked = marker_track();
    // Each target just past its tolerance; brakes_begin has no target, so it is never checked.
    RideRun run = good_run();
    run.max_speed = (75.0 * kMph) + kEps;
    run.chain_seconds = 41.0 - kEps;
    run.length = 1690.0 + kEps;
    run.marker_t_crest = {{"lift_crest", 0.0}, {"drop_bottom", 11.5 + kEps}};
    // hill2_crest was never reached.
    const std::vector<std::string> targets = {"C3", "C4-drop_bottom", "C4-hill2_crest", "C5"};

    const std::vector<Check> soft = score(run, baked, false);
    CHECK(coaster::calibrate::hard_checks_pass(soft));
    for (const std::string &id : targets) {
        CAPTURE(id);
        CHECK_FALSE(find(soft, id).hard);
        CHECK_FALSE(find(soft, id).pass);
    }

    const std::vector<Check> gated = score(run, baked, true);
    CHECK_FALSE(coaster::calibrate::hard_checks_pass(gated));
    for (const std::string &id : targets) {
        CAPTURE(id);
        CHECK(find(gated, id).hard);
        CHECK_FALSE(find(gated, id).pass);
    }
    CHECK(
        std::ranges::none_of(gated, [](const Check &chk) { return chk.id == "C4-brakes_begin"; }));
    // C2 (top speed) is reported but not gated until better energy-loss data exists, with the
    // physics reason in its detail.
    for (const bool gates : {false, true}) {
        CAPTURE(gates);
        const Check top = find(score(run, baked, gates), "C2");
        CHECK_FALSE(top.hard);
        CHECK_FALSE(top.pass);
        CHECK(top.detail.find("not gated until better energy-loss data exists") !=
              std::string::npos);
    }

    // Exactly on every tolerance passes.
    run.max_speed = 71.0 * kMph;
    run.chain_seconds = 45.0;
    run.length = 1590.0;
    run.marker_t_crest = {{"lift_crest", 0.0}, {"drop_bottom", 7.5}, {"hill2_crest", 18.0}};
    CHECK(coaster::calibrate::hard_checks_pass(score(run, baked, true)));
}

TEST_CASE("run_ride rejects a track without a station or a lift_crest marker") {
    BakedTrack baked{.track = coaster::test::flat_circle(100.0), .zones = {}, .markers = {}};
    baked.markers = {Marker{.name = "lift_crest", .s = 0.0, .target_t_crest = 0.0}};
    const coaster::TrainParams train;
    CHECK_THROWS_AS(coaster::calibrate::run_ride(baked, train), std::invalid_argument);
    baked.zones = {coaster::Zone{.kind = coaster::ZoneKind::Station,
                                 .s_begin = 100.0,
                                 .s_end = 140.0,
                                 .target_speed = 1.5,
                                 .max_force = 20000.0,
                                 .gain = 2.0}};
    baked.markers.clear();
    CHECK_THROWS_AS(coaster::calibrate::run_ride(baked, train), std::invalid_argument);
}

// A Station zone may span the seam (`s_begin > s_end`, covering [s_begin, L) and [0, s_end)); the
// ride must start at the midpoint of that wrapped interval, inside the station. On a level circle
// with only the station, the dispatched train is pushed out at 1.5 m/s and coasts past the
// lift_crest marker 5 m beyond the station exit. Started outside the station (at L/2), nothing
// would ever push it and it would never reach the marker.
TEST_CASE("run_ride starts inside a Station zone that spans the seam") {
    BakedTrack baked{.track = coaster::test::flat_circle(1000.0 / (2.0 * std::numbers::pi)),
                     .zones = {},
                     .markers = {}};
    const double length = baked.track.length();
    baked.zones = {coaster::Zone{.kind = coaster::ZoneKind::Station,
                                 .s_begin = length - 50.0,
                                 .s_end = 50.0,
                                 .target_speed = 1.5,
                                 .max_force = 20000.0,
                                 .gain = 2.0}};
    baked.markers = {Marker{.name = "lift_crest", .s = 55.0, .target_t_crest = 0.0}};
    const RideRun run = coaster::calibrate::run_ride(baked, coaster::TrainParams{}, 60.0);
    CHECK_FALSE(run.completed); // it never gets back round to the station
    REQUIRE(run.marker_t_crest.size() == 1);
    CHECK(run.marker_t_crest.front().first == "lift_crest");
}

// Review Focus 2: a Hill 2 crest at 70 m, above the 64.5 m lift crest, can't be cleared. The ride
// must end with a STALL report soon after the rollback instead of running to the 600 s cap. The
// track is baked unbanked with bake_track: the banking solver itself simulates laps and can't
// finish one on this profile, and the bank doesn't change whether the train clears the hill.
TEST_CASE("run_ride reports a stall on a profile whose Hill 2 crest is raised to 70 m") {
    using namespace coaster::trackgen;
    const PlanCurve &plan = coaster::test::ride_plan();
    Profile profile = load_profile(coaster::test::read_repo_file("data/ride-of-steel/profile.json"),
                                   plan.length());
    // Raise the elevation knot nearest the hill2_crest marker to a 70 m level crest.
    const auto marker = std::ranges::find_if(
        profile.markers, [](const MarkerSpec &spec) { return spec.name == "hill2_crest"; });
    REQUIRE(marker != profile.markers.end());
    const auto knot = std::ranges::min_element(
        profile.knots, {}, [&](const ElevationKnot &k) { return std::abs(k.sh - marker->sh); });
    *knot = ElevationKnot{.sh = knot->sh, .z = 70.0, .slope = 0.0, .z2 = 0.0};
    REQUIRE(Elevation(profile.knots, plan.length()).z(knot->sh) == doctest::Approx(70.0));
    const BakedTrack baked = bake_track(plan, profile, [](double /*arc*/) { return 0.0; });

    constexpr double kCap = 600.0;
    const RideRun run = coaster::calibrate::run_ride(baked, profile.train, kCap);
    CHECK_FALSE(run.completed);
    REQUIRE_MESSAGE(run.failure.starts_with("STALL at s="), run.failure);
    // Detected well before the time cap (simulated time, so the check is deterministic): the
    // stall comes about 0.5 s after the train rolls back, near 85 s of simulated ride.
    CHECK(run.sim_seconds > 0.0);
    CHECK(run.sim_seconds < 0.25 * kCap);
    // The train rolls back on the Hill 2 approach: past the drop bottom, short of the crest.
    const auto s_of = [&](const char *name) {
        const auto mark = std::ranges::find_if(baked.markers,
                                               [&](const Marker &mrk) { return mrk.name == name; });
        REQUIRE(mark != baked.markers.end());
        return mark->s;
    };
    const double stall_s = std::stod(run.failure.substr(std::string("STALL at s=").size()));
    CHECK(stall_s > s_of("drop_bottom"));
    CHECK(stall_s < s_of("hill2_crest"));
    CHECK_FALSE(find(score(run, baked, false), "C10").pass);
}

TEST_CASE("scorecard_json lists every check and the measured top speed") {
    const BakedTrack baked = marker_track();
    RideRun run = good_run();
    run.max_g_step = 0.9; // fails C9
    const std::vector<Check> checks = score(run, baked, false);
    const auto doc = nlohmann::json::parse(coaster::calibrate::scorecard_json(checks, run));
    CHECK(doc.at("max_speed_mps").get<double>() == doctest::Approx(73.0 * kMph));
    const auto &listed = doc.at("checks");
    REQUIRE(listed.size() == checks.size());
    for (std::size_t i = 0; i < checks.size(); ++i) {
        CHECK(listed.at(i).at("id").get<std::string>() == checks.at(i).id);
        CHECK(listed.at(i).at("hard").get<bool>() == checks.at(i).hard);
        CHECK(listed.at(i).at("pass").get<bool>() == checks.at(i).pass);
        CHECK(listed.at(i).at("detail").get<std::string>() == checks.at(i).detail);
    }
    CHECK_FALSE(doc.at("checks").at(0).is_null());
}
