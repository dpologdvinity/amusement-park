/**
 * @file test_ride_invariants.cpp
 * @brief The physics invariants (spec section 8 criteria 1, 7, 8, 9 and 10) and, with
 *        `calibration_gates`, the calibration targets C3–C5 on the real Ride of Steel track baked
 *        at build time (RIDE_TRK_PATH): a full ride from the station must complete and pass every
 *        hard scorecard check.
 */
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "calibrate/scorecard.hpp"
#include "coaster/baked.hpp"
#include "coaster/train.hpp"
#include "doctest/doctest.h"
#include "fixtures.hpp"
#include "trackgen/profile.hpp"

namespace {

/// The calibration targets C3–C5 gate this test as well as the physics invariants (C2, the top
/// speed, is only reported until better energy-loss data exists). Kept in step with `--gates`
/// in CI.
constexpr bool calibration_gates = true;

/// The real track baked at build time.
coaster::BakedTrack ride_track() {
    std::ifstream in(RIDE_TRK_PATH, std::ios::binary);
    REQUIRE_MESSAGE(in.good(), "cannot open " RIDE_TRK_PATH);
    const std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(in)),
                                          std::istreambuf_iterator<char>());
    return coaster::parse_baked(bytes);
}

/// The train of `profile.json`; the 3D length bounds the plan length (s ≥ sh).
coaster::TrainParams ride_train(const coaster::BakedTrack &baked) {
    return coaster::trackgen::load_profile(
               coaster::test::read_repo_file("data/ride-of-steel/profile.json"),
               baked.track.length())
        .train;
}

} // namespace

TEST_CASE("a full ride of the real track passes every physics invariant") {
    const coaster::BakedTrack baked = ride_track();
    const coaster::calibrate::RideRun run = coaster::calibrate::run_ride(baked, ride_train(baked));
    CHECK_MESSAGE(run.completed, run.failure);
    const auto checks = coaster::calibrate::score(run, baked, calibration_gates);
    // Pin the always-hard checks by id, so a dropped or relabelled check can't pass vacuously.
    for (const char *id : {"C1", "C7-max", "C7-min", "C8", "C9", "C9-zones", "C10"}) {
        CAPTURE(id);
        const auto chk = std::ranges::find_if(
            checks, [&](const coaster::calibrate::Check &entry) { return entry.id == id; });
        REQUIRE(chk != checks.end());
        CHECK(chk->hard);
        CHECK_MESSAGE(chk->pass, chk->id << ": " << chk->detail);
    }
    // With the gates on, pin the calibration targets too: C3, C5 and one hard C4 row for every
    // timed marker, so a dropped or softened target can't pass silently. C2 is not gated.
    if (calibration_gates) {
        for (const char *id : {"C3", "C5"}) {
            CAPTURE(id);
            const auto chk = std::ranges::find_if(
                checks, [&](const coaster::calibrate::Check &entry) { return entry.id == id; });
            REQUIRE(chk != checks.end());
            CHECK(chk->hard);
        }
        std::size_t timed = 0;
        for (const coaster::Marker &marker : baked.markers) {
            if (marker.name == "lift_crest" || std::isnan(marker.target_t_crest)) {
                continue;
            }
            ++timed;
            const std::string id = "C4-" + marker.name;
            CAPTURE(id);
            const auto chk = std::ranges::find_if(
                checks, [&](const coaster::calibrate::Check &entry) { return entry.id == id; });
            REQUIRE(chk != checks.end());
            CHECK(chk->hard);
        }
        CHECK(timed == 10);
    }
    for (const auto &chk : checks) {
        if (chk.hard) {
            CHECK_MESSAGE(chk.pass, chk.id << ": " << chk.detail);
        }
    }
}

TEST_CASE("a conservative lap cut short by max_sim_seconds reports a NaN drift") {
    const coaster::BakedTrack baked = ride_track();
    // One simulated second covers about 5 m of the ~1600 m lap.
    const coaster::calibrate::RideRun run =
        coaster::calibrate::run_ride(baked, ride_train(baked), 1.0);
    CHECK(run.failure == "TIMEOUT");
    CHECK(std::isnan(run.energy_drift_conservative));
    CHECK(run.sim_seconds == doctest::Approx(1.0).epsilon(1e-6));
}
