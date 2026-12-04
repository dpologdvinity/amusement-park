/**
 * @file test_ride_invariants.cpp
 * @brief The physics invariants (spec section 8 criteria 1, 7, 8, 9 and 10) on the real Ride of
 *        Steel track baked at build time (RIDE_TRK_PATH): a full ride from the station must
 *        complete and pass every always-hard scorecard check. These are CI gates from day one.
 */
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <vector>

#include "calibrate/scorecard.hpp"
#include "coaster/baked.hpp"
#include "coaster/train.hpp"
#include "doctest/doctest.h"
#include "fixtures.hpp"
#include "trackgen/profile.hpp"

namespace {

/// Whether the calibration targets (C2–C5) gate this test as well as the physics invariants.
/// Off: C2 (top speed) is still out of range after the calibration pass; see the blockers at the
/// top of docs/research/calibration-report.md. Flip together with `--gates` in CI.
constexpr bool calibration_gates = false;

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
    for (const char *id : {"C1", "C7-max", "C7-min", "C8", "C9", "C10"}) {
        CAPTURE(id);
        const auto chk = std::ranges::find_if(
            checks, [&](const coaster::calibrate::Check &entry) { return entry.id == id; });
        REQUIRE(chk != checks.end());
        CHECK(chk->hard);
        CHECK_MESSAGE(chk->pass, chk->id << ": " << chk->detail);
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
