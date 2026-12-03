/**
 * @file test_ride_invariants.cpp
 * @brief The physics invariants (spec section 8 criteria 1, 7, 8, 9 and 10) on the real Ride of
 *        Steel track baked at build time (RIDE_TRK_PATH): a full ride from the station must
 *        complete and pass every always-hard scorecard check. These are CI gates from day one.
 */
#include <cstdint>
#include <fstream>
#include <iterator>
#include <vector>

#include "calibrate/scorecard.hpp"
#include "coaster/baked.hpp"
#include "doctest/doctest.h"
#include "fixtures.hpp"
#include "trackgen/profile.hpp"

TEST_CASE("a full ride of the real track passes every physics invariant") {
    std::ifstream in(RIDE_TRK_PATH, std::ios::binary);
    REQUIRE_MESSAGE(in.good(), "cannot open " RIDE_TRK_PATH);
    const std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(in)),
                                          std::istreambuf_iterator<char>());
    const coaster::BakedTrack baked = coaster::parse_baked(bytes);
    // Only the train parameters are needed; the 3D length bounds the plan length (s ≥ sh).
    const coaster::trackgen::Profile profile = coaster::trackgen::load_profile(
        coaster::test::read_repo_file("data/ride-of-steel/profile.json"), baked.track.length());

    const coaster::calibrate::RideRun run = coaster::calibrate::run_ride(baked, profile.train);
    CHECK_MESSAGE(run.completed, run.failure);
    const auto checks = coaster::calibrate::score(run, baked, false);
    for (const auto &chk : checks) {
        if (chk.hard) {
            CHECK_MESSAGE(chk.pass, chk.id << ": " << chk.detail);
        }
    }
}
