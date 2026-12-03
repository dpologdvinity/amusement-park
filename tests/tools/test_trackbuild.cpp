/**
 * @file test_trackbuild.cpp
 * @brief Checks the track baked at build time by the `trackbuild` CLI (RIDE_TRK_PATH): it must
 *        parse, have the ride's length, and carry the profile's zones and markers.
 */
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <cstdint>
#include <fstream>
#include <iterator>
#include <vector>

#include "coaster/baked.hpp"
#include "doctest/doctest.h"

TEST_CASE("the build-time ride-of-steel.trk parses with the expected contents") {
    std::ifstream in(RIDE_TRK_PATH, std::ios::binary);
    REQUIRE_MESSAGE(in.good(), "cannot open " RIDE_TRK_PATH);
    const std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(in)),
                                          std::istreambuf_iterator<char>());
    const coaster::BakedTrack baked = coaster::parse_baked(bytes);
    CHECK(baked.track.length() == doctest::Approx(1640.0).epsilon(50.0 / 1640.0));
    // Counts of data/ride-of-steel/profile.json.
    CHECK(baked.zones.size() == 5);
    CHECK(baked.markers.size() == 9);
}
