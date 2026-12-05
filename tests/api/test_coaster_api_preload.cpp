/**
 * @file test_coaster_api_preload.cpp
 * @brief The C ABI before any `coaster_load`: every call is a safe no-op. A separate executable,
 *        because the ABI holds global state that other tests load.
 */
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN

#include "coaster/track.hpp"
#include "coaster_api.h"
#include "doctest/doctest.h"

#include <string>

TEST_CASE("pre-load calls are safe no-ops") {
    // This executable never loads a ride, so the order of test cases cannot matter.
    CHECK(coaster_snapshot() == nullptr);
    CHECK(coaster_snapshot_len() == 0);
    CHECK(coaster_track_sample_count() == 0);
    CHECK(coaster_track_samples() == nullptr);
    CHECK(coaster_zone_count() == 0);
    CHECK(coaster_zones() == nullptr);
    CHECK(coaster_track_length() == 0.0);
    CHECK(coaster_dispatch() == 0);
    coaster_reset();
    // Stepping with no ride is a failure the app must see: nonzero status plus a message.
    CHECK(coaster_step(100) != 0);
    CHECK(std::string(coaster_last_error()).find("no ride loaded") != std::string::npos);
    CHECK(coaster_heartline_height() == coaster::kHeartlineHeight);
}
