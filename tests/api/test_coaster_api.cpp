/**
 * @file test_coaster_api.cpp
 * @brief Tests for the C ABI (`wasm/coaster_api.h`) against the real baked Ride of Steel.
 *
 * The ABI holds one global ride, so every test starts from `fresh()`, which reloads the track.
 */
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "coaster/baked.hpp"
#include "coaster/sim.hpp"
#include "coaster_api.h"
#include "doctest/doctest.h"

namespace {

std::vector<std::uint8_t> ride_bytes() {
    std::ifstream in(RIDE_TRK_PATH, std::ios::binary);
    REQUIRE_MESSAGE(in.good(), "cannot open " RIDE_TRK_PATH);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

/// Load the real track (which also resets the ride).
void fresh() {
    const auto bytes = ride_bytes();
    REQUIRE(coaster_load(bytes.data(), bytes.size()) == 0);
}

std::vector<double> snap() {
    const double *p = coaster_snapshot();
    REQUIRE(p != nullptr);
    return {p, p + coaster_snapshot_len()};
}

} // namespace

TEST_CASE("load succeeds and sizes the snapshot for 8 cars") {
    fresh();
    CHECK(coaster_snapshot_len() == 13 + 9 * 8);
    CHECK(snap()[COASTER_SNAP_CAR_COUNT] == 8.0);
}

TEST_CASE("garbage bytes fail with a magic error and keep the loaded ride") {
    fresh();
    const std::uint8_t junk[16] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
    CHECK(coaster_load(junk, sizeof junk) != 0);
    CHECK(std::string(coaster_last_error()).find("magic") != std::string::npos);
    CHECK(coaster_snapshot_len() == 13 + 9 * 8);
    CHECK(coaster_load(nullptr, 0) != 0);
}

TEST_CASE("reset leaves the train at rest in the station and undispatched") {
    fresh();
    coaster_reset();
    const auto s = snap();
    CHECK(s[COASTER_SNAP_AT_REST_IN_STATION] == 1.0);
    CHECK(s[COASTER_SNAP_DISPATCHED] == 0.0);
    CHECK(s[COASTER_SNAP_RIDE_COMPLETE] == 0.0);
    CHECK(s[COASTER_SNAP_V] == 0.0);
    CHECK(s[COASTER_SNAP_T] == 0.0);
}

TEST_CASE("dispatch succeeds once and a second dispatch is ignored") {
    fresh();
    CHECK(coaster_dispatch() == 1);
    CHECK(coaster_dispatch() == 0);
    CHECK(snap()[COASTER_SNAP_DISPATCHED] == 1.0);
}

TEST_CASE("stepping matches a Simulator driven directly") {
    fresh();
    const coaster::BakedTrack baked = coaster::parse_baked(ride_bytes());
    coaster::Simulator sim(baked.track, baked.train, baked.zones, coaster::station_start_s(baked));
    sim.dispatch();
    REQUIRE(coaster_dispatch() == 1);
    for (int i = 0; i < 30; ++i) {
        coaster_step(1000);
        sim.step_n(1000);
    }
    const auto s = snap();
    CHECK(std::abs(s[COASTER_SNAP_S] - sim.state().s) < 1e-12);
    CHECK(std::abs(s[COASTER_SNAP_V] - sim.state().v) < 1e-12);
    CHECK(s[COASTER_SNAP_V] > 1.0);
    const coaster::CarPose pose = sim.car_pose(7);
    const std::size_t last = 13 + 9 * 7;
    CHECK(std::abs(s[last] - pose.pos.x) < 1e-12);
    CHECK(std::abs(s[last + 8] - pose.up.z) < 1e-12);
}

TEST_CASE("reset mid-ride reproduces the first run exactly") {
    fresh();
    REQUIRE(coaster_dispatch() == 1);
    std::vector<std::vector<double>> first;
    for (int i = 0; i < 10; ++i) {
        coaster_step(1000);
        first.push_back(snap());
    }
    coaster_step(5000);
    coaster_reset();
    CHECK(snap()[COASTER_SNAP_DISPATCHED] == 0.0);
    REQUIRE(coaster_dispatch() == 1);
    for (int i = 0; i < 10; ++i) {
        coaster_step(1000);
        CHECK(snap() == first[static_cast<std::size_t>(i)]);
    }
}

TEST_CASE("dispatch while moving is ignored") {
    fresh();
    REQUIRE(coaster_dispatch() == 1);
    coaster_step(20000);
    CHECK(snap()[COASTER_SNAP_V] != 0.0);
    CHECK(coaster_dispatch() == 0);
}

TEST_CASE("a step on a loaded ride reports success") {
    fresh();
    CHECK(coaster_step(10) == 0);
    CHECK(snap()[COASTER_SNAP_T] > 0.0);
    CHECK(coaster_step(0) == 0);
}

TEST_CASE("a negative step count does nothing") {
    fresh();
    CHECK(coaster_step(-5) == 0);
    CHECK(snap()[COASTER_SNAP_T] == 0.0);
}

TEST_CASE("track samples and zones are exposed") {
    fresh();
    const coaster::BakedTrack baked = coaster::parse_baked(ride_bytes());
    REQUIRE(coaster_track_sample_count() == static_cast<int>(baked.track.samples().size()));
    const double *t = coaster_track_samples();
    REQUIRE(t != nullptr);
    CHECK(t[0] == 0.0);
    CHECK(std::abs(std::hypot(t[4], t[5], t[6]) - 1.0) < 1e-12);
    CHECK(std::abs(t[1] - baked.track.samples()[0].pos.x) < 1e-15);
    CHECK(coaster_zone_count() == static_cast<int>(baked.zones.size()));
    const double *z = coaster_zones();
    REQUIRE(z != nullptr);
    CHECK(z[0] == static_cast<double>(baked.zones[0].kind));
    CHECK(coaster_track_length() == baked.track.length());
}

TEST_CASE("dispatch is refused once the ride is complete") {
    fresh();
    REQUIRE(coaster_dispatch() == 1);
    bool complete = false;
    for (int chunk = 0; chunk < 600 && !complete; ++chunk) {
        coaster_step(1000);
        complete = snap()[COASTER_SNAP_RIDE_COMPLETE] == 1.0;
    }
    REQUIRE(complete);
    CHECK(snap()[COASTER_SNAP_AT_REST_IN_STATION] == 1.0);
    CHECK(coaster_dispatch() == 0);
}

TEST_CASE("a failed load keeps the previous ride working") {
    fresh();
    const std::uint8_t junk[8] = {0};
    REQUIRE(coaster_load(junk, sizeof junk) != 0);
    CHECK(coaster_dispatch() == 1);
    coaster_step(2000);
    CHECK(snap()[COASTER_SNAP_T] == doctest::Approx(2.0));
    CHECK(snap()[COASTER_SNAP_V] != 0.0);
    CHECK(coaster_track_sample_count() > 0);
}

TEST_CASE("loading twice in a row works") {
    fresh();
    REQUIRE(coaster_dispatch() == 1);
    coaster_step(1000);
    fresh();
    const auto s = snap();
    CHECK(s[COASTER_SNAP_T] == 0.0);
    CHECK(s[COASTER_SNAP_DISPATCHED] == 0.0);
    CHECK(coaster_dispatch() == 1);
    coaster_step(1000);
    CHECK(snap()[COASTER_SNAP_T] == doctest::Approx(1.0));
}
