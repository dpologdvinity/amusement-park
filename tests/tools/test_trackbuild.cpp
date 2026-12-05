/**
 * @file test_trackbuild.cpp
 * @brief Checks the track baked at build time by the `trackbuild` CLI (RIDE_TRK_PATH): it must
 *        parse, have the ride's length, and carry the profile's zones and markers.
 */
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <limits>
#include <numbers>
#include <vector>

#include "coaster/baked.hpp"
#include "coaster/sim.hpp"
#include "doctest/doctest.h"

namespace {

coaster::BakedTrack read_ride() {
    std::ifstream in(RIDE_TRK_PATH, std::ios::binary);
    REQUIRE_MESSAGE(in.good(), "cannot open " RIDE_TRK_PATH);
    const std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(in)),
                                          std::istreambuf_iterator<char>());
    return coaster::parse_baked(bytes);
}

} // namespace

TEST_CASE("the build-time ride-of-steel.trk parses with the expected contents") {
    const auto baked = read_ride();
    CHECK(std::abs(baked.track.length() - 1640.0) <= 50.0);
    // Counts of data/ride-of-steel/profile.json.
    CHECK(baked.zones.size() == 5);
    CHECK(baked.markers.size() == 11);
}

TEST_CASE("the final brake run and station are straight in plan and level across the rails") {
    const auto baked = read_ride();
    const auto brake =
        std::ranges::find(baked.zones, coaster::ZoneKind::Brake, &coaster::Zone::kind);
    const auto station =
        std::ranges::find(baked.zones, coaster::ZoneKind::Station, &coaster::Zone::kind);
    REQUIRE(brake != baked.zones.end());
    REQUIRE(station != baked.zones.end());
    REQUIRE(brake->s_begin < station->s_begin);
    REQUIRE(station->s_begin < station->s_end);

    const auto origin = baked.track.eval(brake->s_begin).pos;
    const auto span = baked.track.eval(station->s_end).pos - origin;
    const auto horizontal = coaster::normalized({.x = span.x, .y = span.y, .z = 0.0});
    double plan_error = 0.0;
    double cross_slope = 0.0;
    double platform_grade = 0.0;
    // Sample through the transfer gaps as well as the force zones. The first brake follows
    // the descent in the POV, so only the platform must be longitudinally level.
    constexpr int intervals = 400;
    for (int i = 0; i <= intervals; ++i) {
        const double s =
            std::lerp(brake->s_begin, station->s_end, static_cast<double>(i) / intervals);
        const auto point = baked.track.eval(s);
        plan_error =
            std::max(plan_error, std::abs(coaster::cross(horizontal, point.pos - origin).z));
        const auto lateral = coaster::normalized(coaster::cross(point.d1, point.up));
        cross_slope = std::max(cross_slope, std::abs(lateral.z));
        if (s >= station->s_begin) {
            platform_grade = std::max(platform_grade, std::abs(point.d1.z));
        }
    }
    CHECK(plan_error <= 0.35);
    CHECK(cross_slope <= std::sin(0.1 * std::numbers::pi / 180.0));
    CHECK(platform_grade <= std::sin(0.1 * std::numbers::pi / 180.0));
}

TEST_CASE("the final brakes slow the loaded train before all cars stop at the platform") {
    const auto baked = read_ride();
    const auto station =
        std::ranges::find(baked.zones, coaster::ZoneKind::Station, &coaster::Zone::kind);
    REQUIRE(station != baked.zones.end());
    coaster::Simulator sim(baked.track, baked.train, baked.zones, coaster::station_start_s(baked));
    sim.dispatch();
    double station_entry_speed = std::numeric_limits<double>::infinity();
    while (!sim.stopped_in_station() && sim.state().t < 240.0) {
        const double previous_s = sim.state().s;
        sim.step();
        const auto &state = sim.state();
        if (state.lap == 1 && previous_s < station->s_begin && state.s >= station->s_begin) {
            station_entry_speed = state.v;
        }
    }
    REQUIRE(sim.stopped_in_station());
    CHECK(station_entry_speed <= 8.0);
    CHECK(sim.state().s < station->s_end);
    const double rear_car = sim.state().s - (baked.train.car_pitch * (baked.train.cars - 1));
    CHECK(rear_car >= station->s_begin);
}
