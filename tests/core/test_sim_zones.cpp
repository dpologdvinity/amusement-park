/**
 * @file test_sim_zones.cpp
 * @brief Chain, tire drive, brake and station zones in coaster::Simulator: speed regulation,
 *        one-sided forces, dispatch, station stop detection, and zones that span the seam.
 *
 * Tests that check a zone force in isolation turn friction and drag off (`kZonesOnly`), since
 * both would otherwise push the speed past the zone target.
 */
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "coaster/sim.hpp"
#include "coaster/train.hpp"
#include "coaster/zones.hpp"
#include "doctest/doctest.h"
#include "support/test_tracks.hpp"

using namespace coaster;
using namespace coaster::test;

namespace {

constexpr Dissipation kZonesOnly{.friction = false, .drag = false, .zones = true};
constexpr Dissipation kNoForces{.friction = false, .drag = false, .zones = false};

/// Bit for @p kind in `active_zone_kinds()`.
constexpr std::uint8_t bit(ZoneKind kind) {
    return static_cast<std::uint8_t>(1U << static_cast<unsigned>(kind));
}

/// Zone covering the whole track.
Zone whole_track(ZoneKind kind, double length, double target, double gain, double max_force) {
    return {.kind = kind,
            .s_begin = 0.0,
            .s_end = length,
            .target_speed = target,
            .max_force = max_force,
            .gain = gain};
}

/// Zones for the station cycle on `flat_circle(40)`: station, tire drive, brake.
std::vector<Zone> station_cycle_zones(double length) {
    return {{.kind = ZoneKind::Station,
             .s_begin = 0.0,
             .s_end = 30.0,
             .target_speed = 1.5,
             .max_force = 20000.0,
             .gain = 2.0},
            {.kind = ZoneKind::TireDrive,
             .s_begin = 30.0,
             .s_end = 200.0,
             .target_speed = 8.0,
             .max_force = 20000.0,
             .gain = 2.0},
            {.kind = ZoneKind::Brake,
             .s_begin = 200.0,
             .s_end = length,
             .target_speed = 1.5,
             .max_force = 20000.0,
             .gain = 2.0}};
}

} // namespace

TEST_CASE("sim_zones: chain holds the speed on a 28 degree incline without rollback") {
    const TrainParams params;
    const Track track = incline(0.49);
    Simulator sim(track, params,
                  {whole_track(ZoneKind::Chain, track.length(), 3.3, 20.0, 120000.0)}, 500.0);
    double min_speed = 0.0;
    for (int i = 0; i < 3000; ++i) {
        sim.step();
        min_speed = std::min(min_speed, sim.state().v);
    }
    CHECK(min_speed >= -0.01);
    CHECK(std::abs(sim.state().v - 3.3) < 0.25);
}

TEST_CASE("sim_zones: chain never pushes a train that is faster than its target") {
    const TrainParams params;
    const Track track = incline(0.49);
    Simulator sim(track, params,
                  {whole_track(ZoneKind::Chain, track.length(), 3.3, 20.0, 120000.0)}, 500.0);
    sim.set_dissipation(kZonesOnly);
    sim.set_velocity(6.0);
    CHECK(std::abs(sim.state().a - (-params.gravity * std::sin(0.49))) < 1e-9);
}

TEST_CASE("sim_zones: brake slows to its target without undershooting") {
    const TrainParams params;
    const Track track = straight(1000.0);
    const double max_force = 0.6 * params.gravity * params.total_mass();
    Simulator sim(track, params,
                  {whole_track(ZoneKind::Brake, track.length(), 4.0, 3.0, max_force)}, 500.0);
    sim.set_dissipation(kZonesOnly);
    sim.set_velocity(30.0);
    double min_speed = sim.state().v;
    for (int i = 0; i < 10000; ++i) {
        sim.step();
        min_speed = std::min(min_speed, sim.state().v);
    }
    CHECK(min_speed >= 4.0 - 1e-6);
    CHECK(sim.state().v < 4.1);
}

TEST_CASE("sim_zones: brake saturates at max_force") {
    const TrainParams params;
    const Track track = straight(1000.0);
    const double max_force = 0.6 * params.gravity * params.total_mass();
    Simulator sim(track, params,
                  {whole_track(ZoneKind::Brake, track.length(), 4.0, 3.0, max_force)}, 500.0);
    sim.set_dissipation(kZonesOnly);
    sim.set_velocity(30.0);
    CHECK(std::abs(sim.state().a - (-0.6 * params.gravity)) < 1e-9);
}

TEST_CASE("sim_zones: brake never pushes a train that is slower than its target") {
    const TrainParams params;
    const Track track = straight(1000.0);
    const double max_force = 0.6 * params.gravity * params.total_mass();
    Simulator sim(track, params,
                  {whole_track(ZoneKind::Brake, track.length(), 4.0, 3.0, max_force)}, 500.0);
    sim.set_dissipation(kZonesOnly);
    for (const double speed : {2.0, -2.0}) {
        sim.set_velocity(speed);
        CHECK(sim.state().a == 0.0); // a push would show up as a nonzero acceleration
    }
}

TEST_CASE("sim_zones: brake decelerates a train rolling backward without reversing it") {
    const TrainParams params;
    const Track track = straight(1000.0);
    const double max_force = 0.6 * params.gravity * params.total_mass();
    Simulator sim(track, params,
                  {whole_track(ZoneKind::Brake, track.length(), 0.0, 3.0, max_force)}, 500.0);
    sim.set_dissipation(kZonesOnly);
    sim.set_velocity(-5.0);
    CHECK(std::abs(sim.state().a - (0.6 * params.gravity)) <
          1e-9); // saturated, along +s since v < 0
    double max_speed = sim.state().v;
    double prev = sim.state().v;
    bool monotonic = true;
    for (int i = 0; i < 5000; ++i) {
        sim.step();
        monotonic = monotonic && sim.state().v >= prev;
        prev = sim.state().v;
        max_speed = std::max(max_speed, sim.state().v);
    }
    CHECK(monotonic);
    CHECK(max_speed <= 1e-9); // never crosses zero
    CHECK(std::abs(sim.state().v) < 0.01);
}

TEST_CASE("sim_zones: tire drive pushes up to its target and brakes down to it") {
    const TrainParams params;
    const Track track = straight(1000.0);
    const double force_cap = 1e9; // Far above gain * mass * error, so the gain sets the force.
    Simulator sim(track, params,
                  {whole_track(ZoneKind::TireDrive, track.length(), 10.0, 2.0, force_cap)}, 500.0);
    sim.set_dissipation(kZonesOnly);
    sim.set_velocity(4.0);
    CHECK(std::abs(sim.state().a - (2.0 * (10.0 - 4.0))) < 1e-9);
    sim.set_velocity(12.0);
    CHECK(std::abs(sim.state().a - (2.0 * (10.0 - 12.0))) < 1e-9);
}

TEST_CASE("sim_zones: tire drive force scales with the fraction of cars inside") {
    const TrainParams params; // 8 cars, 2.5 m apart.
    const Track track = straight(1000.0);
    const Zone zone{.kind = ZoneKind::TireDrive,
                    .s_begin = 100.0,
                    .s_end = 105.0,
                    .target_speed = 10.0,
                    .max_force = 1e9,
                    .gain = 2.0};
    // Lead at 102: cars at 102 and 99.5, 97, ... so only the lead is in [100, 105).
    Simulator one_car(track, params, {zone}, 102.0);
    one_car.set_dissipation(kZonesOnly);
    one_car.set_velocity(4.0);
    CHECK(std::abs(one_car.state().a - ((1.0 / 8.0) * 2.0 * 6.0)) < 1e-9);
    // Lead at 104: cars at 104 and 101.5 are inside.
    Simulator two_cars(track, params, {zone}, 104.0);
    two_cars.set_dissipation(kZonesOnly);
    two_cars.set_velocity(4.0);
    CHECK(std::abs(two_cars.state().a - ((2.0 / 8.0) * 2.0 * 6.0)) < 1e-9);
}

TEST_CASE("sim_zones: chain pushes at full weight when any one car is inside") {
    const TrainParams params;
    const Track track = straight(1000.0);
    const Zone zone{.kind = ZoneKind::Chain,
                    .s_begin = 100.0,
                    .s_end = 105.0,
                    .target_speed = 10.0,
                    .max_force = 1e9,
                    .gain = 2.0};
    Simulator sim(track, params, {zone}, 102.0);
    sim.set_dissipation(kZonesOnly);
    sim.set_velocity(4.0);
    CHECK(std::abs(sim.state().a - (2.0 * 6.0)) < 1e-9);
}

TEST_CASE("sim_zones: disabling zones removes their force") {
    const Track track = straight(1000.0);
    Simulator sim(track, TrainParams{},
                  {whole_track(ZoneKind::TireDrive, track.length(), 10.0, 2.0, 1e9)}, 500.0);
    sim.set_dissipation(kNoForces);
    sim.set_velocity(4.0);
    CHECK(sim.state().a == 0.0);
    CHECK(sim.active_zone_kinds() == 0);
}

TEST_CASE("sim_zones: a zone spanning the seam acts on cars on both sides of s = 0") {
    const TrainParams params;
    const Track track = flat_circle(40.0);
    const double length = track.length();
    // Zone from 3 m before the seam to 3 m past it (begin > end).
    const Zone zone{.kind = ZoneKind::TireDrive,
                    .s_begin = length - 3.0,
                    .s_end = 3.0,
                    .target_speed = 10.0,
                    .max_force = 1e9,
                    .gain = 2.0};
    // Lead at 1: cars at 1 and L - 1.5 are inside; the third car at L - 4 is not.
    Simulator sim(track, params, {zone}, 1.0);
    sim.set_dissipation(kZonesOnly);
    sim.set_velocity(4.0);
    CHECK(std::abs(sim.state().a - ((2.0 / 8.0) * 2.0 * 6.0)) < 1e-9);
    CHECK(sim.active_zone_kinds() == bit(ZoneKind::TireDrive));
}

TEST_CASE("sim_zones: active_zone_kinds reports zones with cars inside") {
    const TrainParams params;
    const Track track = straight(1000.0);
    const std::vector<Zone> zones{{.kind = ZoneKind::Chain,
                                   .s_begin = 100.0,
                                   .s_end = 110.0,
                                   .target_speed = 3.0,
                                   .max_force = 1e5,
                                   .gain = 1.0},
                                  {.kind = ZoneKind::Brake,
                                   .s_begin = 500.0,
                                   .s_end = 510.0,
                                   .target_speed = 3.0,
                                   .max_force = 1e5,
                                   .gain = 1.0}};
    Simulator sim(track, params, zones, 105.0);
    CHECK(sim.active_zone_kinds() == bit(ZoneKind::Chain));
    Simulator clear(track, params, zones, 300.0);
    CHECK(clear.active_zone_kinds() == 0);
}

TEST_CASE("sim_zones: undispatched train stays put in the station") {
    const Track track = flat_circle(40.0);
    Simulator sim(track, TrainParams{}, station_cycle_zones(track.length()), 20.0);
    sim.step_n(10000);
    CHECK(sim.state().v == 0.0);
    CHECK_FALSE(sim.stopped_in_station());
}

TEST_CASE("sim_zones: dispatched train completes a lap and stops in the station") {
    const Track track = flat_circle(40.0);
    Simulator sim(track, TrainParams{}, station_cycle_zones(track.length()), 20.0);
    sim.dispatch();
    CHECK_FALSE(sim.stopped_in_station());
    bool stopped = false;
    for (int i = 0; i < 300000 && !stopped; ++i) {
        sim.step();
        stopped = sim.stopped_in_station();
    }
    REQUIRE(stopped);
    CHECK(sim.state().lap == 1);
    CHECK(std::abs(sim.state().v) < 0.01);
    CHECK(sim.state().s < 30.0);
    CHECK(sim.state().t < 300.0);
}

TEST_CASE("sim_zones: a station zone spanning the seam drives on lap 0 and holds on lap 1") {
    // Dispatched with the lead just short of the seam on lap 0, the station drives the train
    // toward its target speed.
    const Track track = flat_circle(40.0);
    const double length = track.length();
    const Zone station{.kind = ZoneKind::Station,
                       .s_begin = length - 10.0,
                       .s_end = 10.0,
                       .target_speed = 1.5,
                       .max_force = 20000.0,
                       .gain = 2.0};
    Simulator sim(track, TrainParams{}, {station}, length - 5.0);
    sim.set_dissipation(kZonesOnly);
    sim.dispatch();
    sim.set_velocity(0.0);
    CHECK(sim.state().a > 0.0);
    // Run across the seam: once the lead is past s = 0 the lap is 1 and the target is 0, so the
    // zone brakes the train instead of holding the dispatch speed.
    for (int i = 0; i < 20000 && sim.state().lap == 0; ++i) {
        sim.step();
    }
    REQUIRE(sim.state().lap == 1);
    sim.step_n(20000);
    CHECK(std::abs(sim.state().v) < 0.05);
}

TEST_CASE("sim_zones: the acceleration stored by the step that crosses the seam is current") {
    // The closing solve of a step runs on the wrapped arc length, so the lap it sees must be the
    // new one: `a` must match a fresh recompute at the same state (set_dissipation refreshes it).
    const Track track = flat_circle(40.0);
    const double length = track.length();
    for (const ZoneKind kind : {ZoneKind::Station, ZoneKind::Brake, ZoneKind::Chain}) {
        CAPTURE(static_cast<int>(kind));
        const Zone zone{.kind = kind,
                        .s_begin = length - 10.0,
                        .s_end = 10.0,
                        .target_speed = 1.5,
                        .max_force = 20000.0,
                        .gain = 2.0};
        Simulator sim(track, TrainParams{}, {zone}, length - 0.0005);
        sim.dispatch();
        sim.set_velocity(1.0);
        sim.step();
        REQUIRE(sim.state().lap == 1);
        const double stored = sim.state().a;
        sim.set_dissipation(Dissipation{});
        CHECK(std::abs(stored - sim.state().a) < 1e-6);
    }
}

TEST_CASE("sim_zones: the acceleration stored by a backward seam-crossing step is current") {
    // Mirror of the forward case: the lead rolls back over s = 0, so the lap drops to -1.
    // Only the Station force depends on the lap, so the Station case is the one that catches a
    // wrong lap; the other kinds guard against a stale stored acceleration.
    const Track track = flat_circle(40.0);
    const double length = track.length();
    for (const ZoneKind kind :
         {ZoneKind::Station, ZoneKind::Brake, ZoneKind::Chain, ZoneKind::TireDrive}) {
        CAPTURE(static_cast<int>(kind));
        const Zone zone{.kind = kind,
                        .s_begin = length - 10.0,
                        .s_end = 10.0,
                        .target_speed = 1.5,
                        .max_force = 20000.0,
                        .gain = 2.0};
        Simulator sim(track, TrainParams{}, {zone}, 0.0005);
        sim.dispatch();
        sim.set_velocity(-1.0);
        sim.step();
        REQUIRE(sim.state().lap == -1);
        const double stored = sim.state().a;
        sim.set_dissipation(Dissipation{});
        CHECK(std::abs(stored - sim.state().a) < 1e-6);
    }
}

TEST_CASE("sim_zones: stopped_in_station needs a full second below 0.01 m/s") {
    const Track track = flat_circle(40.0);
    const double length = track.length();
    const Zone station{.kind = ZoneKind::Station,
                       .s_begin = 0.0,
                       .s_end = 30.0,
                       .target_speed = 1.5,
                       .max_force = 20000.0,
                       .gain = 2.0};
    // Start on lap 0, move the lead across the seam, then check the 1 s hold.
    Simulator sim(track, TrainParams{}, {station}, length - 0.5);
    sim.set_dissipation(kNoForces);
    sim.set_velocity(2.0);
    sim.step_n(1000);
    REQUIRE(sim.state().lap == 1);
    CHECK_FALSE(sim.stopped_in_station()); // Moving.
    sim.set_velocity(0.0);
    sim.step_n(998);
    CHECK_FALSE(sim.stopped_in_station());
    sim.step_n(2);
    CHECK(sim.stopped_in_station());
    sim.set_velocity(0.5);
    CHECK_FALSE(sim.stopped_in_station());
}
