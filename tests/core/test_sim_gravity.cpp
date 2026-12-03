/**
 * @file test_sim_gravity.cpp
 * @brief Conservative dynamics of coaster::Simulator with all dissipation off: uniform motion,
 *        incline acceleration, energy conservation on a tilted banked circle, and continuity of
 *        the train state as cars wrap past `s = 0` (Review Focus 3).
 */
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "coaster/sim.hpp"
#include "coaster/train.hpp"
#include "doctest/doctest.h"
#include "support/test_tracks.hpp"

using namespace coaster;
using namespace coaster::test;

namespace {

constexpr Dissipation kConservative{.friction = false, .drag = false, .zones = false};

/// Build a conservative simulator at @p start_s moving at @p speed.
Simulator conservative_sim(const Track &track, TrainParams params, double start_s, double speed) {
    Simulator sim(track, params, {}, start_s);
    sim.set_dissipation(kConservative);
    sim.set_velocity(speed);
    return sim;
}

double rel_drift(double energy, double energy0) {
    return std::abs(energy - energy0) / std::abs(energy0);
}

} // namespace

TEST_CASE("sim_gravity: train params derive car and total mass") {
    const TrainParams params;
    CHECK(params.car_mass() == doctest::Approx(850.0 + (4 * 75.0)));
    CHECK(params.total_mass() == doctest::Approx(8 * 1150.0));
}

TEST_CASE("sim_gravity: constructor rejects an empty or overlong train") {
    const Track track = flat_circle(30.0);
    TrainParams no_cars;
    no_cars.cars = 0;
    CHECK_THROWS_AS(Simulator(track, no_cars, {}, 0.0), std::invalid_argument);
    TrainParams too_long;
    too_long.car_pitch = track.length();
    CHECK_THROWS_AS(Simulator(track, too_long, {}, 0.0), std::invalid_argument);
}

TEST_CASE("sim_gravity: non-finite start or speed is rejected") {
    const Track track = flat_circle(30.0);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    CHECK_THROWS_AS(Simulator(track, TrainParams{}, {}, nan), std::invalid_argument);
    CHECK_THROWS_AS(Simulator(track, TrainParams{}, {}, inf), std::invalid_argument);
    Simulator sim(track, TrainParams{}, {}, 0.0);
    CHECK_THROWS_AS(sim.set_velocity(nan), std::invalid_argument);
    CHECK_THROWS_AS(sim.set_velocity(-inf), std::invalid_argument);
    CHECK(sim.state().v == 0.0); // a rejected speed leaves the state untouched
}

TEST_CASE("sim_gravity: negative or non-finite physical parameters are rejected") {
    const Track track = flat_circle(30.0);
    const auto rejects = [&](auto mutate) {
        TrainParams params;
        mutate(params);
        CHECK_THROWS_AS(Simulator(track, params, {}, 0.0), std::invalid_argument);
    };
    rejects([](TrainParams &prm) { prm.mu_r = -0.001; });
    rejects([](TrainParams &prm) { prm.cda = -1.0; });
    rejects([](TrainParams &prm) { prm.air_density = -1.2; });
    rejects([](TrainParams &prm) { prm.gravity = -9.8; });
    rejects([](TrainParams &prm) { prm.com_offset = std::numeric_limits<double>::quiet_NaN(); });
}

TEST_CASE("sim_gravity: car and rider masses must be finite and sensible") {
    const Track track = flat_circle(30.0);
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto rejects = [&](auto mutate) {
        TrainParams params;
        mutate(params);
        CHECK_THROWS_AS(Simulator(track, params, {}, 0.0), std::invalid_argument);
    };
    rejects([&](TrainParams &prm) { prm.car_mass_empty = inf; });
    rejects([&](TrainParams &prm) { prm.car_mass_empty = nan; });
    rejects([](TrainParams &prm) { prm.car_mass_empty = 0.0; });
    rejects([&](TrainParams &prm) { prm.rider_mass = inf; });
    rejects([&](TrainParams &prm) { prm.rider_mass = nan; });
    rejects([](TrainParams &prm) { prm.rider_mass = -75.0; });
    rejects([](TrainParams &prm) { prm.riders_per_car = -3; }); // car_mass() = 625 > 0
    rejects([](TrainParams &prm) { prm.rider_mass = 1e308; }); // finite, but the car mass overflows
    TrainParams empty_riders;
    empty_riders.riders_per_car = 0;
    empty_riders.rider_mass = 0.0;
    CHECK_NOTHROW(Simulator(track, empty_riders, {}, 0.0));
}

TEST_CASE("sim_gravity: elapsed time is an exact multiple of the step") {
    const Track track = straight(1000.0);
    Simulator sim = conservative_sim(track, TrainParams{}, 50.0, 0.0);
    sim.step_n(600000);
    CHECK(sim.state().t == 600.0);
}

TEST_CASE("sim_gravity: speed is constant on a straight for 10 s") {
    const Track track = straight(1000.0);
    Simulator sim = conservative_sim(track, TrainParams{}, 50.0, 10.0);
    for (int i = 0; i < 10000; ++i) {
        sim.step();
        REQUIRE(std::abs(sim.state().v - 10.0) < 1e-9);
    }
    CHECK(sim.state().t == doctest::Approx(10.0));
    CHECK(sim.state().s == doctest::Approx(150.0).epsilon(1e-12));
}

TEST_CASE("sim_gravity: incline accelerates at -g sin(theta)") {
    constexpr double kAngle = 0.3;
    const Track track = incline(kAngle);
    TrainParams params;
    params.com_offset = 0.0;
    Simulator sim = conservative_sim(track, params, 100.0, 5.0);
    const double expected = -params.gravity * std::sin(kAngle);
    CHECK(std::abs(sim.state().a - expected) < 1e-9);
    sim.step_n(500);
    CHECK(std::abs(sim.state().a - expected) < 1e-9);
    CHECK(std::abs(sim.state().v - (5.0 + (expected * 0.5))) < 1e-9);
}

TEST_CASE("sim_gravity: energy drift on a tilted banked circle stays below 1e-6 over 120 s") {
    constexpr double kRadius = 40.0;
    const Track track = tilted_circle(kRadius, 0.6, 10.0 * std::numbers::pi / 180.0);
    // Start at the top so the train has enough energy to keep lapping (crossing s = 0 forward).
    const double start = std::numbers::pi * kRadius;
    Simulator sim = conservative_sim(track, TrainParams{}, start, 15.0);
    const double energy0 = sim.mechanical_energy();
    double distance = 0.0;
    double max_drift = 0.0;
    for (int i = 0; i < 120000; ++i) {
        const double v_before = sim.state().v;
        sim.step();
        distance += 0.5 * (v_before + sim.state().v) * Simulator::kDt;
        max_drift = std::max(max_drift, rel_drift(sim.mechanical_energy(), energy0));
    }
    CHECK(max_drift < 1e-6);
    // The lap counter tracks every forward wrap: unwrapped position matches distance travelled.
    CHECK(sim.state().lap > 0);
    const double unwrapped = (sim.state().lap * track.length()) + sim.state().s - start;
    CHECK(std::abs(unwrapped - distance) < 0.01);
}

TEST_CASE("sim_gravity: trailing cars wrap past s = 0 continuously (Review Focus 3)") {
    const Track track = flat_circle(30.0);
    // Lead at s = 1: cars 1..7 sit at negative arc length and must evaluate at L + s - i*pitch.
    Simulator sim = conservative_sim(track, TrainParams{}, 1.0, -5.0);
    const double energy0 = sim.mechanical_energy();
    double mass_prev = sim.generalized_mass();
    CHECK(mass_prev == doctest::Approx(sim.params().total_mass()));
    double max_jump = 0.0;
    double max_drift = 0.0;
    for (int i = 0; i < 2000; ++i) {
        REQUIRE_NOTHROW(sim.step());
        const double mass = sim.generalized_mass();
        max_jump = std::max(max_jump, std::abs(mass - mass_prev) / mass);
        max_drift = std::max(max_drift, rel_drift(sim.mechanical_energy(), energy0));
        mass_prev = mass;
    }
    CHECK(max_jump < 1e-6);
    CHECK(max_drift < 1e-6);
    // Moving backward 10 m from s = 1 crosses s = 0 once in reverse.
    CHECK(sim.state().lap == -1);
    CHECK(sim.state().s == doctest::Approx(track.length() - 9.0).epsilon(1e-9));
}

TEST_CASE("sim_gravity: wrap is continuous where M varies (tilted circle, offset COM)") {
    // On a tilted circle the potential varies around the loop, so a mis-wrapped trailing car
    // would show up as an energy jump when the lead crosses s = 0 backward.
    const Track track = tilted_circle(40.0, 0.6, 10.0 * std::numbers::pi / 180.0);
    Simulator sim = conservative_sim(track, TrainParams{}, 1.0, -3.0);
    const double energy0 = sim.mechanical_energy();
    double max_drift = 0.0;
    for (int i = 0; i < 1000; ++i) {
        sim.step();
        max_drift = std::max(max_drift, rel_drift(sim.mechanical_energy(), energy0));
    }
    CHECK(sim.state().lap == -1);
    CHECK(max_drift < 1e-6);
}

TEST_CASE("sim_gravity: energy is conserved where M(s) varies (parabola crest, offset COM)") {
    // On a crest the offset COM gives |p'| = |1 - δκ|, and κ varies along a parabola, so M(s)
    // and the ½M'v² term both matter. The track is open-ended: the run stays inside it.
    const Track track = parabola_crest(20.0, 9.80665);
    Simulator sim = conservative_sim(track, TrainParams{}, 30.0, 20.0);
    const double energy0 = sim.mechanical_energy();
    const double mass0 = sim.generalized_mass();
    double max_drift = 0.0;
    double max_mass_change = 0.0;
    for (int i = 0; i < 1500; ++i) {
        sim.step();
        REQUIRE(sim.state().s < kParabolaLength - 1.0);
        max_drift = std::max(max_drift, rel_drift(sim.mechanical_energy(), energy0));
        max_mass_change =
            std::max(max_mass_change, std::abs(sim.generalized_mass() - mass0) / mass0);
    }
    CHECK(max_mass_change > 1e-3); // the test only means something if M actually varies
    CHECK(max_drift < 1e-6);
}

TEST_CASE("sim_gravity: constructor rejects invalid zones") {
    const Track track = flat_circle(30.0);
    const Zone good{.kind = ZoneKind::Brake,
                    .s_begin = 10.0,
                    .s_end = 20.0,
                    .target_speed = 4.0,
                    .max_force = 1000.0,
                    .gain = 2.0};
    CHECK_NOTHROW(Simulator(track, TrainParams{}, {good}, 0.0));
    Zone negative_force = good;
    negative_force.max_force = -1.0;
    CHECK_THROWS_AS(Simulator(track, TrainParams{}, {negative_force}, 0.0), std::invalid_argument);
    Zone past_end = good;
    past_end.s_end = track.length() + 5.0;
    CHECK_THROWS_AS(Simulator(track, TrainParams{}, {past_end}, 0.0), std::invalid_argument);
}

TEST_CASE("sim_gravity: constructor rejects a zone gain that would destabilise RK4") {
    const Track track = flat_circle(30.0);
    Zone zone{.kind = ZoneKind::TireDrive,
              .s_begin = 10.0,
              .s_end = 20.0,
              .target_speed = 4.0,
              .max_force = 1e12,
              .gain = 3000.0};
    CHECK_THROWS_AS(Simulator(track, TrainParams{}, {zone}, 0.0), std::invalid_argument);
    zone.gain = std::nextafter(kMaxZoneGain, 1e9);
    CHECK_THROWS_AS(Simulator(track, TrainParams{}, {zone}, 0.0), std::invalid_argument);
    zone.gain = kMaxZoneGain;
    CHECK_NOTHROW(Simulator(track, TrainParams{}, {zone}, 0.0));
}

TEST_CASE("sim_gravity: brake, chain and station zones reject a negative target speed") {
    // A negative target makes the brake force jump at v = 0, lets a chain roll the train back, and
    // makes a station drive it backward. Only a tire drive is signed.
    const Track track = flat_circle(30.0);
    Zone zone{.kind = ZoneKind::Brake,
              .s_begin = 10.0,
              .s_end = 20.0,
              .target_speed = -1.0,
              .max_force = 1000.0,
              .gain = 2.0};
    for (const ZoneKind kind : {ZoneKind::Brake, ZoneKind::Chain, ZoneKind::Station}) {
        CAPTURE(static_cast<int>(kind));
        zone.kind = kind;
        zone.target_speed = -1.0;
        CHECK_THROWS_AS(Simulator(track, TrainParams{}, {zone}, 0.0), std::invalid_argument);
        zone.target_speed = 0.0;
        CHECK_NOTHROW(Simulator(track, TrainParams{}, {zone}, 0.0));
    }
    zone.kind = ZoneKind::TireDrive;
    zone.target_speed = -1.0;
    CHECK_NOTHROW(Simulator(track, TrainParams{}, {zone}, 0.0));
}

TEST_CASE("sim_gravity: validate_zone rejects a zone kind outside TireDrive..Station") {
    // The kind is a baked-format byte, so an out-of-range value must not survive validation.
    const Track track = flat_circle(30.0);
    Zone zone{.kind = ZoneKind::TireDrive,
              .s_begin = 10.0,
              .s_end = 20.0,
              .target_speed = 1.0,
              .max_force = 1000.0,
              .gain = 2.0};
    for (const int kind : {0, 5, 99, 255}) {
        CAPTURE(kind);
        zone.kind = static_cast<ZoneKind>(static_cast<std::uint8_t>(kind));
        CHECK_THROWS_AS(validate_zone(zone, track.length()), std::invalid_argument);
        CHECK_THROWS_AS(Simulator(track, TrainParams{}, {zone}, 0.0), std::invalid_argument);
    }
    for (const ZoneKind kind :
         {ZoneKind::TireDrive, ZoneKind::Chain, ZoneKind::Brake, ZoneKind::Station}) {
        zone.kind = kind;
        CHECK_NOTHROW(validate_zone(zone, track.length()));
    }
}
