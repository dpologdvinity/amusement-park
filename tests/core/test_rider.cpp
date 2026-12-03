/**
 * @file test_rider.cpp
 * @brief Rider g-force computation (`rider_g`) on analytic tracks: rest, flat and banked turns,
 *        a free-fall crest, and straight-line acceleration, plus `Simulator::rider_g`.
 */
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "coaster/rider.hpp"
#include "coaster/sim.hpp"
#include "coaster/train.hpp"
#include "doctest/doctest.h"
#include "support/test_tracks.hpp"

using namespace coaster;
using namespace coaster::test;

namespace {

constexpr double kG = 9.80665;

} // namespace

TEST_CASE("rider_g: at rest on a straight track the seat carries 1 g") {
    const Track track = straight(100.0);
    const RiderG rg = rider_g(track.eval(50.0), 0.0, 0.0, kG);
    CHECK(rg.vertical == doctest::Approx(1.0).epsilon(1e-12));
    CHECK(std::abs(rg.lateral) < 1e-12);
    CHECK(std::abs(rg.longitudinal) < 1e-12);
}

TEST_CASE("rider_g: a flat left turn pushes the rider's seat left (positive lateral)") {
    const Track track = flat_circle(30.0);
    const RiderG rg = rider_g(track.eval(10.0), 15.0, 0.0, kG);
    CHECK(rg.vertical == doctest::Approx(1.0).epsilon(1e-6));
    CHECK(rg.lateral == doctest::Approx(225.0 / (30.0 * kG)).epsilon(1e-6));
    CHECK(std::abs(rg.longitudinal) < 1e-6);
}

TEST_CASE("rider_g: a turn banked to the balance angle has no lateral force") {
    const double lateral_g = 225.0 / (30.0 * kG);
    const Track track = banked_circle(30.0, std::atan(lateral_g));
    const RiderG rg = rider_g(track.eval(10.0), 15.0, 0.0, kG);
    CHECK(std::abs(rg.lateral) < 1e-6);
    CHECK(rg.vertical == doctest::Approx(std::sqrt(1.0 + lateral_g * lateral_g)).epsilon(1e-6));
}

TEST_CASE("rider_g: free fall over a parabolic crest is weightless") {
    const Track track = parabola_crest(12.0, kG);
    const RiderG apex = rider_g(track.eval(kParabolaApexS), 12.0, 0.0, kG);
    CHECK(std::abs(apex.vertical) < 1e-4);

    // Off the apex the body has sped up: v² = v0² − 2·g·z (z ≤ 0 below the apex), and the
    // tangential acceleration is g times the sine of the descent angle, −g·t_z.
    const TrackPoint near = track.eval(kParabolaApexS + 3.0);
    const double speed = std::sqrt((12.0 * 12.0) - (2.0 * kG * near.pos.z));
    const double tangential = -kG * normalized(near.d1).z;
    const RiderG off = rider_g(near, speed, tangential, kG);
    CHECK(std::abs(off.vertical) < 1e-4);
    CHECK(std::abs(off.longitudinal) < 1e-4);
}

TEST_CASE("rider_g: forward acceleration presses the rider back (positive longitudinal)") {
    const Track track = straight(100.0);
    const RiderG rg = rider_g(track.eval(50.0), 0.0, 2.0, kG);
    CHECK(rg.longitudinal == doctest::Approx(2.0 / kG).epsilon(1e-12));
    CHECK(rg.vertical == doctest::Approx(1.0).epsilon(1e-12));
}

TEST_CASE("rider_g: rejects non-positive or non-finite gravity and non-finite motion") {
    const TrackPoint point = straight(100.0).eval(50.0);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    CHECK_THROWS_AS((void)rider_g(point, 0.0, 0.0, 0.0), std::invalid_argument);
    CHECK_THROWS_AS((void)rider_g(point, 0.0, 0.0, -kG), std::invalid_argument);
    CHECK_THROWS_AS((void)rider_g(point, 0.0, 0.0, nan), std::invalid_argument);
    CHECK_THROWS_AS((void)rider_g(point, 0.0, 0.0, inf), std::invalid_argument);
    CHECK_THROWS_AS((void)rider_g(point, nan, 0.0, kG), std::invalid_argument);
    CHECK_THROWS_AS((void)rider_g(point, 0.0, inf, kG), std::invalid_argument);
}

TEST_CASE("rider_g: a zero-length tangent has no direction of travel") {
    TrackPoint point = straight(100.0).eval(50.0);
    point.d1 = {.x = 0.0, .y = 0.0, .z = 0.0};
    CHECK_THROWS_AS((void)rider_g(point, 1.0, 0.0, kG), std::domain_error);
}

TEST_CASE("Simulator::rider_g: a train rolling freely on an incline feels no longitudinal g") {
    // With dissipation off, a = −g·sin(θ), so the seat only cancels the normal part of gravity.
    // Passing any other acceleration would leave a longitudinal residue of (a + g·sin θ)/g.
    const double angle = 0.2;
    const Track track = incline(angle);
    Simulator sim(track, TrainParams{}, {}, 500.0);
    sim.set_dissipation({.friction = false, .drag = false, .zones = false});
    sim.set_velocity(10.0);
    REQUIRE(std::abs(sim.state().a) > 1.0);
    const RiderG got = sim.rider_g();
    CHECK(std::abs(got.longitudinal) < 1e-9);
    CHECK(got.vertical == doctest::Approx(std::cos(angle)).epsilon(1e-9));
    CHECK(std::abs(got.lateral) < 1e-9);
}

TEST_CASE("Simulator::rider_g: matches rider_g at the lead car's heartline") {
    // The parabola's curvature varies along s, so evaluating any point other than the lead car's
    // heartline gives different g-forces. At the apex, speed 12 is exactly free fall: the
    // tangential acceleration has no component along up there, so vertical is 0 whatever `a` is.
    const Track track = parabola_crest(12.0, kG);
    Simulator sim(track, TrainParams{}, {}, kParabolaApexS);
    sim.set_dissipation({.friction = false, .drag = false, .zones = false});
    sim.set_velocity(12.0);
    const TrainState &st = sim.state();
    const RiderG want = rider_g(track.eval(st.s), st.v, st.a, kG);
    const RiderG got = sim.rider_g();
    CHECK(got.vertical == doctest::Approx(want.vertical).epsilon(1e-12));
    CHECK(got.lateral == doctest::Approx(want.lateral).epsilon(1e-12));
    CHECK(got.longitudinal == doctest::Approx(want.longitudinal).epsilon(1e-12));
    CHECK(std::abs(got.vertical) < 1e-4);
}

TEST_CASE("rider_g: rejects motion whose g-forces overflow") {
    // speed² overflows to infinity, and 0·inf on a straight track would otherwise give NaN.
    const TrackPoint point = straight(100.0).eval(50.0);
    CHECK_THROWS_AS((void)rider_g(point, 1e200, 0.0, kG), std::overflow_error);
    CHECK_THROWS_AS((void)rider_g(point, 0.0, 1e308, 1e-300), std::overflow_error);
}
