/**
 * @file test_car_pose.cpp
 * @brief Tests for `Simulator::car_pose`: per-car heartline position and orientation.
 */
#include <cmath>
#include <stdexcept>

#include "coaster/sim.hpp"
#include "doctest/doctest.h"
#include "support/test_tracks.hpp"

using namespace coaster;
using namespace coaster::test;

namespace {

constexpr double kTol = 1e-9;

} // namespace

TEST_CASE("car_pose: positions follow the heartline one car pitch apart") {
    const Track track = flat_circle(30.0);
    const TrainParams params{};
    const double lead_s = 40.0;
    const Simulator sim(track, params, {}, lead_s);

    const CarPose lead = sim.car_pose(0);
    const Vec3 want_lead = track.eval(lead_s).pos;
    CHECK(norm(lead.pos - want_lead) < kTol);

    const CarPose fourth = sim.car_pose(3);
    const Vec3 want = track.eval(track.wrap(lead_s - (3.0 * params.car_pitch))).pos;
    CHECK(norm(fourth.pos - want) < kTol);
}

TEST_CASE("car_pose: trailing cars wrap behind the seam") {
    const Track track = flat_circle(30.0);
    const TrainParams params{};
    const Simulator sim(track, params, {}, 1.0);
    const Vec3 want = track.eval(track.wrap(1.0 - (7.0 * params.car_pitch))).pos;
    CHECK(norm(sim.car_pose(7).pos - want) < kTol);
}

TEST_CASE("car_pose: tangent and up are orthonormal") {
    const Track track = banked_circle(30.0, 0.4);
    const Simulator sim(track, TrainParams{}, {}, 25.0);
    for (int car = 0; car < sim.params().cars; ++car) {
        const CarPose pose = sim.car_pose(car);
        CHECK(std::abs(norm(pose.tangent) - 1.0) < kTol);
        CHECK(std::abs(norm(pose.up) - 1.0) < kTol);
        CHECK(std::abs(dot(pose.tangent, pose.up)) < kTol);
    }
}

TEST_CASE("car_pose: an out-of-range car index throws") {
    const Track track = flat_circle(30.0);
    const Simulator sim(track, TrainParams{}, {}, 40.0);
    CHECK_THROWS_AS((void)sim.car_pose(8), std::out_of_range);
    CHECK_THROWS_AS((void)sim.car_pose(-1), std::out_of_range);
    CHECK_NOTHROW((void)sim.car_pose(7));
}
