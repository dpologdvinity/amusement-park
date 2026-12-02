/**
 * @file test_sim_dissipation.cpp
 * @brief Rolling friction and aerodynamic drag in coaster::Simulator, plus the implicit-solve
 *        convergence guard (Review Focus 5).
 *
 * The wheel load is the part of m(p'' v^2 + p' a + g z) perpendicular to the car tangent p'.
 * The p' a term lies along that tangent, so it cancels and N doesn't depend on a. The
 * fixed-point solve therefore converges in at most two passes, even with absurd friction. To
 * exercise the non-convergence guard, the tests call `solve_implicit` directly with a map that
 * diverges.
 */
#include <cmath>
#include <stdexcept>
#include <string>

#include "coaster/implicit.hpp"
#include "coaster/sim.hpp"
#include "coaster/train.hpp"
#include "doctest/doctest.h"
#include "support/test_tracks.hpp"

using namespace coaster;
using namespace coaster::test;

namespace {

constexpr Dissipation kFrictionOnly{.friction = true, .drag = false, .zones = false};
constexpr Dissipation kDragOnly{.friction = false, .drag = true, .zones = false};

Simulator make_sim(const Track &track, TrainParams params, Dissipation diss, double start_s,
                   double speed) {
    Simulator sim(track, params, {}, start_s);
    sim.set_dissipation(diss);
    sim.set_velocity(speed);
    return sim;
}

} // namespace

TEST_CASE("sim_dissipation: friction on a straight decelerates at mu_r g") {
    const TrainParams params;
    const Track track = straight(1000.0);
    Simulator sim = make_sim(track, params, kFrictionOnly, 50.0, 10.0);
    sim.step();
    CHECK(std::abs(sim.state().a - (-params.mu_r * params.gravity)) < 1e-6);
}

TEST_CASE("sim_dissipation: friction opposes backward motion too") {
    const TrainParams params;
    const Track track = straight(1000.0);
    Simulator sim = make_sim(track, params, kFrictionOnly, 500.0, -10.0);
    CHECK(std::abs(sim.state().a - (params.mu_r * params.gravity)) < 1e-6);
}

TEST_CASE("sim_dissipation: friction does not drive a train at rest") {
    const Track track = straight(1000.0);
    Simulator sim = make_sim(track, TrainParams{}, kFrictionOnly, 50.0, 0.0);
    CHECK(sim.state().a == 0.0);
    sim.step_n(100);
    CHECK(sim.state().v == 0.0);
}

TEST_CASE("sim_dissipation: drag on a straight decelerates at rho cda v^2 / 2M") {
    const TrainParams params;
    const Track track = straight(1000.0);
    Simulator sim = make_sim(track, params, kDragOnly, 50.0, 30.0);
    const double expected = -0.5 * params.air_density * params.cda * 900.0 / params.total_mass();
    CHECK(std::abs(sim.state().a - expected) < 1e-6);
    sim.step();
    CHECK(std::abs(sim.state().a - expected) < 1e-6);
}

TEST_CASE("sim_dissipation: friction on a flat circle uses the full wheel load") {
    constexpr double kRadius = 30.0;
    constexpr double kSpeed = 20.0;
    TrainParams params;
    params.com_offset = 0.0;
    const Track track = flat_circle(kRadius);
    Simulator sim = make_sim(track, params, kFrictionOnly, 0.0, kSpeed);
    const double centripetal = kSpeed * kSpeed / kRadius;
    const double expected = -params.mu_r * std::hypot(params.gravity, centripetal);
    CHECK(std::abs(sim.state().a - expected) < 1e-6);
    sim.step();
    CHECK(sim.last_implicit_iterations() >= 1);
    CHECK(sim.last_implicit_iterations() <= 2);
}

TEST_CASE("sim_dissipation: absurd friction still solves exactly (wheel load is a-independent)") {
    // The plan expected this case to diverge. N doesn't depend on a, so it converges, and the
    // result must equal the closed form.
    constexpr double kRadius = 5.0;
    constexpr double kSpeed = 30.0;
    TrainParams params;
    params.mu_r = 50.0;
    params.com_offset = 0.0;
    const Track track = flat_circle(kRadius);
    Simulator sim = make_sim(track, params, kFrictionOnly, 0.0, kSpeed);
    const double expected = -params.mu_r * std::hypot(params.gravity, kSpeed * kSpeed / kRadius);
    // Relative 1e-8 covers the Hermite interpolation error of the curvature at h/r = 0.05.
    CHECK(sim.state().a == doctest::Approx(expected).epsilon(1e-8));
    CHECK(sim.last_implicit_iterations() <= 2);
}

TEST_CASE("sim_dissipation: solve_implicit returns the fixed point and its iteration count") {
    // a = 0.1 a + 1.8 contracts to a = 2, gaining one decimal digit per pass.
    const ImplicitSolution sol =
        solve_implicit([](double acc) { return (0.1 * acc) + 1.8; }, {.seed = 0.0, .arc = 3.0});
    CHECK(std::abs(sol.accel - 2.0) < 1e-9);
    CHECK(sol.iterations > 1);
    CHECK(sol.iterations <= kImplicitMaxIterations);
}

TEST_CASE("sim_dissipation: a constant map converges after one pass when seeded at its value") {
    const ImplicitSolution sol =
        solve_implicit([](double) { return 4.0; }, {.seed = 4.0, .arc = 0.0});
    CHECK(sol.accel == 4.0);
    CHECK(sol.iterations == 1);
}

TEST_CASE("sim_dissipation: a divergent implicit solve throws naming s and the iteration count "
          "(Review Focus 5)") {
    // a = -2 a + 1 has a fixed point at 1/3 but the iteration diverges from any other seed.
    std::string message;
    try {
        static_cast<void>(solve_implicit([](double acc) { return (-2.0 * acc) + 1.0; },
                                         {.seed = 0.0, .arc = 12.5}));
    } catch (const std::runtime_error &err) {
        message = err.what();
    }
    CHECK(message.find("did not converge") != std::string::npos);
    CHECK(message.find("s=12.5") != std::string::npos);
    CHECK(message.find("after 20 iterations") != std::string::npos);
}

TEST_CASE("sim_dissipation: energy decreases monotonically on a banked circle") {
    const Track track = banked_circle(40.0, 0.6);
    Simulator sim(track, TrainParams{}, {}, 0.0);
    sim.set_velocity(15.0);
    double energy_prev = sim.mechanical_energy();
    for (int i = 0; i < 20000; ++i) {
        sim.step();
        const double energy = sim.mechanical_energy();
        REQUIRE(energy < energy_prev);
        energy_prev = energy;
    }
    CHECK(sim.state().v < 15.0);
    CHECK(sim.state().v > 0.0);
}
