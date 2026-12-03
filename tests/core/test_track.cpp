/**
 * @file test_track.cpp
 * @brief Unit tests for coaster::Track: construction checks, wrapping, and quintic Hermite eval.
 */
#include <cmath>
#include <limits>
#include <numbers>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "coaster/track.hpp"
#include "doctest/doctest.h"
#include "support/test_tracks.hpp"

using namespace coaster;
using namespace coaster::test;

namespace {

double dist(const Vec3 &lhs, const Vec3 &rhs) { return norm(lhs - rhs); }

/// Analytic point on flat_circle(radius): left turn from the origin heading +x.
TrackPoint circle_point(double radius, double arc) {
    const double phi = arc / radius;
    return {
        .pos = {radius * std::sin(phi), radius * (1.0 - std::cos(phi)), 0.0},
        .d1 = {std::cos(phi), std::sin(phi), 0.0},
        .d2 = {-std::sin(phi) / radius, std::cos(phi) / radius, 0.0},
        .up = {0, 0, 1},
        .up_d1 = {0, 0, 0},
        .up_d2 = {0, 0, 0},
    };
}

std::vector<TrackSample> line_samples(std::size_t count, double spacing) {
    std::vector<TrackSample> out;
    for (std::size_t i = 0; i < count; ++i) {
        const double arc = static_cast<double>(i) * spacing;
        out.push_back({.s = arc,
                       .pos = {arc, 0, 0},
                       .d1 = {1, 0, 0},
                       .d2 = {0, 0, 0},
                       .up = {0, 0, 1},
                       .up_d1 = {0, 0, 0},
                       .up_d2 = {0, 0, 0}});
    }
    return out;
}

} // namespace

TEST_CASE("track: flat circle matches the analytic position and curvature at random s") {
    const double radius = 30.0;
    const Track track = flat_circle(radius);
    std::mt19937 rng(12345);
    std::uniform_real_distribution<double> pick(0.0, track.length());
    for (int i = 0; i < 1000; ++i) {
        const double arc = pick(rng);
        const TrackPoint got = track.eval(arc);
        const TrackPoint want = circle_point(radius, arc);
        CHECK(dist(got.pos, want.pos) < 1e-6);
        CHECK(dist(got.d1, want.d1) < 1e-6);
        CHECK(dist(got.d2, want.d2) < 1e-5);
        CHECK(dist(got.up, want.up) < 1e-9);
    }
}

TEST_CASE("track: length and spacing are reported") {
    const Track track = flat_circle(30.0);
    CHECK(track.length() == doctest::Approx(2.0 * std::numbers::pi * 30.0));
    CHECK(track.spacing() <= kTestSpacing);
    CHECK(track.spacing() > 0.99 * kTestSpacing);
    CHECK(static_cast<double>(track.samples().size()) * track.spacing() ==
          doctest::Approx(track.length()));
}

TEST_CASE("track: wrap maps any s into the range 0 to length") {
    const Track track = flat_circle(30.0);
    const double len = track.length();
    CHECK(track.wrap(-1.0) == len - 1.0);
    CHECK(track.wrap(0.0) == 0.0);
    CHECK(track.wrap(len) == 0.0);
    CHECK(track.wrap((2.0 * len) + 0.5) == doctest::Approx(0.5));
    CHECK(track.wrap(-1e-20) < len);
}

TEST_CASE("track: eval wraps s so cars behind the lead car past s = 0 evaluate at L - d") {
    const Track track = flat_circle(30.0);
    const double len = track.length();
    CHECK(dist(track.eval(len + 0.3).pos, track.eval(0.3).pos) < 1e-9);
    CHECK(dist(track.eval(-0.7).pos, track.eval(len - 0.7).pos) < 1e-9);
    CHECK(dist(track.eval(-0.7).d1, circle_point(30.0, len - 0.7).d1) < 1e-6);
}

TEST_CASE("track: eval is continuous across the s = 0 seam") {
    const Track track = flat_circle(30.0);
    const double len = track.length();
    const TrackPoint after = track.eval(1e-9);
    const TrackPoint before = track.eval(len - 1e-9);
    CHECK(dist(after.pos, before.pos) < 1e-6);
    CHECK(dist(after.d1, before.d1) < 1e-6);
    CHECK(dist(after.d2, before.d2) < 1e-6);
    CHECK(dist(after.up, before.up) < 1e-6);
}

TEST_CASE("track: eval reproduces a quintic polynomial exactly inside a segment") {
    // Quintic Hermite interpolation must be exact for any degree-5 polynomial.
    const auto poly = [](double arc) {
        const double val = (0.01 * std::pow(arc, 5)) - (0.2 * std::pow(arc, 3)) + arc;
        const double d1 = (0.05 * std::pow(arc, 4)) - (0.6 * arc * arc) + 1.0;
        const double d2 = (0.2 * std::pow(arc, 3)) - (1.2 * arc);
        return TrackPoint{.pos = {val, 0, 0},
                          .d1 = {d1, 0, 0},
                          .d2 = {d2, 0, 0},
                          .up = {0, val, 0},
                          .up_d1 = {0, d1, 0},
                          .up_d2 = {0, d2, 0}};
    };
    // Non-unit spacing, so the len and len^2 scaling of the end derivatives is exercised.
    const Track track = make_track(poly, 10.5, 0.7);
    for (const double arc : {0.0, 0.25, 1.5, 4.9, 8.75}) {
        const TrackPoint got = track.eval(arc);
        const TrackPoint want = poly(arc);
        CHECK(dist(got.pos, want.pos) < 1e-9);
        CHECK(dist(got.d1, want.d1) < 1e-9);
        CHECK(dist(got.d2, want.d2) < 1e-9);
        CHECK(dist(got.up, want.up) < 1e-9);
        CHECK(dist(got.up_d1, want.up_d1) < 1e-9);
        CHECK(dist(got.up_d2, want.up_d2) < 1e-9);
    }
}

TEST_CASE("track: generator point functions have derivatives that match their own values") {
    // Finite-difference the closed-form point functions themselves (not the Hermite interpolant,
    // whose derivatives agree with its values by construction), so a wrong analytic derivative
    // in a generator is caught.
    const double grav = 9.80665;
    struct Case {
        std::string name;
        PointFn func;
        double lo, hi;
    };
    const std::vector<Case> cases = {
        {"straight", straight_point(), 5.0, 45.0},
        {"incline", incline_point(0.3), 5.0, 45.0},
        {"flat circle", banked_circle_point(12.0, 0.0), 0.0, 2.0 * std::numbers::pi * 12.0},
        {"banked circle", banked_circle_point(40.0, 0.6), 0.0, 2.0 * std::numbers::pi * 40.0},
        {"tilted circle", tilted_circle_point(25.0, 0.4, 0.5), 0.0, 2.0 * std::numbers::pi * 25.0},
        // Covers the apex (s = 50) and both sides of it.
        {"parabola crest", parabola_crest_point(12.0, grav), 5.0, 95.0},
    };
    const double step = 1e-4;
    for (const Case &cse : cases) {
        CAPTURE(cse.name);
        for (double arc = cse.lo; arc <= cse.hi; arc += 2.5) {
            CAPTURE(arc);
            const TrackPoint mid = cse.func(arc);
            const TrackPoint fwd = cse.func(arc + step);
            const TrackPoint bwd = cse.func(arc - step);
            CHECK(dist((fwd.pos - bwd.pos) / (2 * step), mid.d1) < 1e-6);
            CHECK(dist((fwd.d1 - bwd.d1) / (2 * step), mid.d2) < 1e-6);
            CHECK(dist((fwd.up - bwd.up) / (2 * step), mid.up_d1) < 1e-6);
            CHECK(dist((fwd.up_d1 - bwd.up_d1) / (2 * step), mid.up_d2) < 1e-6);
            CHECK(norm(mid.d1) == doctest::Approx(1.0).epsilon(1e-9));
            CHECK(dot(mid.d1, mid.up) == doctest::Approx(0.0).scale(1.0));
        }
    }
}

TEST_CASE("track: banked circle rolls up toward the centre of the turn") {
    const double bank = 0.6;
    const TrackPoint pnt = banked_circle(40.0, bank).eval(0.0);
    // At the origin the track heads +x and the centre of the left turn is +y.
    CHECK(pnt.up.y == doctest::Approx(std::sin(bank)));
    CHECK(pnt.up.z == doctest::Approx(std::cos(bank)));
}

TEST_CASE("track: parabola crest has curvature g / v0^2 at the apex and is horizontal there") {
    const double speed = 12.0;
    const double grav = 9.80665;
    const TrackPoint apex = parabola_crest(speed, grav).eval(kParabolaApexS);
    CHECK(apex.d1.x == doctest::Approx(1.0));
    CHECK(apex.d1.z == doctest::Approx(0.0).scale(1.0));
    CHECK(apex.d2.z == doctest::Approx(-grav / (speed * speed)));
}

TEST_CASE("track: constructor rejects fewer than 4 samples") {
    CHECK_THROWS_AS(Track(line_samples(3, 1.0), 3.0), std::invalid_argument);
}

TEST_CASE("track: constructor rejects non-uniform spacing") {
    std::vector<TrackSample> samples = line_samples(8, 1.0);
    samples[4].s += 0.01;
    CHECK_THROWS_AS(Track(samples, 8.0), std::invalid_argument);
}

TEST_CASE("track: constructor rejects spacing drift that accumulates over many samples") {
    // Each step is only 0.9e-9 off, but the last sample ends up 1.8e-5 from k * spacing.
    const std::size_t count = 20000;
    std::vector<TrackSample> samples = line_samples(count, 0.25);
    for (std::size_t i = 2; i < count; ++i) {
        samples[i].s += 0.9e-9 * static_cast<double>(i - 1);
    }
    CHECK_THROWS_AS(Track(samples, 0.25 * static_cast<double>(count)), std::invalid_argument);
}

TEST_CASE("track: constructor rejects a length that is wrong relative to a tiny spacing") {
    // The loop is 4e-12 long, so a 5e-10 length is off by over 100 sample spacings.
    CHECK_THROWS_AS(Track(line_samples(4, 1e-12), 5e-10), std::invalid_argument);
    CHECK_NOTHROW(Track(line_samples(4, 1e-12), 4e-12));
}

TEST_CASE("track: constructor rejects samples[0].s != 0") {
    std::vector<TrackSample> samples = line_samples(8, 1.0);
    for (TrackSample &smp : samples) {
        smp.s += 0.5;
    }
    CHECK_THROWS_AS(Track(samples, 8.0), std::invalid_argument);
}

TEST_CASE("track: constructor rejects a length that does not close the loop") {
    CHECK_THROWS_AS(Track(line_samples(8, 1.0), 9.0), std::invalid_argument);
    CHECK_NOTHROW(Track(line_samples(8, 1.0), 8.0));
}

TEST_CASE("track: wrap and eval reject non-finite s") {
    const Track track = flat_circle(30.0);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    CHECK_THROWS_AS((void)track.wrap(nan), std::invalid_argument);
    CHECK_THROWS_AS((void)track.wrap(inf), std::invalid_argument);
    CHECK_THROWS_AS((void)track.wrap(-inf), std::invalid_argument);
    CHECK_THROWS_AS((void)track.eval(nan), std::invalid_argument);
}

TEST_CASE("track: wrap is the exact remainder even for huge s") {
    const Track track = flat_circle(30.0);
    const double length = track.length();
    const double huge = (1e12 * length) + 0.3;
    // fmod is exact for finite inputs, so it is the reference remainder.
    CHECK(track.wrap(huge) == std::fmod(huge, length));
    CHECK(track.wrap(-huge) == length - std::fmod(huge, length));
}

TEST_CASE("track: wrap keeps values just below the length and just below zero in range") {
    const Track track = flat_circle(30.0);
    const double length = track.length();
    const double below = std::nextafter(length, 0.0);
    CHECK(track.wrap(below) == below);
    const double tiny_neg = track.wrap(-1e-300);
    CHECK(tiny_neg >= 0.0);
    CHECK(tiny_neg < length);
}

TEST_CASE("track: eval at a sample boundary returns the stored sample") {
    const Track track = flat_circle(30.0);
    for (const std::size_t idx : {std::size_t{1}, std::size_t{17}, track.samples().size() - 1}) {
        const TrackSample &smp = track.samples()[idx];
        const TrackPoint pnt = track.eval(smp.s);
        CHECK(dist(pnt.pos, smp.pos) < 1e-12);
        CHECK(dist(pnt.d1, smp.d1) < 1e-12);
        CHECK(dist(pnt.d2, smp.d2) < 1e-12);
    }
}

TEST_CASE("track: constructor rejects non-finite sample values") {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    SUBCASE("NaN arc length past the second sample") {
        std::vector<TrackSample> samples = line_samples(8, 1.0);
        samples[3].s = nan;
        CHECK_THROWS_AS(Track(samples, 8.0), std::invalid_argument);
    }
    SUBCASE("NaN position") {
        std::vector<TrackSample> samples = line_samples(8, 1.0);
        samples[5].pos.y = nan;
        CHECK_THROWS_AS(Track(samples, 8.0), std::invalid_argument);
    }
    SUBCASE("infinite up derivative") {
        std::vector<TrackSample> samples = line_samples(8, 1.0);
        samples[2].up_d2.z = std::numeric_limits<double>::infinity();
        CHECK_THROWS_AS(Track(samples, 8.0), std::invalid_argument);
    }
    SUBCASE("NaN length") {
        CHECK_THROWS_AS(Track(line_samples(8, 1.0), nan), std::invalid_argument);
    }
}
