/**
 * @file test_osm_plan.cpp
 * @brief Tests for OSM loading, the G2 plan fit of the real Ride of Steel centreline, and plan
 *        self-crossings.
 */
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "doctest/doctest.h"
#include "fixtures.hpp"
#include "trackgen/osm.hpp"
#include "trackgen/plan.hpp"

using namespace coaster::trackgen;
using coaster::test::osm_arc_lengths;
using coaster::test::ride_osm;
using coaster::test::ride_plan;

namespace {

double dist(PlanPoint lhs, PlanPoint rhs) { return std::hypot(lhs.x - rhs.x, lhs.y - rhs.y); }

double rad2deg(double rad) { return rad * 180.0 / std::numbers::pi; }

/// Total signed turning (degrees) over [from, to], integrating curvature by Simpson's rule.
double turning_deg(const PlanCurve &plan, double from, double to) {
    const int steps = 4000;
    const double step = (to - from) / steps;
    double sum = plan.curvature(from) + plan.curvature(to);
    for (int i = 1; i < steps; ++i) {
        sum += (i % 2 == 1 ? 4.0 : 2.0) * plan.curvature(from + (i * step));
    }
    return rad2deg(sum * step / 3.0);
}

/// GeoJSON with one `node_ids` LineString through @p coords ("[lon, lat], ..." text).
std::string geojson_with(const std::string &coords) {
    return R"({"type": "FeatureCollection", "features": [
        {"type": "Feature", "properties": {"name": "decoy"},
         "geometry": {"type": "LineString", "coordinates": [[0, 0], [1, 1]]}},
        {"type": "Feature", "properties": {"node_ids": [1, 2, 3]},
         "geometry": {"type": "LineString", "coordinates": [)" +
           coords + "]}}]}";
}

/// Regular polygon of @p count vertices on a circle of @p radius, counter-clockwise.
std::vector<PlanPoint> polygon(int count, double radius) {
    std::vector<PlanPoint> out;
    for (int i = 0; i < count; ++i) {
        const double ang = 2.0 * std::numbers::pi * i / count;
        out.push_back({radius * std::cos(ang), radius * std::sin(ang)});
    }
    return out;
}

} // namespace

TEST_CASE("trackgen osm: loads the closed ride loop with the lift crest at the origin") {
    const auto &osm = ride_osm();
    CHECK((osm.size() == 95 || osm.size() == 96));
    CHECK(osm.front().x == 0.0);
    CHECK(osm.front().y == 0.0);
    // The closing duplicate is dropped, so the loop is implicit.
    CHECK(dist(osm.front(), osm.back()) > 1.0);
    // Polyline length matches ride-stats.md (1,502 m horizontal).
    const auto arcs = osm_arc_lengths();
    const double closed = arcs.back() + dist(osm.back(), osm.front());
    CHECK(closed == doctest::Approx(1502.0).epsilon(0.01));
}

TEST_CASE("trackgen osm: equirectangular projection about the first coordinate") {
    // 0.001° of latitude north, and 0.001° of longitude east at 60° N (cos = 0.5).
    const auto pts = load_osm_plan(geojson_with("[10, 60], [10, 60.001], [10.001, 60], [10, 60]"));
    REQUIRE(pts.size() == 3);
    const double arc = kEarthRadius * 0.001 * std::numbers::pi / 180.0;
    CHECK(pts[1].x == doctest::Approx(0.0));
    CHECK(pts[1].y == doctest::Approx(arc).epsilon(1e-9));
    CHECK(pts[2].x == doctest::Approx(0.5 * arc).epsilon(1e-9));
    CHECK(pts[2].y == doctest::Approx(0.0));
}

TEST_CASE("trackgen osm: rejects input without a usable node_ids LineString") {
    CHECK_THROWS_AS(load_osm_plan("not json"), std::runtime_error);
    CHECK_THROWS_AS(load_osm_plan(R"({"type": "FeatureCollection", "features": []})"),
                    std::runtime_error);
    CHECK_THROWS_AS(load_osm_plan(geojson_with("[10, 60], [10, 60.001]")), std::runtime_error);
    CHECK_THROWS_AS(load_osm_plan(geojson_with("[10, 60], [10, \"x\"], [10.001, 60]")),
                    std::runtime_error);
    // Repeats collapse: A, B, B, A is only two distinct points.
    CHECK_THROWS_AS(load_osm_plan(geojson_with("[10, 60], [10, 60.001], [10, 60.001], [10, 60]")),
                    std::runtime_error);
    // A number too large for a double is a load error, not a stray json exception.
    CHECK_THROWS_AS(load_osm_plan(geojson_with("[10, 60], [10, 1e400], [10.001, 60]")),
                    std::runtime_error);
}

TEST_CASE("trackgen osm: skips malformed features and drops interior repeats") {
    const auto pts = load_osm_plan(R"({"type": "FeatureCollection", "features": [
        {"type": "Feature", "properties": {"node_ids": [1]}, "geometry": {"type": 42}},
        {"type": "Feature", "properties": {"node_ids": [1, 2, 3]},
         "geometry": {"type": "LineString",
                      "coordinates": [[10, 60], [10, 60.001], [10, 60.001], [10.001, 60]]}}]})");
    REQUIRE(pts.size() == 3);
    CHECK(pts[0].x == 0.0);
    CHECK(pts[0].y == 0.0);
}

TEST_CASE("trackgen plan: fits a polygon with a circle of the same radius") {
    const PlanCurve plan = fit_plan(polygon(36, 50.0), {});
    CHECK(plan.length() == doctest::Approx(2.0 * std::numbers::pi * 50.0).epsilon(0.002));
    for (double arc = 0.0; arc < plan.length(); arc += 1.0) {
        const double kappa = plan.curvature(arc);
        CHECK(std::abs(kappa - 0.02) <= 0.02 * 0.02);
    }
    CHECK(dist(plan.point(0.0), {50.0, 0.0}) < 0.05);
}

TEST_CASE("trackgen plan: rejects degenerate input and bad options") {
    CHECK_THROWS_AS(fit_plan(polygon(3, 50.0), {}), std::invalid_argument);
    CHECK_THROWS_AS(fit_plan(polygon(36, 50.0), {.min_radius = 0.0}), std::invalid_argument);
    CHECK_THROWS_AS(fit_plan(polygon(36, 50.0), {.max_deviation = -1.0}), std::invalid_argument);
    auto bad = polygon(36, 50.0);
    bad[4].x = std::nan("");
    CHECK_THROWS_AS(fit_plan(bad, {}), std::invalid_argument);
}

TEST_CASE("trackgen plan: the Ride of Steel fit is unit speed, C2 and closed") {
    const PlanCurve &plan = ride_plan();
    const double len = plan.length();
    // Absolute tolerances: doctest::Approx scales epsilon by 1 + |value|.
    CHECK(std::abs(len - 1502.0) <= 30.0);

    // Finite differences of point() and d1() agree with d1() and d2(): the derivatives are
    // consistent and the parameter is arc length.
    const double hstep = 1e-3;
    double worst_d1 = 0.0;
    double worst_d2 = 0.0;
    double worst_speed = 0.0;
    for (double arc = 0.37; arc < len; arc += 7.3) {
        const PlanPoint fwd = plan.point(arc + hstep);
        const PlanPoint back = plan.point(arc - hstep);
        const PlanPoint tan = plan.d1(arc);
        const PlanPoint fd1{(fwd.x - back.x) / (2 * hstep), (fwd.y - back.y) / (2 * hstep)};
        worst_d1 = std::max(worst_d1, dist(fd1, tan));
        const PlanPoint tfwd = plan.d1(arc + hstep);
        const PlanPoint tback = plan.d1(arc - hstep);
        const PlanPoint fd2{(tfwd.x - tback.x) / (2 * hstep), (tfwd.y - tback.y) / (2 * hstep)};
        worst_d2 = std::max(worst_d2, dist(fd2, plan.d2(arc)));
        worst_speed = std::max(worst_speed, std::abs(std::hypot(tan.x, tan.y) - 1.0));
        const PlanPoint acc = plan.d2(arc);
        CHECK(((tan.x * acc.y) - (tan.y * acc.x)) == doctest::Approx(plan.curvature(arc)));
    }
    CHECK(worst_d1 < 1e-6);
    CHECK(worst_d2 < 1e-6);
    CHECK(worst_speed < 1e-12);

    // Closed: position, tangent and curvature agree across the wrap.
    CHECK(dist(plan.point(len - 1e-9), plan.point(0.0)) < 1e-6);
    CHECK(dist(plan.point(len), plan.point(0.0)) < 1e-9);
    CHECK(dist(plan.point(-5.0), plan.point(len - 5.0)) < 1e-9);
    CHECK(dist(plan.d1(len - 1e-9), plan.d1(0.0)) < 1e-6);
    CHECK(plan.curvature(len - 1e-9) == doctest::Approx(plan.curvature(0.0)).epsilon(1e-6));
    // The loop turns once clockwise in total.
    CHECK(rad2deg(plan.heading(len - 1e-9) - plan.heading(0.0)) == doctest::Approx(-360.0));
}

TEST_CASE("trackgen plan: the Ride of Steel fit starts at the lift crest and follows OSM") {
    const PlanCurve &plan = ride_plan();
    // sh = 0 is the foot of the perpendicular from the lift crest (OSM point 0).
    const PlanPoint origin = plan.point(0.0);
    const PlanPoint tan = plan.d1(0.0);
    CHECK(dist(origin, {0.0, 0.0}) < 1.0);
    CHECK(std::abs((origin.x * tan.x) + (origin.y * tan.y)) < 1e-6);
    CHECK(plan.nearest_sh({0.0, 0.0}) == doctest::Approx(0.0).epsilon(1e-6));

    // Every OSM point is within 5 m, except within 40 m of the station hairpin (OSM sh ≈
    // 1320–1337), where the mapped ~5 m radius is replaced by one of at least 12 m.
    const auto &osm = ride_osm();
    const auto arcs = osm_arc_lengths();
    for (std::size_t i = 0; i < osm.size(); ++i) {
        if (arcs[i] >= 1320.0 - 40.0 && arcs[i] <= 1337.0 + 40.0) {
            continue;
        }
        const double dev = dist(plan.point(plan.nearest_sh(osm[i])), osm[i]);
        INFO("OSM point " << i << " at OSM sh " << arcs[i]);
        CHECK(dev <= 5.0);
    }
}

TEST_CASE("trackgen plan: the Ride of Steel fit stays near the OSM polyline") {
    // The other direction from the test above: every curve point is near the mapped track,
    // within 5 m, or within max_deviation + min_radius = 17 m around the hairpin.
    const PlanCurve &plan = ride_plan();
    const auto &osm = ride_osm();
    const auto arcs = osm_arc_lengths();
    for (double arc = 0.0; arc < plan.length(); arc += 1.0) {
        const PlanPoint pos = plan.point(arc);
        double best = 1e9;
        double best_osm_sh = 0.0;
        for (std::size_t i = 0; i < osm.size(); ++i) {
            const PlanPoint from = osm[i];
            const PlanPoint to_pt = osm[(i + 1) % osm.size()];
            const PlanPoint dir{to_pt.x - from.x, to_pt.y - from.y};
            const double seg2 = (dir.x * dir.x) + (dir.y * dir.y);
            const double frac = std::clamp(
                (((pos.x - from.x) * dir.x) + ((pos.y - from.y) * dir.y)) / seg2, 0.0, 1.0);
            const double dist =
                std::hypot(pos.x - (from.x + (frac * dir.x)), pos.y - (from.y + (frac * dir.y)));
            if (dist < best) {
                best = dist;
                best_osm_sh = arcs[i] + (frac * std::sqrt(seg2));
            }
        }
        const bool hairpin = best_osm_sh >= 1320.0 - 40.0 && best_osm_sh <= 1337.0 + 40.0;
        INFO("curve sh " << arc << " nearest OSM sh " << best_osm_sh);
        CHECK(best <= (hairpin ? 17.0 : 5.0));
    }
}

TEST_CASE("trackgen plan: a min_radius the map can't take is rejected, not detoured around") {
    // The station hairpin legs are ~10 m apart; a 20 m radius would need a long detour.
    CHECK_THROWS_AS(static_cast<void>(fit_plan(ride_osm(), {.min_radius = 20.0})),
                    std::runtime_error);
}

TEST_CASE("trackgen plan: nearest_sh recovers points on the curve") {
    const PlanCurve &plan = ride_plan();
    for (double arc = 3.1; arc < plan.length(); arc += 97.0) {
        const double found = plan.nearest_sh(plan.point(arc));
        CHECK(dist(plan.point(found), plan.point(arc)) < 1e-6);
        CHECK(found >= 0.0);
        CHECK(found < plan.length());
    }
}

TEST_CASE("trackgen plan: the Ride of Steel fit has radius >= 12 m and smooth curvature") {
    const PlanCurve &plan = ride_plan();
    const double step = 0.25;
    const auto count = static_cast<int>(std::floor(plan.length() / step));
    double max_kappa = 0.0;
    double max_jump = 0.0;
    double prev = plan.curvature(0.0);
    for (int i = 1; i <= count; ++i) {
        const double kappa = plan.curvature(i * step);
        max_kappa = std::max(max_kappa, std::abs(kappa));
        max_jump = std::max(max_jump, std::abs(kappa - prev));
        prev = kappa;
    }
    max_jump = std::max(max_jump, std::abs(plan.curvature(0.0) - prev)); // across the wrap
    // Radius on a 2 cm grid too: curvature is quadratic per ~4 m span with |dκ/dsh| < 0.008,
    // so between 2 cm samples it can't exceed the sampled maximum by more than ~1e-4 1/m.
    // (fit_plan also checks the exact per-span maximum and throws if the cap is broken.)
    for (double arc = 0.0; arc < plan.length(); arc += 0.02) {
        max_kappa = std::max(max_kappa, std::abs(plan.curvature(arc)));
    }
    CHECK(1.0 / max_kappa >= 12.0);
    CHECK(max_jump < 0.002);
}

TEST_CASE("trackgen plan: the helices turn 540 degrees right and 500 degrees left") {
    const PlanCurve &plan = ride_plan();
    CHECK(std::abs(turning_deg(plan, 350.0, 677.0) - -540.0) <= 30.0);
    CHECK(std::abs(turning_deg(plan, 890.0, 1133.0) - 500.0) <= 30.0);
    // heading() agrees with integrated curvature.
    CHECK(rad2deg(plan.heading(677.0) - plan.heading(350.0)) ==
          doctest::Approx(turning_deg(plan, 350.0, 677.0)).epsilon(1e-6));
}

TEST_CASE("trackgen plan: self-crossings lie in the helices") {
    const PlanCurve &plan = ride_plan();
    const auto crossings = find_plan_crossings(plan);
    CHECK(crossings.size() >= 2);
    // Each helix crosses itself (OSM layers 1/2). The 500° helix passes over its own entry,
    // which sits a few metres before the nominal 890 m start, hence the 10 m margin.
    const auto in_helix = [](double from, double to) {
        const double margin = 10.0;
        const auto inside = [&](double lo, double hi) {
            return from >= lo - margin && to <= hi + margin;
        };
        return inside(350.0, 677.0) || inside(890.0, 1133.0);
    };
    bool first_helix = false;
    bool second_helix = false;
    for (const Crossing &hit : crossings) {
        INFO("crossing at sh " << hit.sh_a << " / " << hit.sh_b);
        CHECK(hit.sh_a < hit.sh_b);
        CHECK(in_helix(hit.sh_a, hit.sh_b));
        CHECK(dist(plan.point(hit.sh_a), plan.point(hit.sh_b)) < 1e-6);
        first_helix = first_helix || hit.sh_b < 700.0;
        second_helix = second_helix || hit.sh_a > 800.0;
    }
    CHECK(first_helix);
    CHECK(second_helix);
    CHECK(std::is_sorted(
        crossings.begin(), crossings.end(),
        [](const Crossing &lhs, const Crossing &rhs) { return lhs.sh_a < rhs.sh_a; }));
}

TEST_CASE("trackgen plan: a figure eight crosses itself once and rejects a bad step") {
    // Lemniscate-like loop through 40 points; the two lobes cross at the origin.
    std::vector<PlanPoint> pts;
    for (int i = 0; i < 40; ++i) {
        const double ang = 2.0 * std::numbers::pi * i / 40;
        pts.push_back({80.0 * std::sin(ang), 40.0 * std::sin(2.0 * ang)});
    }
    const PlanCurve plan = fit_plan(pts, {});
    const auto crossings = find_plan_crossings(plan);
    REQUIRE(crossings.size() == 1);
    CHECK(dist(plan.point(crossings[0].sh_a), {0.0, 0.0}) < 0.5);
    CHECK_THROWS_AS(static_cast<void>(find_plan_crossings(plan, 0.0)), std::invalid_argument);
}

TEST_CASE("trackgen plan: from_heading builds a closed circle and rejects an open loop") {
    // Constant heading coefficients with one turn: a circle of circumference 100 m.
    const double len = 100.0;
    const PlanCurve circle = PlanCurve::from_heading(
        {.coeffs = std::vector<double>(16, 0.0), .turns = 1, .length = len, .start = {0.0, 0.0}});
    const double radius = len / (2.0 * std::numbers::pi);
    CHECK(circle.curvature(12.3) == doctest::Approx(1.0 / radius));
    CHECK(dist(circle.point(len / 2.0), {0.0, 2.0 * radius}) < 1e-9);
    // heading() keeps counting laps: across the seam and over several laps.
    CHECK(circle.heading(len) - circle.heading(0.0) == doctest::Approx(2.0 * std::numbers::pi));
    CHECK(circle.heading((2.0 * len) + 10.0) - circle.heading(10.0) ==
          doctest::Approx(4.0 * std::numbers::pi));
    CHECK(circle.heading(-len) - circle.heading(0.0) == doctest::Approx(-2.0 * std::numbers::pi));
    // A tiny negative arc whose residual rounds to L must not keep the extra -1 lap.
    CHECK(circle.heading(-1e-16) == doctest::Approx(circle.heading(0.0)));

    // A straight line (no turns) does not close.
    CHECK_THROWS_AS(
        static_cast<void>(PlanCurve::from_heading(
            {.coeffs = std::vector<double>(4, 0.0), .turns = 0, .length = len, .start = {}})),
        std::invalid_argument);
    // A length too small to split into spans.
    CHECK_THROWS_AS(static_cast<void>(PlanCurve::from_heading(
                        {.coeffs = std::vector<double>(4, 0.0),
                         .turns = 1,
                         .length = std::numeric_limits<double>::denorm_min(),
                         .start = {}})),
                    std::invalid_argument);
    // A sample step that would need an absurd number of chords.
    CHECK_THROWS_AS(static_cast<void>(find_plan_crossings(circle, 1e-20)), std::invalid_argument);
    CHECK(find_plan_crossings(circle).empty());
}
