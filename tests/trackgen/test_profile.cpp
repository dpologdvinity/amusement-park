/**
 * @file test_profile.cpp
 * @brief Tests for the elevation interpolant, the profile loader's validation, and the shipped
 *        Ride of Steel profile (fixed anchors and helix clearance at plan crossings).
 */
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "doctest/doctest.h"
#include "fixtures.hpp"
#include "nlohmann/json.hpp"
#include "trackgen/plan.hpp"
#include "trackgen/profile.hpp"

using namespace coaster::trackgen;
using coaster::test::read_repo_file;
using coaster::test::ride_plan;
using nlohmann::json;

namespace {

constexpr double kInfinity = std::numeric_limits<double>::infinity();

const Profile &ride_profile() {
    static const Profile profile =
        load_profile(read_repo_file("data/ride-of-steel/profile.json"), ride_plan().length());
    return profile;
}

/// A small valid profile for a 1500 m plan; tests break one field at a time.
json valid_profile() {
    return json::parse(R"({
        "knots": [[0, 60, 0, -0.05], [50, 2, 0, 0.02], [700, 10, 0.1], [1400, 1.1, 0, 0]],
        "zones": [{"kind": "Brake", "sh_begin": 1200, "sh_end": 1240, "target_speed": 4,
                   "max_force": 60000, "gain": 3},
                  {"kind": "Chain", "sh_begin": 1375, "sh_end": 1495, "target_speed": 3.3,
                   "max_force": 120000, "gain": 20}],
        "markers": [{"name": "lift_crest", "sh": 0, "t_crest": 0},
                    {"name": "untimed", "sh": 400, "t_crest": null}],
        "bank_overrides": [{"sh_begin": 100, "sh_end": 140,
                            "sh_bank_deg": [[100, 0], [120, 45], [140, 0]]}],
        "plan_overrides": [{"osm_s_begin": 900, "osm_s_end": 1000, "offset_m_left": -6},
                           {"osm_s_begin": 1100, "osm_s_end": 1140, "offset_m_left": 2.5}],
        "train": {"car_mass_empty": 850, "mu_r": 0.004, "cda": 1.5}
    })");
}

Profile load(const json &doc) { return load_profile(doc.dump(), 1500.0); }

/// load() must throw std::runtime_error whose message contains every string in @p keys.
void check_rejects(const json &doc, const std::vector<std::string> &keys) {
    try {
        static_cast<void>(load(doc));
        FAIL("accepted: " << doc.dump());
    } catch (const std::runtime_error &err) {
        const std::string what = err.what();
        for (const auto &key : keys) {
            INFO("message: " << what);
            CHECK(what.find(key) != std::string::npos);
        }
    }
}

} // namespace

TEST_CASE("trackgen profile: Elevation hits every knot and is C2 across knots and the wrap") {
    const std::vector<ElevationKnot> knots{
        {.sh = 0.0, .z = 64.5, .slope = 0.0, .z2 = -0.05},
        {.sh = 30.0, .z = 33.0, .slope = -2.475, .z2 = 0.0},
        {.sh = 62.0, .z = 2.0, .slope = 0.0, .z2 = 0.025},
        {.sh = 400.0, .z = 12.0, .slope = 0.2, .z2 = -0.01},
        {.sh = 950.0, .z = 50.0, .slope = 0.53, .z2 = 0.0},
    };
    const double len = 1000.0;
    const Elevation elev(knots, len);
    double worst_jump = 0.0;
    for (const auto &knot : knots) {
        CHECK(elev.z(knot.sh) == doctest::Approx(knot.z).epsilon(1e-12));
        CHECK(elev.dz(knot.sh) == doctest::Approx(knot.slope).epsilon(1e-12).scale(1.0));
        CHECK(elev.d2z(knot.sh) == doctest::Approx(knot.z2).epsilon(1e-12).scale(1.0));
        // Approach each knot from the left (the previous segment, or the wrap for sh = 0).
        const double left =
            knot.sh > 0.0 ? std::nextafter(knot.sh, -kInfinity) : std::nextafter(len, -kInfinity);
        worst_jump = std::max(worst_jump, std::abs(elev.d2z(left) - knot.z2));
        CHECK(elev.z(left) == doctest::Approx(knot.z).epsilon(1e-9));
        CHECK(elev.dz(left) == doctest::Approx(knot.slope).epsilon(1e-9).scale(1.0));
    }
    CHECK(worst_jump < 1e-9);
    // Periodic: sh and sh ± len are the same point.
    CHECK(elev.z(1010.0) == doctest::Approx(elev.z(10.0)));
    CHECK(elev.z(-10.0) == doctest::Approx(elev.z(990.0)));
    // dz and d2z are the derivatives of z (central differences).
    const double hstep = 1e-4;
    for (double arc = 1.3; arc < len; arc += 37.0) {
        CHECK((elev.z(arc + hstep) - elev.z(arc - hstep)) / (2 * hstep) ==
              doctest::Approx(elev.dz(arc)).epsilon(1e-6).scale(1.0));
        CHECK((elev.dz(arc + hstep) - elev.dz(arc - hstep)) / (2 * hstep) ==
              doctest::Approx(elev.d2z(arc)).epsilon(1e-6).scale(1.0));
    }
}

TEST_CASE("trackgen profile: Elevation wraps before the first knot when it is past sh = 0") {
    const std::vector<ElevationKnot> knots{
        {.sh = 20.0, .z = 5.0, .slope = 0.1, .z2 = 0.0},
        {.sh = 60.0, .z = 9.0, .slope = 0.0, .z2 = -0.01},
        {.sh = 90.0, .z = 4.0, .slope = -0.05, .z2 = 0.002},
    };
    const double len = 100.0;
    const Elevation elev(knots, len);
    // sh in [0, 20) and [90, 100) lie on the same wrap segment from 90 to 120.
    CHECK(elev.z(0.0) == doctest::Approx(elev.z(len)));
    CHECK(elev.z(std::nextafter(len, -kInfinity)) == doctest::Approx(elev.z(0.0)).epsilon(1e-9));
    CHECK(elev.dz(std::nextafter(len, -kInfinity)) ==
          doctest::Approx(elev.dz(0.0)).epsilon(1e-9).scale(1.0));
    CHECK(elev.d2z(std::nextafter(len, -kInfinity)) ==
          doctest::Approx(elev.d2z(0.0)).epsilon(1e-9).scale(1.0));
    CHECK(elev.z(std::nextafter(20.0, -kInfinity)) == doctest::Approx(5.0).epsilon(1e-9));
    CHECK(elev.dz(std::nextafter(20.0, -kInfinity)) ==
          doctest::Approx(0.1).epsilon(1e-9).scale(1.0));
    CHECK(elev.z(90.0) == doctest::Approx(4.0));
    CHECK(elev.z(-95.0) == doctest::Approx(elev.z(5.0)));
}

TEST_CASE("trackgen profile: Elevation reproduces a quintic exactly between knots") {
    // A quintic Hermite segment reproduces any polynomial of degree <= 5 from its end data, so
    // knots sampled from p(sh) give back p, p' and p'' everywhere inside [0, 60].
    const auto poly = [](double arc) {
        return 2.0 + (0.3 * arc) - (0.02 * arc * arc) + (4e-4 * arc * arc * arc) -
               (3e-6 * std::pow(arc, 4)) + (1e-8 * std::pow(arc, 5));
    };
    const auto poly_d1 = [](double arc) {
        return 0.3 - (0.04 * arc) + (1.2e-3 * arc * arc) - (1.2e-5 * std::pow(arc, 3)) +
               (5e-8 * std::pow(arc, 4));
    };
    const auto poly_d2 = [](double arc) {
        return -0.04 + (2.4e-3 * arc) - (3.6e-5 * arc * arc) + (2e-7 * std::pow(arc, 3));
    };
    std::vector<ElevationKnot> knots;
    for (const double arc : {0.0, 7.0, 25.0, 41.5, 60.0}) {
        knots.push_back({.sh = arc, .z = poly(arc), .slope = poly_d1(arc), .z2 = poly_d2(arc)});
    }
    const Elevation elev(knots, 100.0);
    for (double arc = 0.0; arc <= 60.0; arc += 0.37) {
        CHECK(elev.z(arc) == doctest::Approx(poly(arc)).epsilon(1e-10));
        CHECK(elev.dz(arc) == doctest::Approx(poly_d1(arc)).epsilon(1e-9).scale(1.0));
        CHECK(elev.d2z(arc) == doctest::Approx(poly_d2(arc)).epsilon(1e-8).scale(1.0));
    }
}

TEST_CASE("trackgen profile: Elevation rejects bad knots") {
    const ElevationKnot first{.sh = 0.0, .z = 1.0, .slope = 0.0, .z2 = 0.0};
    const ElevationKnot second{.sh = 10.0, .z = 2.0, .slope = 0.0, .z2 = 0.0};
    CHECK_THROWS_AS(Elevation({first}, 100.0), std::invalid_argument);
    CHECK_THROWS_AS(Elevation({second, first}, 100.0), std::invalid_argument);
    CHECK_THROWS_AS(Elevation({first, first}, 100.0), std::invalid_argument);
    CHECK_THROWS_AS(Elevation({first, second}, 10.0), std::invalid_argument);
    CHECK_THROWS_AS(Elevation({first, second}, 0.0), std::invalid_argument);
    ElevationKnot nan_knot = second;
    nan_knot.slope = std::nan("");
    CHECK_THROWS_AS(Elevation({first, nan_knot}, 100.0), std::invalid_argument);
}

TEST_CASE("trackgen profile: a valid profile round-trips every field") {
    const Profile prof = load(valid_profile());
    REQUIRE(prof.knots.size() == 4);
    CHECK(prof.knots[2].sh == 700.0);
    CHECK(prof.knots[2].slope == 0.1);
    CHECK(prof.knots[2].z2 == 0.0); // omitted z2 defaults to 0
    REQUIRE(prof.zones.size() == 2);
    CHECK(prof.zones[0].kind == coaster::ZoneKind::Brake);
    CHECK(prof.zones[1].kind == coaster::ZoneKind::Chain);
    CHECK(prof.zones[1].sh_end == 1495.0);
    CHECK(prof.zones[1].gain == 20.0);
    CHECK(prof.zones[1].target_speed == 3.3);
    CHECK(prof.zones[1].max_force == 120000.0);
    CHECK(prof.zones[1].sh_begin == 1375.0);
    CHECK(prof.zones[0].sh_begin == 1200.0);
    CHECK(prof.zones[0].sh_end == 1240.0);
    CHECK(prof.zones[0].target_speed == 4.0);
    CHECK(prof.zones[0].max_force == 60000.0);
    CHECK(prof.zones[0].gain == 3.0);
    CHECK(prof.knots[0].sh == 0.0);
    CHECK(prof.knots[0].z == 60.0);
    CHECK(prof.knots[0].slope == 0.0);
    CHECK(prof.knots[0].z2 == -0.05);
    CHECK(prof.knots[1].z2 == 0.02);
    CHECK(prof.knots[3].sh == 1400.0);
    CHECK(prof.knots[3].z == 1.1);
    CHECK(prof.markers[1].name == "untimed");
    CHECK(prof.markers[1].sh == 400.0);
    CHECK(prof.bank_overrides[0].sh_begin == 100.0);
    CHECK(prof.bank_overrides[0].sh_end == 140.0);
    REQUIRE(prof.bank_overrides[0].sh_bank_deg.size() == 3);
    CHECK(prof.bank_overrides[0].sh_bank_deg[1].first == 120.0);
    CHECK(prof.bank_overrides[0].sh_bank_deg[2].second == 0.0);
    CHECK(prof.train.car_mass_empty == 850.0);
    CHECK(prof.train.cda == 1.5);
    REQUIRE(prof.markers.size() == 2);
    CHECK(prof.markers[0].name == "lift_crest");
    CHECK(prof.markers[0].target_t_crest == 0.0);
    CHECK(std::isnan(prof.markers[1].target_t_crest));
    REQUIRE(prof.bank_overrides.size() == 1);
    CHECK(prof.bank_overrides[0].sh_bank_deg[1].second == 45.0);
    CHECK(prof.train.mu_r == 0.004);
    CHECK(prof.train.cars == 8); // unspecified fields keep their defaults
    REQUIRE(prof.plan_overrides.size() == 2);
    CHECK(prof.plan_overrides[0].osm_s_begin == 900.0);
    CHECK(prof.plan_overrides[0].osm_s_end == 1000.0);
    CHECK(prof.plan_overrides[0].offset_m_left == -6.0);
    CHECK(prof.plan_overrides[1].offset_m_left == 2.5);
}

TEST_CASE("trackgen profile: mu_r accepts the sourced polyurethane-wheel range [0.002, 0.015]") {
    // US patent 6,598,919: PU coaster wheels on steel roll at 0.010-0.017 of the load (ruling
    // T12-mu widened the range from an unsourced 0.006 cap).
    for (const double mu_r : {0.002, 0.006, 0.010, 0.015}) {
        CAPTURE(mu_r);
        auto doc = valid_profile();
        doc["train"]["mu_r"] = mu_r;
        CHECK(load(doc).train.mu_r == mu_r);
    }
}

TEST_CASE("trackgen profile: gravity is pinned to standard gravity (ruling FR-gravity)") {
    // g is a constant of the model, not a calibration knob: only 9.80665 m/s² is accepted.
    auto doc = valid_profile();
    doc["train"]["gravity"] = 9.80665;
    CHECK(load(doc).train.gravity == 9.80665);
    doc["train"].erase("gravity");
    CHECK(load(doc).train.gravity == 9.80665); // the TrainParams default
    for (const double gravity : {9.7, 9.8, 9.81, 9.9, 9.806650001}) {
        CAPTURE(gravity);
        doc["train"]["gravity"] = gravity;
        check_rejects(doc, {"train", "gravity", "9.80665"});
    }
    // Air density stays a calibration input inside its validated range.
    doc["train"].erase("gravity");
    doc["train"]["air_density"] = 1.1;
    CHECK(load(doc).train.air_density == 1.1);
    doc["train"]["air_density"] = 2.5;
    check_rejects(doc, {"train", "air_density"});
}

TEST_CASE("trackgen profile: plan_overrides are optional and load before the plan is fitted") {
    auto doc = valid_profile();
    // load_plan_overrides needs no plan length: the overrides are applied before fit_plan.
    const auto early = load_plan_overrides(doc.dump());
    REQUIRE(early.size() == 2);
    CHECK(early[1].osm_s_begin == 1100.0);
    CHECK(early[1].osm_s_end == 1140.0);
    CHECK(early[1].offset_m_left == 2.5);
    doc.erase("plan_overrides");
    CHECK(load(doc).plan_overrides.empty());
    CHECK(load_plan_overrides(doc.dump()).empty());
    CHECK_THROWS_AS(static_cast<void>(load_plan_overrides("{")), std::runtime_error);
}

TEST_CASE("trackgen profile: malformed profiles are rejected naming the key") {
    SUBCASE("unsorted knots") {
        auto doc = valid_profile();
        doc["knots"][2][0] = 40;
        check_rejects(doc, {"knots[2]", "sh"});
    }
    SUBCASE("duplicate knot sh") {
        auto doc = valid_profile();
        doc["knots"][1][0] = 0;
        check_rejects(doc, {"knots[1]", "sh"});
    }
    SUBCASE("knot sh past the plan length") {
        auto doc = valid_profile();
        doc["knots"][3][0] = 1500;
        check_rejects(doc, {"knots[3]", "sh"});
    }
    SUBCASE("negative knot sh") {
        auto doc = valid_profile();
        doc["knots"][0][0] = -1;
        check_rejects(doc, {"knots[0]", "sh"});
    }
    SUBCASE("knot of the wrong arity") {
        auto doc = valid_profile();
        doc["knots"][1] = json::array({50, 2});
        check_rejects(doc, {"knots[1]"});
    }
    SUBCASE("zone sh_begin >= sh_end") {
        auto doc = valid_profile();
        doc["zones"][1]["sh_begin"] = 1495;
        check_rejects(doc, {"zones[1]", "sh_begin"});
    }
    SUBCASE("zone sh past the plan length") {
        auto doc = valid_profile();
        doc["zones"][1]["sh_end"] = 1501;
        check_rejects(doc, {"zones[1]", "sh_end"});
    }
    SUBCASE("unknown zone kind") {
        auto doc = valid_profile();
        doc["zones"][0]["kind"] = "Booster";
        check_rejects(doc, {"zones[0]", "kind", "Booster"});
    }
    SUBCASE("zone value refused by validate_zone") {
        auto doc = valid_profile();
        doc["zones"][0]["gain"] = 1000;
        check_rejects(doc, {"zones[0]", "gain"});
    }
    SUBCASE("marker sh out of range") {
        auto doc = valid_profile();
        doc["markers"][1]["sh"] = 2000;
        check_rejects(doc, {"markers[1]", "sh"});
    }
    SUBCASE("duplicate marker name") {
        auto doc = valid_profile();
        doc["markers"][1]["name"] = "lift_crest";
        check_rejects(doc, {"markers[1]", "name"});
    }
    SUBCASE("bank override points unsorted") {
        auto doc = valid_profile();
        doc["bank_overrides"][0]["sh_bank_deg"][1][0] = 90;
        check_rejects(doc, {"bank_overrides[0]", "sh_bank_deg[1]"});
    }
    SUBCASE("bank override sh_begin >= sh_end") {
        auto doc = valid_profile();
        doc["bank_overrides"][0]["sh_end"] = 100;
        check_rejects(doc, {"bank_overrides[0]", "sh_begin"});
    }
    SUBCASE("plan override begin >= end") {
        auto doc = valid_profile();
        doc["plan_overrides"][0]["osm_s_end"] = 900;
        check_rejects(doc, {"plan_overrides[0]", "osm_s_begin"});
    }
    SUBCASE("negative plan override begin") {
        auto doc = valid_profile();
        doc["plan_overrides"][0]["osm_s_begin"] = -5;
        check_rejects(doc, {"plan_overrides[0]", "osm_s_begin"});
    }
    SUBCASE("plan overrides overlapping or unsorted") {
        auto doc = valid_profile();
        doc["plan_overrides"][1]["osm_s_begin"] = 990;
        check_rejects(doc, {"plan_overrides[1]", "osm_s_begin"});
    }
    SUBCASE("plan override offset too large") {
        auto doc = valid_profile();
        doc["plan_overrides"][0]["offset_m_left"] = 40;
        check_rejects(doc, {"plan_overrides[0]", "offset_m_left"});
    }
    SUBCASE("plan override missing a field") {
        auto doc = valid_profile();
        doc["plan_overrides"][1].erase("offset_m_left");
        check_rejects(doc, {"plan_overrides[1]", "offset_m_left"});
    }
    SUBCASE("plan override unknown key") {
        auto doc = valid_profile();
        doc["plan_overrides"][0]["sh_begin"] = 3;
        check_rejects(doc, {"plan_overrides[0]", "sh_begin"});
    }
    SUBCASE("mu_r out of range") {
        auto doc = valid_profile();
        doc["train"]["mu_r"] = 0.016;
        check_rejects(doc, {"train", "mu_r"});
        doc["train"]["mu_r"] = 0.0019;
        check_rejects(doc, {"train", "mu_r"});
    }
    SUBCASE("cda out of range") {
        auto doc = valid_profile();
        doc["train"]["cda"] = 0.5;
        check_rejects(doc, {"train", "cda"});
    }
    SUBCASE("car mass out of range") {
        auto doc = valid_profile();
        doc["train"]["car_mass_empty"] = 1200;
        check_rejects(doc, {"train", "car_mass_empty"});
    }
    SUBCASE("unknown train field") {
        auto doc = valid_profile();
        doc["train"]["mu"] = 0.004;
        check_rejects(doc, {"train", "mu"});
    }
    SUBCASE("unknown top-level key") {
        auto doc = valid_profile();
        doc["zone"] = json::array();
        check_rejects(doc, {"zone"});
    }
    SUBCASE("wrong value type") {
        auto doc = valid_profile();
        doc["zones"][0]["target_speed"] = "fast";
        check_rejects(doc, {"zones[0]", "target_speed"});
    }
    SUBCASE("missing knots") {
        auto doc = valid_profile();
        doc.erase("knots");
        check_rejects(doc, {"knots"});
    }
    SUBCASE("not JSON") {
        CHECK_THROWS_AS(static_cast<void>(load_profile("{", 1500.0)), std::runtime_error);
    }
    SUBCASE("number out of double range") {
        CHECK_THROWS_AS(
            static_cast<void>(load_profile(R"({"knots": [[0, 1e400, 0], [10, 2, 0]]})", 1500.0)),
            std::runtime_error);
    }
}

TEST_CASE("trackgen profile: the repository profile loads and holds the fixed anchors") {
    const Profile &prof = ride_profile();
    const Elevation elev(prof.knots, ride_plan().length());
    // Lift crest heartline 64.5 m (rail 63.4 m + 1.1 m).
    CHECK(elev.z(0.0) == doctest::Approx(64.5));
    // Drop bottom heartline 2.0 m (62.5 m drop).
    double min_z = kInfinity;
    for (double arc = 40.0; arc <= 90.0; arc += 0.05) {
        min_z = std::min(min_z, elev.z(arc));
    }
    // Absolute tolerances: doctest::Approx scales epsilon by 1 + |value|.
    CHECK(std::abs(min_z - 2.0) <= 0.3);
    // Steepest point of the first drop is 68°.
    double max_angle = 0.0;
    for (double arc = 0.0; arc <= 62.0; arc += 0.05) {
        max_angle = std::max(max_angle, std::atan(std::abs(elev.dz(arc))));
    }
    CHECK(std::abs((max_angle * 180.0 / std::numbers::pi) - 68.0) <= 1.0);
    // The heartline never dips below the station heartline height (rails at grade).
    double lowest = kInfinity;
    for (double arc = 0.0; arc < ride_plan().length(); arc += 0.25) {
        lowest = std::min(lowest, elev.z(arc));
    }
    CHECK(lowest >= 1.1 - 1e-9);
}

TEST_CASE("trackgen profile: the heartline clears itself by 6 m at every plan crossing") {
    const Elevation elev(ride_profile().knots, ride_plan().length());
    const auto crossings = find_plan_crossings(ride_plan());
    REQUIRE(!crossings.empty());
    for (const Crossing &hit : crossings) {
        INFO("crossing at sh " << hit.sh_a << " (z " << elev.z(hit.sh_a) << ") / " << hit.sh_b
                               << " (z " << elev.z(hit.sh_b) << ")");
        CHECK(std::abs(elev.z(hit.sh_a) - elev.z(hit.sh_b)) >= 6.0);
    }
}

TEST_CASE("trackgen profile: the repository profile's zones and markers") {
    const Profile &prof = ride_profile();
    REQUIRE(prof.zones.size() == 5);
    CHECK(prof.zones.back().kind == coaster::ZoneKind::Chain);
    CHECK(prof.zones.back().sh_end < ride_plan().length());
    const auto crest =
        std::find_if(prof.markers.begin(), prof.markers.end(),
                     [](const MarkerSpec &mark) { return mark.name == "lift_crest"; });
    REQUIRE(crest != prof.markers.end());
    CHECK(crest->sh == 0.0);
    CHECK(prof.markers.size() == 11);
}
