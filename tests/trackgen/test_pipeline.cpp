/**
 * @file test_pipeline.cpp
 * @brief Tests for `build_track_from_text`: the repository's OSM and profile files build a track
 *        of the right length with the profile's zones and markers, and malformed text throws
 *        `std::runtime_error` (a malformed profile before the expensive plan fit).
 */
#include <cmath>
#include <stdexcept>
#include <string>

#include "doctest/doctest.h"
#include "fixtures.hpp"
#include "nlohmann/json.hpp"
#include "trackgen/pipeline.hpp"

using namespace coaster;
using namespace coaster::trackgen;
using coaster::test::read_repo_file;

TEST_CASE("build_track_from_text bakes the Ride of Steel from the repository files") {
    const std::string osm = read_repo_file("docs/research/osm-track.geojson");
    const std::string profile = read_repo_file("data/ride-of-steel/profile.json");
    const BuiltTrack built = build_track_from_text({.osm_geojson = osm, .profile_json = profile});
    CHECK(std::abs(built.baked.track.length() - 1640.0) <= 50.0);
    CHECK(built.baked.zones.size() == 5);
    CHECK(built.baked.markers.size() == 11);
    CHECK(built.profile.zones.size() == 5);
    CHECK(built.banking.iterations >= 1);
    CHECK(built.banking.length == doctest::Approx(built.baked.track.length()));
}

TEST_CASE("build_track_from_text banks the Ride of Steel across the whole mu_r range") {
    // The shipped profile must still bank and complete a lap at both ends of the sourced mu_r
    // range (polyurethane wheels on steel, US patent 6,598,919), so recalibrating friction
    // inside the range can't strand the train on a hill or leave the bank unconverged.
    const std::string osm = read_repo_file("docs/research/osm-track.geojson");
    const nlohmann::json base =
        nlohmann::json::parse(read_repo_file("data/ride-of-steel/profile.json"));
    for (const double mu_r : {0.002, 0.015}) {
        CAPTURE(mu_r);
        nlohmann::json doc = base;
        doc["train"]["mu_r"] = mu_r;
        const std::string profile = doc.dump();
        const BuiltTrack built =
            build_track_from_text({.osm_geojson = osm, .profile_json = profile});
        CHECK(built.profile.train.mu_r == mu_r);
        CHECK(built.banking.max_change_deg < BankingOptions{}.tol_deg);
    }
}

TEST_CASE("build_track_from_text throws runtime_error on malformed text") {
    const std::string osm = read_repo_file("docs/research/osm-track.geojson");
    const std::string profile = read_repo_file("data/ride-of-steel/profile.json");
    CHECK_THROWS_AS(build_track_from_text({.osm_geojson = "not json", .profile_json = profile}),
                    std::runtime_error);
    CHECK_THROWS_AS(build_track_from_text({.osm_geojson = osm, .profile_json = "{ nope"}),
                    std::runtime_error);
    CHECK_THROWS_AS(build_track_from_text({.osm_geojson = osm, .profile_json = "{}"}),
                    std::runtime_error);
}

TEST_CASE("build_track_from_text checks the profile's shape before the OSM and the plan fit") {
    // The plan fit takes seconds (about 30 under ASan), so a profile that can't load at any plan
    // length is rejected first: the profile error wins even over an unusable OSM text.
    for (const std::string profile :
         {"{}", R"({"knots": [[0, 60, 0], [10, 1, 0]], "train": {"mu": 1}})",
          R"({"knots": [[0, 60, 0], [10, 1, 0]], "zones": 3})"}) {
        CAPTURE(profile);
        try {
            static_cast<void>(
                build_track_from_text({.osm_geojson = "not json", .profile_json = profile}));
            FAIL("accepted");
        } catch (const std::runtime_error &err) {
            CHECK(std::string(err.what()).starts_with("profile: "));
        }
    }
}
