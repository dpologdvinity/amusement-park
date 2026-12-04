/**
 * @file test_pipeline.cpp
 * @brief Tests for `build_track_from_text`: the repository's OSM and profile files build a track
 *        of the right length with the profile's zones and markers, and malformed text throws
 *        `std::runtime_error`.
 */
#include <cmath>
#include <stdexcept>
#include <string>

#include "doctest/doctest.h"
#include "fixtures.hpp"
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
