/**
 * @file test_pipeline.cpp
 * @brief Tests for `build_track_from_text`: the repository track banks at both ends of the
 *        sourced mu_r range, and malformed text throws `std::runtime_error` (a malformed profile
 *        before the expensive plan fit). The build of the shipped files themselves is checked
 *        in test_banking.cpp, sharing one build with the Ride of Steel banking checks.
 */
#include <stdexcept>
#include <string>

#include "doctest/doctest.h"
#include "fixtures.hpp"
#include "nlohmann/json.hpp"
#include "trackgen/pipeline.hpp"

using namespace coaster;
using namespace coaster::trackgen;
using coaster::test::read_repo_file;

namespace {

/// The shipped profile must still bank and complete a lap at both ends of the sourced mu_r
/// range (polyurethane wheels on steel, US patent 6,598,919), so recalibrating friction inside
/// the range can't strand the train on a hill or leave the bank unconverged. Each end is its own
/// TEST_CASE so ctest runs the two (slow, under ASan) builds in parallel.
void check_banks_at_mu_r(double mu_r) {
    const std::string osm = read_repo_file("docs/research/osm-track.geojson");
    nlohmann::json doc = nlohmann::json::parse(read_repo_file("data/ride-of-steel/profile.json"));
    doc["train"]["mu_r"] = mu_r;
    const std::string profile = doc.dump();
    const BuiltTrack built = build_track_from_text({.osm_geojson = osm, .profile_json = profile});
    CHECK(built.profile.train.mu_r == mu_r);
    CHECK(built.banking.max_change_deg < BankingOptions{}.tol_deg);
}

} // namespace

TEST_CASE("build_track_from_text banks the Ride of Steel at the lowest sourced mu_r, 0.002") {
    check_banks_at_mu_r(0.002);
}

TEST_CASE("build_track_from_text banks the Ride of Steel at the highest sourced mu_r, 0.015") {
    check_banks_at_mu_r(0.015);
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
