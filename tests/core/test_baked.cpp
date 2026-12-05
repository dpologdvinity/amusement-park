/**
 * @file test_baked.cpp
 * @brief Unit tests for the baked-track binary format (serialize_baked / parse_baked).
 */
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "coaster/baked.hpp"
#include "doctest/doctest.h"
#include "support/test_tracks.hpp"

using namespace coaster;
using namespace coaster::test;

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

/// Non-default values for every TrainParams field, so a dropped or reordered field shows up.
TrainParams sample_train() {
    return {.cars = 6,
            .riders_per_car = 2,
            .car_mass_empty = 912.5,
            .rider_mass = 71.25,
            .car_pitch = 2.75,
            .com_offset = -0.35,
            .mu_r = 0.0042,
            .cda = 1.625,
            .air_density = 1.19,
            .gravity = 9.80665};
}

BakedTrack sample_baked() {
    return BakedTrack{
        .track = flat_circle(2.0),
        .zones =
            {
                {.kind = ZoneKind::Chain,
                 .s_begin = 1.5,
                 .s_end = 9.25,
                 .target_speed = 3.3,
                 .max_force = 120000.0,
                 .gain = 20.0},
                {.kind = ZoneKind::Brake,
                 .s_begin = 10.0,
                 .s_end = 12.0,
                 .target_speed = 0.1,
                 .max_force = 5e4,
                 .gain = 7.5},
            },
        .markers =
            {
                {.name = "lift crest", .s = 0.0, .target_t_crest = 0.0},
                {.name = "\xe2\x9b\xb0 hill", .s = 6.5, .target_t_crest = 17.1},
                {.name = "", .s = 11.0, .target_t_crest = kNaN},
            },
        .train = sample_train(),
    };
}

bool same_bits(double lhs, double rhs) {
    return std::bit_cast<std::uint64_t>(lhs) == std::bit_cast<std::uint64_t>(rhs);
}

bool same_vec(const Vec3 &lhs, const Vec3 &rhs) {
    return same_bits(lhs.x, rhs.x) && same_bits(lhs.y, rhs.y) && same_bits(lhs.z, rhs.z);
}

std::uint32_t read_u32(const std::vector<std::uint8_t> &bytes, std::size_t off) {
    return static_cast<std::uint32_t>(bytes[off]) |
           (static_cast<std::uint32_t>(bytes[off + 1]) << 8) |
           (static_cast<std::uint32_t>(bytes[off + 2]) << 16) |
           (static_cast<std::uint32_t>(bytes[off + 3]) << 24);
}

} // namespace

TEST_CASE("baked: round trip preserves every field exactly") {
    const BakedTrack orig = sample_baked();
    const BakedTrack back = parse_baked(serialize_baked(orig));

    CHECK(same_bits(back.track.length(), orig.track.length()));
    REQUIRE(back.track.samples().size() == orig.track.samples().size());
    for (std::size_t i = 0; i < orig.track.samples().size(); ++i) {
        const TrackSample &want = orig.track.samples()[i];
        const TrackSample &got = back.track.samples()[i];
        CHECK(same_bits(got.s, want.s));
        CHECK(same_vec(got.pos, want.pos));
        CHECK(same_vec(got.d1, want.d1));
        CHECK(same_vec(got.d2, want.d2));
        CHECK(same_vec(got.up, want.up));
        CHECK(same_vec(got.up_d1, want.up_d1));
        CHECK(same_vec(got.up_d2, want.up_d2));
    }

    REQUIRE(back.zones.size() == orig.zones.size());
    for (std::size_t i = 0; i < orig.zones.size(); ++i) {
        CHECK(back.zones[i].kind == orig.zones[i].kind);
        CHECK(same_bits(back.zones[i].s_begin, orig.zones[i].s_begin));
        CHECK(same_bits(back.zones[i].s_end, orig.zones[i].s_end));
        CHECK(same_bits(back.zones[i].target_speed, orig.zones[i].target_speed));
        CHECK(same_bits(back.zones[i].max_force, orig.zones[i].max_force));
        CHECK(same_bits(back.zones[i].gain, orig.zones[i].gain));
    }

    REQUIRE(back.markers.size() == orig.markers.size());
    for (std::size_t i = 0; i < orig.markers.size(); ++i) {
        CHECK(back.markers[i].name == orig.markers[i].name);
        CHECK(same_bits(back.markers[i].s, orig.markers[i].s));
        CHECK(same_bits(back.markers[i].target_t_crest, orig.markers[i].target_t_crest));
    }
    CHECK(std::isnan(back.markers[2].target_t_crest));

    CHECK(back.train.cars == orig.train.cars);
    CHECK(back.train.riders_per_car == orig.train.riders_per_car);
    CHECK(same_bits(back.train.car_mass_empty, orig.train.car_mass_empty));
    CHECK(same_bits(back.train.rider_mass, orig.train.rider_mass));
    CHECK(same_bits(back.train.car_pitch, orig.train.car_pitch));
    CHECK(same_bits(back.train.com_offset, orig.train.com_offset));
    CHECK(same_bits(back.train.mu_r, orig.train.mu_r));
    CHECK(same_bits(back.train.cda, orig.train.cda));
    CHECK(same_bits(back.train.air_density, orig.train.air_density));
    CHECK(same_bits(back.train.gravity, orig.train.gravity));
}

TEST_CASE("baked: round trip works with no zones and no markers") {
    const BakedTrack orig{.track = straight(20.0), .zones = {}, .markers = {}};
    const BakedTrack back = parse_baked(serialize_baked(orig));
    CHECK(back.zones.empty());
    CHECK(back.markers.empty());
    CHECK(back.track.samples().size() == orig.track.samples().size());
}

TEST_CASE("baked: binary layout is v2 little-endian") {
    const BakedTrack orig = sample_baked();
    const std::vector<std::uint8_t> bytes = serialize_baked(orig);
    CHECK(std::string(bytes.begin(), bytes.begin() + 4) == "RTRK");
    CHECK(read_u32(bytes, 4) == 2U);
    const std::size_t count = orig.track.samples().size();
    CHECK(read_u32(bytes, 16) == count);
    // header(20) + samples(19 doubles each) + n_zones(4) + zones(1 + 5 doubles each)
    // + n_markers(4) + markers(2 + name + 2 doubles each) + train(2 i32 + 8 doubles)
    const std::size_t names = 10 + 8 + 0; // "lift crest", 3-byte glyph + " hill", ""
    const std::size_t expected = 20 + (count * 19 * 8) + 4 + (2 * (1 + 40)) + 4 +
                                 ((3 * (2 + 16)) + names) + (2 * 4) + (8 * 8);
    CHECK(bytes.size() == expected);
    CHECK(read_u32(bytes, 20 + (count * 19 * 8)) == 2U);
}

TEST_CASE("baked: bad magic throws runtime_error mentioning magic") {
    std::vector<std::uint8_t> bytes = serialize_baked(sample_baked());
    bytes[0] = 'X';
    try {
        (void)parse_baked(bytes);
        FAIL("expected std::runtime_error");
    } catch (const std::runtime_error &err) {
        CHECK(std::string(err.what()).find("magic") != std::string::npos);
    }
}

TEST_CASE("baked: versions other than 2 throw runtime_error") {
    for (const std::uint8_t version : {std::uint8_t{0}, std::uint8_t{3}}) {
        std::vector<std::uint8_t> bytes = serialize_baked(sample_baked());
        bytes[4] = version;
        CHECK_THROWS_AS((void)parse_baked(bytes), std::runtime_error);
    }
}

TEST_CASE("baked: a v1 file is rejected with a rebuild hint") {
    std::vector<std::uint8_t> bytes = serialize_baked(sample_baked());
    bytes[4] = 1;
    try {
        (void)parse_baked(bytes);
        FAIL("expected std::runtime_error");
    } catch (const std::runtime_error &err) {
        const std::string what = err.what();
        CHECK(what.find("version 1") != std::string::npos);
        CHECK(what.find("rebuild it with trackbuild") != std::string::npos);
    }
}

TEST_CASE("baked: station_start_s is the midpoint of a normal Station zone") {
    BakedTrack baked{.track = flat_circle(100.0), .zones = {}, .markers = {}};
    baked.zones = {Zone{.kind = ZoneKind::Chain, .s_begin = 10.0, .s_end = 20.0},
                   Zone{.kind = ZoneKind::Station, .s_begin = 100.0, .s_end = 140.0}};
    CHECK(station_start_s(baked) == doctest::Approx(120.0));
}

TEST_CASE("baked: station_start_s wraps the midpoint of a seam-spanning Station zone") {
    BakedTrack baked{
        .track = flat_circle(1000.0 / (2.0 * std::numbers::pi)), .zones = {}, .markers = {}};
    const double length = baked.track.length();
    baked.zones = {Zone{.kind = ZoneKind::Station, .s_begin = length - 50.0, .s_end = 50.0}};
    CHECK(station_start_s(baked) == doctest::Approx(0.0).epsilon(1e-9));
    baked.zones = {Zone{.kind = ZoneKind::Station, .s_begin = length - 30.0, .s_end = 50.0}};
    CHECK(station_start_s(baked) == doctest::Approx(10.0));
}

TEST_CASE("baked: station_start_s throws without a Station zone") {
    const BakedTrack baked{.track = flat_circle(100.0), .zones = {}, .markers = {}};
    CHECK_THROWS_AS((void)station_start_s(baked), std::invalid_argument);
}

TEST_CASE("baked: every truncation of a valid file throws runtime_error") {
    const std::vector<std::uint8_t> bytes = serialize_baked(sample_baked());
    for (std::size_t len = 0; len < bytes.size(); ++len) {
        const std::vector<std::uint8_t> cut(bytes.begin(),
                                            bytes.begin() + static_cast<std::ptrdiff_t>(len));
        CHECK_THROWS_AS((void)parse_baked(cut), std::runtime_error);
    }
}

TEST_CASE("baked: trailing bytes throw runtime_error") {
    std::vector<std::uint8_t> bytes = serialize_baked(sample_baked());
    bytes.push_back(0);
    CHECK_THROWS_AS((void)parse_baked(bytes), std::runtime_error);
}

TEST_CASE("baked: an absurd sample count is rejected without allocating") {
    std::vector<std::uint8_t> bytes = serialize_baked(sample_baked());
    bytes[16] = 0xFF;
    bytes[17] = 0xFF;
    bytes[18] = 0xFF;
    bytes[19] = 0xFF;
    CHECK_THROWS_AS((void)parse_baked(bytes), std::runtime_error);
}

TEST_CASE("baked: an unknown zone kind throws runtime_error") {
    std::vector<std::uint8_t> bytes = serialize_baked(sample_baked());
    const std::size_t zone_kind = 20 + (sample_baked().track.samples().size() * 19 * 8) + 4;
    bytes[zone_kind] = 9;
    CHECK_THROWS_AS((void)parse_baked(bytes), std::runtime_error);
}

TEST_CASE("baked: samples that fail Track validation surface as runtime_error") {
    std::vector<std::uint8_t> bytes = serialize_baked(sample_baked());
    // Corrupt the first sample's s (first f64 after the 20-byte header) so samples[0].s != 0.
    bytes[20 + 7] = 0x3F;
    CHECK_THROWS_AS((void)parse_baked(bytes), std::runtime_error);
}

TEST_CASE("baked: invalid zones and markers are rejected as runtime_error") {
    const auto rejects = [](auto mutate) {
        BakedTrack baked = sample_baked();
        mutate(baked);
        const std::vector<std::uint8_t> bytes = serialize_baked(baked);
        CHECK_THROWS_AS((void)parse_baked(bytes), std::runtime_error);
    };
    rejects([](BakedTrack &bkd) { bkd.zones[0].s_begin = kNaN; });
    rejects([](BakedTrack &bkd) { bkd.zones[0].s_end = bkd.track.length() + 1.0; });
    rejects([](BakedTrack &bkd) { bkd.zones[0].s_begin = -0.5; });
    rejects([](BakedTrack &bkd) { bkd.zones[1].target_speed = kNaN; });
    rejects([](BakedTrack &bkd) { bkd.zones[1].max_force = -1.0; });
    rejects([](BakedTrack &bkd) { bkd.zones[1].gain = std::numeric_limits<double>::infinity(); });
    rejects([](BakedTrack &bkd) { bkd.zones[1].gain = -2.0; });
    rejects([](BakedTrack &bkd) { bkd.markers[1].s = kNaN; });
    rejects([](BakedTrack &bkd) { bkd.markers[1].s = bkd.track.length(); });
}

TEST_CASE("baked: a zone ending exactly at the track length is valid") {
    BakedTrack baked = sample_baked();
    baked.zones[1].s_end = baked.track.length();
    CHECK_NOTHROW((void)parse_baked(serialize_baked(baked)));
}
