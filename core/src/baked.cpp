/**
 * @file baked.cpp
 * @brief Little-endian binary (de)serialization of BakedTrack, format v1.
 */
#include "coaster/baked.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace coaster {

// Doubles are stored as their IEEE-754 bit patterns.
static_assert(std::numeric_limits<double>::is_iec559, "baked format needs IEEE-754 doubles");

namespace {

constexpr std::array<std::uint8_t, 4> kMagic = {'R', 'T', 'R', 'K'};
constexpr std::uint32_t kVersion = 1;
constexpr std::size_t kSampleBytes = 19 * sizeof(double);
constexpr std::size_t kZoneBytes = 1 + (5 * sizeof(double));
constexpr std::size_t kMarkerMinBytes = 2 + (2 * sizeof(double));
constexpr std::uint8_t kMinZoneKind = 1;
constexpr std::uint8_t kMaxZoneKind = 4;

/// Appends fixed-width little-endian values to a byte vector.
class Writer {
  public:
    void u8(std::uint8_t val) { out_.push_back(val); }
    void u16(std::uint16_t val) { uint_le<2>(val); }
    void u32(std::uint32_t val) { uint_le<4>(val); }
    void f64(double val) { uint_le<8>(std::bit_cast<std::uint64_t>(val)); }
    void vec(const Vec3 &val) {
        f64(val.x);
        f64(val.y);
        f64(val.z);
    }
    void bytes(const std::string &text) {
        for (const char chr : text) {
            out_.push_back(static_cast<std::uint8_t>(chr));
        }
    }
    std::vector<std::uint8_t> take() { return std::move(out_); }

  private:
    template <int Width> void uint_le(std::uint64_t val) {
        for (int i = 0; i < Width; ++i) {
            out_.push_back(static_cast<std::uint8_t>((val >> (8 * i)) & 0xFFU));
        }
    }
    std::vector<std::uint8_t> out_;
};

/// Bounds-checked little-endian reader; every overrun throws std::runtime_error.
class Reader {
  public:
    explicit Reader(std::span<const std::uint8_t> bytes) : bytes_(bytes) {}

    [[nodiscard]] std::size_t remaining() const { return bytes_.size() - pos_; }

    std::uint8_t u8() { return static_cast<std::uint8_t>(uint_le<1>()); }
    std::uint16_t u16() { return static_cast<std::uint16_t>(uint_le<2>()); }
    std::uint32_t u32() { return static_cast<std::uint32_t>(uint_le<4>()); }
    double f64() { return std::bit_cast<double>(uint_le<8>()); }
    Vec3 vec() {
        const double xval = f64();
        const double yval = f64();
        const double zval = f64();
        return {.x = xval, .y = yval, .z = zval};
    }
    std::string text(std::size_t count) {
        need(count);
        std::string out(count, '\0');
        for (std::size_t i = 0; i < count; ++i) {
            out[i] = static_cast<char>(bytes_[pos_ + i]);
        }
        pos_ += count;
        return out;
    }
    [[nodiscard]] std::array<std::uint8_t, 4> magic() {
        need(4);
        std::array<std::uint8_t, 4> out{};
        std::copy_n(bytes_.begin() + static_cast<std::ptrdiff_t>(pos_), out.size(), out.begin());
        pos_ += 4;
        return out;
    }

  private:
    void need(std::size_t count) const {
        if (remaining() < count) {
            throw std::runtime_error("parse_baked: truncated input");
        }
    }
    template <std::size_t Width> std::uint64_t uint_le() {
        need(Width);
        std::uint64_t val = 0;
        for (std::size_t i = 0; i < Width; ++i) {
            val |= static_cast<std::uint64_t>(bytes_[pos_ + i]) << (8 * i);
        }
        pos_ += Width;
        return val;
    }

    std::span<const std::uint8_t> bytes_;
    std::size_t pos_ = 0;
};

/// Narrow a container size to the format's u32 count field.
std::uint32_t count_u32(std::size_t count, const char *what) {
    if (count > std::numeric_limits<std::uint32_t>::max()) {
        throw std::invalid_argument(std::string("serialize_baked: too many ") + what);
    }
    return static_cast<std::uint32_t>(count);
}

} // namespace

std::vector<std::uint8_t> serialize_baked(const BakedTrack &baked) {
    Writer out;
    for (const std::uint8_t chr : kMagic) {
        out.u8(chr);
    }
    out.u32(kVersion);
    out.f64(baked.track.length());
    out.u32(count_u32(baked.track.samples().size(), "samples"));
    for (const TrackSample &smp : baked.track.samples()) {
        out.f64(smp.s);
        out.vec(smp.pos);
        out.vec(smp.d1);
        out.vec(smp.d2);
        out.vec(smp.up);
        out.vec(smp.up_d1);
        out.vec(smp.up_d2);
    }
    out.u32(count_u32(baked.zones.size(), "zones"));
    for (const Zone &zone : baked.zones) {
        out.u8(static_cast<std::uint8_t>(zone.kind));
        out.f64(zone.s_begin);
        out.f64(zone.s_end);
        out.f64(zone.target_speed);
        out.f64(zone.max_force);
        out.f64(zone.gain);
    }
    out.u32(count_u32(baked.markers.size(), "markers"));
    for (const Marker &mark : baked.markers) {
        if (mark.name.size() > std::numeric_limits<std::uint16_t>::max()) {
            throw std::invalid_argument("serialize_baked: marker name longer than 65535 bytes");
        }
        out.u16(static_cast<std::uint16_t>(mark.name.size()));
        out.bytes(mark.name);
        out.f64(mark.s);
        out.f64(mark.target_t_crest);
    }
    return out.take();
}

BakedTrack parse_baked(std::span<const std::uint8_t> bytes) {
    Reader reader(bytes);
    if (reader.magic() != kMagic) {
        throw std::runtime_error("parse_baked: bad magic (expected \"RTRK\")");
    }
    const std::uint32_t version = reader.u32();
    if (version != kVersion) {
        throw std::runtime_error("parse_baked: unsupported version " + std::to_string(version));
    }
    const double length = reader.f64();

    // Validate counts against the bytes left before allocating, so a corrupt count cannot
    // trigger a huge allocation.
    const std::uint32_t n_samples = reader.u32();
    if (reader.remaining() / kSampleBytes < n_samples) {
        throw std::runtime_error("parse_baked: truncated input (samples)");
    }
    std::vector<TrackSample> samples;
    samples.reserve(n_samples);
    for (std::uint32_t i = 0; i < n_samples; ++i) {
        TrackSample smp{};
        smp.s = reader.f64();
        smp.pos = reader.vec();
        smp.d1 = reader.vec();
        smp.d2 = reader.vec();
        smp.up = reader.vec();
        smp.up_d1 = reader.vec();
        smp.up_d2 = reader.vec();
        samples.push_back(smp);
    }

    const std::uint32_t n_zones = reader.u32();
    if (reader.remaining() / kZoneBytes < n_zones) {
        throw std::runtime_error("parse_baked: truncated input (zones)");
    }
    std::vector<Zone> zones;
    zones.reserve(n_zones);
    for (std::uint32_t i = 0; i < n_zones; ++i) {
        const std::uint8_t kind = reader.u8();
        if (kind < kMinZoneKind || kind > kMaxZoneKind) {
            throw std::runtime_error("parse_baked: unknown zone kind " + std::to_string(kind));
        }
        Zone zone{};
        zone.kind = static_cast<ZoneKind>(kind);
        zone.s_begin = reader.f64();
        zone.s_end = reader.f64();
        zone.target_speed = reader.f64();
        zone.max_force = reader.f64();
        zone.gain = reader.f64();
        zones.push_back(zone);
    }

    const std::uint32_t n_markers = reader.u32();
    if (reader.remaining() / kMarkerMinBytes < n_markers) {
        throw std::runtime_error("parse_baked: truncated input (markers)");
    }
    std::vector<Marker> markers;
    markers.reserve(n_markers);
    for (std::uint32_t i = 0; i < n_markers; ++i) {
        const std::uint16_t name_len = reader.u16();
        Marker mark;
        mark.name = reader.text(name_len);
        mark.s = reader.f64();
        mark.target_t_crest = reader.f64();
        markers.push_back(std::move(mark));
    }
    if (reader.remaining() != 0) {
        throw std::runtime_error("parse_baked: trailing bytes after last marker");
    }

    try {
        BakedTrack baked{.track = Track(std::move(samples), length),
                         .zones = std::move(zones),
                         .markers = std::move(markers)};
        for (const Zone &zone : baked.zones) {
            validate_zone(zone, baked.track.length());
        }
        for (const Marker &mark : baked.markers) {
            validate_marker(mark, baked.track.length());
        }
        return baked;
    } catch (const std::invalid_argument &err) {
        throw std::runtime_error(std::string("parse_baked: ") + err.what());
    }
}

} // namespace coaster
