/**
 * @file baked.hpp
 * @brief Baked track (samples + zones + markers) and its binary serialization.
 *
 * The core performs no file I/O: it converts to and from byte buffers, and callers move the
 * bytes. Format v2, little-endian:
 *   "RTRK", u32 version=2, f64 length, u32 n_samples,
 *   n_samples x 19 f64 (s, then pos,d1,d2,up,up_d1,up_d2 as xyz),
 *   u32 n_zones, zones as (u8 kind, f64 s_begin, s_end, target_speed, max_force, gain),
 *   u32 n_markers, markers as (u16 name_len, name bytes, f64 s, f64 target_t_crest),
 *   train: i32 cars, i32 riders_per_car, then f64 car_mass_empty, rider_mass, car_pitch,
 *   com_offset, mu_r, cda, air_density, gravity (TrainParams field order).
 * v1 files (no train) are rejected with a message telling the user to rebuild.
 */
#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "coaster/track.hpp"
#include "coaster/train.hpp"
#include "coaster/zones.hpp"

namespace coaster {

/// A track with its feature zones and calibration markers.
struct BakedTrack {
    Track track;
    std::vector<Zone> zones;
    std::vector<Marker> markers;
    TrainParams train{}; ///< The train this track was built and calibrated for.
};

/// Arc length at the midpoint of the first Station zone, where the train rests at the start.
/// A zone that spans the seam (`s_begin > s_end`, covering [s_begin, L) and [0, s_end)) has its
/// midpoint half its length past `s_begin`; the result is wrapped into [0, L).
/// @throws std::invalid_argument if the track has no Station zone.
double station_start_s(const BakedTrack &baked);

/// Encode as format v2. The serializer writes exactly what it is given and does not validate
/// zones or markers; all validation happens in `parse_baked`, so a buffer produced here may be
/// rejected when parsed (tests rely on this to build invalid inputs). Validate with
/// `validate_zone` / `validate_marker` before serializing if the output must round-trip.
/// @throws std::invalid_argument if a marker name exceeds 65535 bytes or a
/// count exceeds the u32 range.
std::vector<std::uint8_t> serialize_baked(const BakedTrack &baked);

/// Decode format v2. @throws std::runtime_error on bad magic, unsupported version, truncated or
/// trailing data, a v1 file (no train parameters), an unknown zone kind, samples that fail `Track`
/// validation, or zones and markers that fail `validate_zone` / `validate_marker`.
BakedTrack parse_baked(std::span<const std::uint8_t> bytes);

} // namespace coaster
