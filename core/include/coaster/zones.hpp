/**
 * @file zones.hpp
 * @brief Feature zones (force elements) and named markers along the track.
 */
#pragma once

#include <cstdint>
#include <limits>
#include <string>

namespace coaster {

/// Kind of force element acting on the train inside a zone. Values are part of the baked format.
enum class ZoneKind : std::uint8_t { TireDrive = 1, Chain = 2, Brake = 3, Station = 4 };

/// A stretch of track `[s_begin, s_end)` with a speed-regulating force element.
struct Zone {
    ZoneKind kind = ZoneKind::Chain;
    double s_begin = 0.0;
    double s_end = 0.0;
    double target_speed = 0.0; ///< m/s the element drives or brakes the train toward.
    double max_force = 0.0;    ///< Saturation of the element force (N).
    double gain = 0.0;         ///< Proportional gain on speed error (N per m/s).
};

/// Named point on the track with an optional calibration target time since the lift crest.
struct Marker {
    std::string name;
    double s = 0.0;
    /// Seconds since lift crest; NaN means no target.
    double target_t_crest = std::numeric_limits<double>::quiet_NaN();
};

} // namespace coaster
