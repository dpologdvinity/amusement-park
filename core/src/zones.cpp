/**
 * @file zones.cpp
 * @brief Range and finiteness checks for zones and markers. Zones come from untrusted baked
 *        files and feed the force clamps in the simulator, so bad values are rejected early.
 */
#include "coaster/zones.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace coaster {

namespace {

bool non_negative(double val) { return std::isfinite(val) && val >= 0.0; }

bool within(double val, double length) { return std::isfinite(val) && val >= 0.0 && val <= length; }

[[noreturn]] void reject(const std::string &what) {
    throw std::invalid_argument("invalid zone: " + what);
}

} // namespace

void validate_zone(const Zone &zone, double track_length) {
    // Kind is a baked-format byte; reject values the format can't round-trip.
    if (zone.kind < ZoneKind::TireDrive || zone.kind > ZoneKind::Station) {
        reject("kind must be TireDrive, Chain, Brake or Station");
    }
    if (!within(zone.s_begin, track_length) || !within(zone.s_end, track_length)) {
        reject("s_begin and s_end must be finite and inside [0, track length]");
    }
    if (!std::isfinite(zone.target_speed)) {
        reject("target_speed must be finite");
    }
    // Only a tire drive is signed: a negative target would make a brake force jump at v = 0, let
    // a chain roll the train back, and make a station drive it backward.
    if (zone.kind != ZoneKind::TireDrive && zone.target_speed < 0.0) {
        reject("target_speed must be non-negative for brake, chain and station zones");
    }
    if (!non_negative(zone.max_force)) {
        reject("max_force must be finite and non-negative");
    }
    if (!non_negative(zone.gain) || zone.gain > kMaxZoneGain) {
        reject("gain must be finite, non-negative and at most " +
               std::to_string(static_cast<int>(kMaxZoneGain)) + " 1/s");
    }
}

void validate_marker(const Marker &marker, double track_length) {
    if (!std::isfinite(marker.s) || marker.s < 0.0 || marker.s >= track_length) {
        throw std::invalid_argument("invalid marker '" + marker.name +
                                    "': s must be finite and inside [0, track length)");
    }
}

} // namespace coaster
