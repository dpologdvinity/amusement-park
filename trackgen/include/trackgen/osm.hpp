/**
 * @file osm.hpp
 * @brief Load the ride's plan-view centreline from the OpenStreetMap GeoJSON export.
 *
 * `docs/research/osm-track.geojson` holds the individual OSM ways plus one LineString feature
 * that concatenates them into a closed loop in the direction of travel; that feature is the one
 * carrying a `node_ids` property. Its first coordinate is the lift crest.
 */
#pragma once

#include <string_view>
#include <vector>

namespace coaster::trackgen {

/// A point in the local plan frame: metres east (`x`) and north (`y`) of the lift crest.
struct PlanPoint {
    double x = 0.0;
    double y = 0.0;
};

/// Mean Earth radius (IUGG, metres) used by the equirectangular projection.
inline constexpr double kEarthRadius = 6371008.8;

/// Parse @p geojson and return the closed ride loop in local metres.
///
/// Uses the LineString feature that has a `node_ids` property, drops consecutive repeated
/// points and a duplicated closing point, so the loop is implicitly closed (last point connects
/// back to the first). Coordinates are projected equirectangularly about the first coordinate (the
/// lift crest), which maps to (0, 0): `x = R·Δλ·cos φ0`, `y = R·Δφ` with `R = kEarthRadius`. Over
/// the ride's ~300 m footprint the projection error is far below the OSM mapping error.
/// @throws std::runtime_error if the JSON is malformed, no such feature exists, or it has fewer
///         than 3 distinct finite points.
std::vector<PlanPoint> load_osm_plan(std::string_view geojson);

} // namespace coaster::trackgen
