/**
 * @file osm.cpp
 * @brief GeoJSON parsing and equirectangular projection of the OSM ride loop.
 */
#include "trackgen/osm.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>

#include "nlohmann/json.hpp"

namespace coaster::trackgen {

namespace {

using nlohmann::json;

[[noreturn]] void reject(const std::string &what) {
    throw std::runtime_error("load_osm_plan: " + what);
}

double deg2rad(double deg) { return deg * std::numbers::pi / 180.0; }

/// The coordinate array of the LineString feature carrying `node_ids`.
const json &loop_coordinates(const json &doc) {
    if (!doc.is_object() || !doc.contains("features") || !doc["features"].is_array()) {
        reject("expected a FeatureCollection with a features array");
    }
    for (const json &feat : doc["features"]) {
        if (!feat.is_object() || !feat.contains("properties") || !feat.contains("geometry")) {
            continue;
        }
        const json &props = feat["properties"];
        const json &geom = feat["geometry"];
        if (props.is_object() && props.contains("node_ids") && geom.is_object() &&
            geom.contains("type") && geom["type"].is_string() &&
            geom["type"].get<std::string>() == "LineString" && geom.contains("coordinates") &&
            geom["coordinates"].is_array()) {
            return geom["coordinates"];
        }
    }
    reject("no LineString feature with a node_ids property");
}

} // namespace

std::vector<PlanPoint> load_osm_plan(std::string_view geojson) {
    json doc;
    try {
        doc = json::parse(geojson);
    } catch (const json::exception &err) { // syntax errors and out-of-range numbers
        reject(std::string("invalid JSON: ") + err.what());
    }
    const json &coords = loop_coordinates(doc);

    // Longitude/latitude pairs in degrees.
    std::vector<PlanPoint> lonlat;
    lonlat.reserve(coords.size());
    for (std::size_t i = 0; i < coords.size(); ++i) {
        const json &pair = coords[i];
        if (!pair.is_array() || pair.size() < 2 || !pair[0].is_number() || !pair[1].is_number()) {
            reject("coordinates[" + std::to_string(i) + "] is not a [lon, lat] number pair");
        }
        const PlanPoint deg{pair[0].get<double>(), pair[1].get<double>()};
        if (!std::isfinite(deg.x) || !std::isfinite(deg.y)) {
            reject("coordinates[" + std::to_string(i) + "] is not finite");
        }
        lonlat.push_back(deg);
    }
    // Drop consecutive repeats (keeping the first point, the lift crest), then a repeated
    // closing point: the loop is closed implicitly.
    const auto same = [](PlanPoint lhs, PlanPoint rhs) { return lhs.x == rhs.x && lhs.y == rhs.y; };
    lonlat.erase(std::unique(lonlat.begin(), lonlat.end(), same), lonlat.end());
    while (lonlat.size() > 1 && same(lonlat.front(), lonlat.back())) {
        lonlat.pop_back();
    }
    if (lonlat.size() < 3) {
        reject("the loop needs at least 3 distinct points");
    }

    // Equirectangular projection about the first point.
    const double lon0 = deg2rad(lonlat.front().x);
    const double lat0 = deg2rad(lonlat.front().y);
    const double cos_lat0 = std::cos(lat0);
    std::vector<PlanPoint> out;
    out.reserve(lonlat.size());
    for (const PlanPoint &deg : lonlat) {
        out.push_back({kEarthRadius * (deg2rad(deg.x) - lon0) * cos_lat0,
                       kEarthRadius * (deg2rad(deg.y) - lat0)});
    }
    return out;
}

} // namespace coaster::trackgen
