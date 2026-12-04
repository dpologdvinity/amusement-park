/**
 * @file fixtures.cpp
 * @brief Repository file loading and the cached Ride of Steel plan fit for trackgen tests.
 */
#include "fixtures.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include "trackgen/profile.hpp"

namespace coaster::test {

std::string read_repo_file(const std::string &relative_path) {
    const std::string path = std::string(REPO_ROOT) + "/" + relative_path;
    const std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot read " + path);
    }
    std::ostringstream text;
    text << file.rdbuf();
    return text.str();
}

const std::vector<trackgen::PlanPoint> &ride_osm() {
    static const std::vector<trackgen::PlanPoint> osm =
        trackgen::load_osm_plan(read_repo_file("docs/research/osm-track.geojson"));
    return osm;
}

const std::vector<trackgen::PlanOverride> &ride_plan_overrides() {
    static const std::vector<trackgen::PlanOverride> overrides =
        trackgen::load_plan_overrides(read_repo_file("data/ride-of-steel/profile.json"));
    return overrides;
}

bool in_plan_override(double osm_s) {
    const auto &overrides = ride_plan_overrides();
    return std::any_of(overrides.begin(), overrides.end(), [osm_s](const auto &over) {
        return osm_s >= over.osm_s_begin && osm_s <= over.osm_s_end;
    });
}

const trackgen::PlanCurve &ride_plan() {
    static const trackgen::PlanCurve plan =
        trackgen::fit_plan(trackgen::apply_plan_overrides(ride_osm(), ride_plan_overrides()), {});
    return plan;
}

std::vector<double> osm_arc_lengths() {
    const auto &osm = ride_osm();
    std::vector<double> out(osm.size(), 0.0);
    for (std::size_t i = 1; i < osm.size(); ++i) {
        out[i] = out[i - 1] + std::hypot(osm[i].x - osm[i - 1].x, osm[i].y - osm[i - 1].y);
    }
    return out;
}

} // namespace coaster::test
