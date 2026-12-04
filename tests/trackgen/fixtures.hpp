/**
 * @file fixtures.hpp
 * @brief Shared inputs for the trackgen tests: repository files and the fitted Ride of Steel
 *        plan, computed once per test process.
 */
#pragma once

#include <string>
#include <vector>

#include "trackgen/osm.hpp"
#include "trackgen/plan.hpp"

namespace coaster::test {

/// Contents of @p relative_path under the repository root (REPO_ROOT, set by CMake).
/// @throws std::runtime_error if the file can't be read.
std::string read_repo_file(const std::string &relative_path);

/// The OSM loop from `docs/research/osm-track.geojson`.
const std::vector<trackgen::PlanPoint> &ride_osm();

/// The repository profile's `plan_overrides` (calibrated deviations from OSM).
const std::vector<trackgen::PlanOverride> &ride_plan_overrides();
/// True if OSM arc length @p osm_s lies inside one of ride_plan_overrides()' ranges, where the
/// plan deliberately leaves the map (criterion 6 exempts those, spec section 7).
bool in_plan_override(double osm_s);
/// The plan curve the pipeline builds: ride_osm() moved by ride_plan_overrides(), fitted with
/// default options (cached after the first call).
const trackgen::PlanCurve &ride_plan();

/// Horizontal arc length of every ride_osm() point along the OSM polyline from the lift crest.
std::vector<double> osm_arc_lengths();

} // namespace coaster::test
