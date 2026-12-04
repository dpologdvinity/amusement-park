/**
 * @file pipeline.hpp
 * @brief The whole track-build chain on in-memory text: OSM GeoJSON + profile JSON in, baked
 *        track out. Shared by the `trackbuild` CLI and the calibration tool; it does no file I/O.
 *
 * Chain: `validate_profile` (the profile's shape, so a malformed one fails before the slow fit)
 * -> `load_plan_overrides` -> `load_osm_plan` -> `fit_plan` -> `load_profile` -> `solve_banking`
 * -> `bake_track` with the solved bank.
 */
#pragma once

#include <string_view>

#include "coaster/baked.hpp"
#include "trackgen/banking.hpp"
#include "trackgen/plan.hpp"
#include "trackgen/profile.hpp"

namespace coaster::trackgen {

/// The two input texts, bundled so they can't be passed in the wrong order.
struct TrackSources {
    std::string_view osm_geojson;  ///< OSM export (`docs/research/osm-track.geojson` contents).
    std::string_view profile_json; ///< Ride profile (`data/ride-of-steel/profile.json` contents).
};

/// Everything the pipeline produced; the plan, profile and banking are kept for reports and
/// tests (re-baking with another bank needs the plan, and refitting it takes seconds).
struct BuiltTrack {
    coaster::BakedTrack baked;
    PlanCurve plan;
    Profile profile;
    BankingResult banking;
};

/// Build the track from the texts in @p sources.
/// @throws std::runtime_error on malformed input or a failed fit/bake/solve; other standard
///         exceptions (e.g. std::invalid_argument) from the stages propagate unchanged.
BuiltTrack build_track_from_text(const TrackSources &sources, const BankingOptions &opts = {});

} // namespace coaster::trackgen
