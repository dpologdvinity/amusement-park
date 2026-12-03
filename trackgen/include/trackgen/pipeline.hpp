/**
 * @file pipeline.hpp
 * @brief The whole track-build chain on in-memory text: OSM GeoJSON + profile JSON in, baked
 *        track out. Shared by the `trackbuild` CLI and the calibration tool; it does no file I/O.
 *
 * Chain: `load_osm_plan` -> `fit_plan` -> `load_profile` -> `solve_banking` -> `bake_track`
 * with the solved bank.
 */
#pragma once

#include <string_view>

#include "coaster/baked.hpp"
#include "trackgen/banking.hpp"
#include "trackgen/profile.hpp"

namespace coaster::trackgen {

/// Everything the pipeline produced; the profile and banking are kept for reports.
struct BuiltTrack {
    coaster::BakedTrack baked;
    Profile profile;
    BankingResult banking;
};

/// Build the track from @p geojson and @p profile_json text.
/// @throws std::runtime_error on malformed input or a failed fit/bake/solve; other standard
///         exceptions (e.g. std::invalid_argument) from the stages propagate unchanged.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): signature fixed by the pipeline contract.
BuiltTrack build_track_from_text(std::string_view geojson, std::string_view profile_json,
                                 const BankingOptions &opts = {});

} // namespace coaster::trackgen
