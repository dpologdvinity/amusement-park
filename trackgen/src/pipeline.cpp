/**
 * @file pipeline.cpp
 * @brief Implementation of `build_track_from_text`; see pipeline.hpp.
 */
#include "trackgen/pipeline.hpp"

#include <utility>

#include "trackgen/bake.hpp"
#include "trackgen/osm.hpp"
#include "trackgen/plan.hpp"

namespace coaster::trackgen {

BuiltTrack build_track_from_text(const TrackSources &sources, const BankingOptions &opts) {
    const PlanCurve plan = fit_plan(load_osm_plan(sources.osm_geojson), PlanFitOptions{});
    Profile profile = load_profile(sources.profile_json, plan.length());
    BankingResult banking = solve_banking(plan, profile, opts);
    BakedTrack baked = bake_track(plan, profile, bank_function(banking));
    return BuiltTrack{std::move(baked), std::move(profile), std::move(banking)};
}

} // namespace coaster::trackgen
