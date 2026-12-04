/**
 * @file pipeline.cpp
 * @brief Implementation of `build_track_from_text`; see pipeline.hpp.
 */
#include "trackgen/pipeline.hpp"

#include <utility>
#include <vector>

#include "trackgen/bake.hpp"
#include "trackgen/osm.hpp"
#include "trackgen/plan.hpp"

namespace coaster::trackgen {

BuiltTrack build_track_from_text(const TrackSources &sources, const BankingOptions &opts) {
    // Reject a malformed profile before the plan fit, which takes seconds: everything but the
    // `sh` ranges can be checked without the plan length.
    validate_profile(sources.profile_json);
    // The plan overrides move the raw OSM points, so they are read before the fit; the rest of
    // the profile needs the fitted plan length.
    const std::vector<PlanOverride> overrides = load_plan_overrides(sources.profile_json);
    PlanCurve plan = fit_plan(apply_plan_overrides(load_osm_plan(sources.osm_geojson), overrides),
                              PlanFitOptions{});
    Profile profile = load_profile(sources.profile_json, plan.length());
    BankingResult banking = solve_banking(plan, profile, opts);
    BakedTrack baked = bake_track(plan, profile, bank_function(banking));
    return BuiltTrack{.baked = std::move(baked),
                      .plan = std::move(plan),
                      .profile = std::move(profile),
                      .banking = std::move(banking)};
}

} // namespace coaster::trackgen
