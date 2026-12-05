/**
 * @file scorecard.hpp
 * @brief Simulate a full ride of a baked track and score it against the spec's section 8
 *        success criteria.
 *
 * `run_ride` dispatches the train from the station, steps the 1 kHz simulator until it stops in
 * the station again (or stalls, times out or throws), and measures the quantities the criteria
 * need: chain time, top speed, rider g extremes, sustained lateral g, the largest g step between
 * consecutive steps, and when the lead car passes each marker. It also runs a separate
 * conservative lap (all dissipation off) for the energy drift. `score` turns a `RideRun` into
 * pass/fail checks:
 *
 *  - always hard (physics invariants, spec section 7): C1 energy drift, C7 vertical g peaks,
 *    C8 sustained lateral g, C9 geometry g step, C9-zones g step while a force zone acts (ruling
 *    FR-P5, same 0.5 g bound), C10 completion;
 *  - always soft (printed only): C7 airtime on the hill crests;
 *  - soft until better energy-loss data exists (reported, rulings T12-C2 and FR-C2wording): C2
 *    top speed, which a 62.5 m drop can't bring down to the published 73 mph with the sourced
 *    losses (rolling resistance and drag take ~2% of the drop energy, 73 mph implies ~13%);
 *  - hard only with `calibration_gates`: C3 chain time, C4 marker timeline,
 *    C5 track length. C6 (OSM deviation) is tested with the plan fit, not here.
 *
 * Rider g is measured at the lead car's heartline (Simulator::rider_g).
 */
#pragma once

#include <string>
#include <utility>
#include <vector>

#include "coaster/baked.hpp"
#include "coaster/train.hpp"

namespace coaster::calibrate {

/// Measurements of one simulated ride (see run_ride).
struct RideRun {
    bool completed = false; ///< Stopped in the station after a full lap.
    /// Why the ride did not complete: "STALL at s=…", "TIMEOUT" or "EXCEPTION: …"; empty if it did.
    std::string failure;
    double sim_seconds = 0.0;   ///< Simulated time when the ride ended (s).
    double chain_seconds = 0.0; ///< Time the lead car spends inside Chain zones (s).
    double max_speed = 0.0;     ///< Largest `ṡ` (m/s).
    double length = 0.0;        ///< Track length `L` (m).
    double max_vertical_g = 0.0;
    double min_vertical_g = 0.0;
    double max_sustained_lateral_g = 0.0; ///< Largest |lateral| after a 0.5 s moving average.
    /// Largest change of any g component between consecutive 1 ms steps, over the steps where no
    /// force zone acts and none started or stopped acting (the geometry's smoothness, C9).
    double max_g_step = 0.0;
    /// The same over the remaining steps, where a zone acts or engages (C9-zones; hard with the
    /// same bound, ruling FR-P5, but reported apart because zones are force elements, not
    /// geometry).
    double max_zone_g_step = 0.0;
    /// `|E_end − E_0| / E_0` of a separate lap with all dissipation off, started at the lift crest
    /// at 5 m/s and ended after one track length of travel; NaN if that run threw or hit the
    /// time cap first.
    double energy_drift_conservative = 0.0;
    /// Seconds from the lift crest to each marker the lead car reached, in the order reached.
    std::vector<std::pair<std::string, double>> marker_t_crest;
    /// Smallest vertical g within ±10 m of each `*_crest` marker except `lift_crest`.
    std::vector<std::pair<std::string, double>> crest_min_vertical_g;
};

/// One scored criterion. `hard` checks that fail make `calibrate` exit non-zero.
struct Check {
    std::string id;
    bool hard = false;
    bool pass = false;
    std::string detail;
};

/// Simulate a ride of @p baked with @p train: lead car at the midpoint of the first Station zone
/// (of its wrapped interval if it spans the seam), dispatched at once, stepped until
/// `stopped_in_station()`. A stall (`v ≤ 0` for more than 0.5 s with no Chain, TireDrive or Station
/// zone acting) or more than @p max_sim_seconds of simulated time ends the run with `completed =
/// false`; so does a Simulator exception.
/// @throws std::invalid_argument if @p baked has no Station zone or no `lift_crest` marker, or
///         @p max_sim_seconds isn't positive and finite; also anything the Simulator constructor
///         throws for bad @p train.
RideRun run_ride(const BakedTrack &baked, const TrainParams &train, double max_sim_seconds = 600.0);

/// Score @p run against the section 8 criteria; marker targets come from @p baked's markers.
/// With @p calibration_gates the calibration targets C3–C5 are hard, otherwise soft; C2 stays
/// soft until better energy-loss data exists.
std::vector<Check> score(const RideRun &run, const BakedTrack &baked, bool calibration_gates);

/// The scorecard as one JSON document (`calibrate --json`):
/// `{"checks": [{"id", "hard", "pass", "detail"}, ...], "max_speed_mps": <run.max_speed>}`.
/// The web build reads `max_speed_mps` to check the WASM ride against the native one.
[[nodiscard]] std::string scorecard_json(const std::vector<Check> &checks, const RideRun &run);

/// True if every hard check in @p checks passes.
[[nodiscard]] bool hard_checks_pass(const std::vector<Check> &checks);

} // namespace coaster::calibrate
