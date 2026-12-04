/**
 * @file scorecard.cpp
 * @brief Ride simulation and section 8 scoring for the `calibrate` tool (see scorecard.hpp).
 *
 * The ride loop steps the Simulator at 1 kHz and keeps a few running measurements:
 *
 *  - Stall detection. A train that can't clear a hill stops, rolls back and oscillates in
 *    the valley, never reaching the station, so the ride would only end at the time cap. Outside
 *    the zones that move or hold the train on purpose (Chain, TireDrive, Station), a healthy ride
 *    always moves forward, so `v ≤ 0` held for more than 0.5 s there means it has stalled.
 *  - Sustained lateral g. Spec criterion 8 limits *sustained* lateral g, not momentary spikes, so
 *    the lateral g is averaged over the last 0.5 s (a 500-sample ring buffer with a running sum)
 *    and the largest |average| is kept.
 *  - G-step gating. Criterion 9 is geometry smoothness. Force zones step their force when a car
 *    enters or leaves (TireDrive and Brake by the share of cars inside, Chain and Station on/off),
 *    which jumps the longitudinal g with no geometry change at all. So a step only counts toward
 *    `max_g_step` (C9) when no zone acted before or after it; every other step counts toward
 *    `max_zone_g_step` (C9-zones). Both gate with the same 0.5 g bound (ruling FR-P5); they are
 *    kept apart so a failure says whether the geometry or a force zone caused the jump.
 */
#include "calibrate/scorecard.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iterator>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "coaster/rider.hpp"
#include "coaster/sim.hpp"

namespace coaster::calibrate {
namespace {

/// Seconds of `v ≤ 0` outside the driving zones that count as a stall.
constexpr double kStallSeconds = 0.5;
/// Window of the lateral-g moving average (s).
constexpr double kLateralWindowSeconds = 0.5;
/// Half-width (m) of the stretch around a crest marker searched for its airtime.
constexpr double kCrestWindow = 10.0;
/// Start speed (m/s) of the conservative energy-drift lap.
constexpr double kDriftStartSpeed = 5.0;
/// Name of the reference marker for `t_crest`.
constexpr std::string_view kLiftCrest = "lift_crest";

// Bounds of the criteria (spec section 8).
constexpr double kMaxDrift = 1e-3;
constexpr double kMaxVerticalG = 4.5;
constexpr double kMinVerticalG = -1.0;
constexpr double kMaxLateralG = 0.3;
constexpr double kMaxGStep = 0.5;
constexpr double kAirtimeG = 0.3;
constexpr double kMph = 0.44704; ///< m/s per mph.
constexpr double kTargetMph = 73.0;
constexpr double kSpeedTolMph = 2.0;
constexpr double kTargetChain = 43.0;
constexpr double kChainTol = 2.0;
constexpr double kMarkerTol = 2.0;
constexpr double kTargetLength = 1640.0;
constexpr double kLengthTol = 50.0;

constexpr std::uint8_t kind_bit(ZoneKind kind) {
    return static_cast<std::uint8_t>(1U << static_cast<unsigned>(kind));
}

/// Zones that drive or hold the train, where standing still or rolling back is expected.
constexpr std::uint8_t kDrivingZones =
    kind_bit(ZoneKind::Chain) | kind_bit(ZoneKind::TireDrive) | kind_bit(ZoneKind::Station);

/// True if wrapped arc length @p arc lies in the zone (seam-spanning when `s_begin > s_end`), as
/// in the Simulator.
bool in_zone(const Zone &zone, double arc) {
    if (zone.s_begin <= zone.s_end) {
        return arc >= zone.s_begin && arc < zone.s_end;
    }
    return arc >= zone.s_begin || arc < zone.s_end;
}

/// @p value with @p digits decimals, for check details.
std::string fixed(double value, int digits) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(digits) << value;
    return out.str();
}

/// @p value in scientific notation with 2 decimals.
std::string sci(double value) {
    std::ostringstream out;
    out << std::scientific << std::setprecision(2) << value;
    return out.str();
}

/// Hill-crest markers (`*_crest`), which should give airtime; the lift crest is excluded.
bool is_crest(const std::string &name) { return name != kLiftCrest && name.ends_with("_crest"); }

/// Unwrapped position `lap·L + s` of @p state on a track of length @p length.
double unwrapped(const TrainState &state, double length) {
    return (static_cast<double>(state.lap) * length) + state.s;
}

/// A marker the lead car will pass, at its unwrapped position on the ride.
struct MarkerPass {
    std::string name;
    bool crest;                     ///< A hill crest (is_crest), so its airtime is recorded.
    double target_pos;              ///< Unwrapped position of the first pass.
    std::optional<double> time;     ///< Simulated time of the first pass.
    std::optional<double> min_vert; ///< Smallest vertical g within kCrestWindow (crests only).
};

/// Relative energy drift of one conservative lap (see RideRun) from @p lift; NaN if the
/// Simulator throws or @p max_sim_seconds runs out before the train has travelled a lap.
double conservative_drift(const BakedTrack &baked, const TrainParams &train, const Marker &lift,
                          double max_sim_seconds) {
    try {
        Simulator sim(baked.track, train, baked.zones, lift.s);
        sim.set_dissipation({.friction = false, .drag = false, .zones = false});
        sim.set_velocity(kDriftStartSpeed);
        const double energy0 = sim.mechanical_energy();
        const double length = baked.track.length();
        // Distance travelled, not net displacement, so a train that can't clear a hill and swings
        // back still ends after one track length of motion.
        double travelled = 0.0;
        while (travelled < length && sim.state().t < max_sim_seconds) {
            const double before = unwrapped(sim.state(), length);
            sim.step();
            travelled += std::abs(unwrapped(sim.state(), length) - before);
        }
        if (travelled < length) {
            return std::numeric_limits<double>::quiet_NaN(); // capped before a full lap
        }
        return std::abs(sim.mechanical_energy() - energy0) / std::abs(energy0);
    } catch (const std::exception &) {
        return std::numeric_limits<double>::quiet_NaN();
    }
}

void add(std::vector<Check> &out, std::string check_id, bool hard, bool pass, std::string detail) {
    out.push_back(
        Check{.id = std::move(check_id), .hard = hard, .pass = pass, .detail = std::move(detail)});
}

/// Running measurements of the ride loop (see the file comment), collected into a RideRun.
class RideMeter {
  public:
    /// Start measuring with the train at rest with its lead car at @p start.
    RideMeter(const BakedTrack &baked, double start, const Simulator &sim)
        : length_(baked.track.length()),
          window_(
              static_cast<std::size_t>(std::lround(kLateralWindowSeconds * Simulator::kStepRate))),
          lateral_ring_(window_, 0.0),
          stall_limit_(std::lround(kStallSeconds * Simulator::kStepRate)), prev_g_(sim.rider_g()),
          prev_mask_(sim.active_zone_kinds()) {
        std::ranges::copy_if(baked.zones, std::back_inserter(chains_),
                             [](const Zone &zone) { return zone.kind == ZoneKind::Chain; });
        run_.length = length_;
        run_.max_vertical_g = prev_g_.vertical;
        run_.min_vertical_g = prev_g_.vertical;
        // Markers at or after the start are first passed on lap 0, the others on lap 1.
        for (const Marker &marker : baked.markers) {
            passes_.push_back({.name = marker.name,
                               .crest = is_crest(marker.name),
                               .target_pos = marker.s + (marker.s >= start ? 0.0 : length_),
                               .time = std::nullopt,
                               .min_vert = std::nullopt});
        }
        std::ranges::sort(passes_, {}, &MarkerPass::target_pos);
    }

    /// Record the step from @p before to the simulator's current state.
    /// @return "STALL at s=…" once the train has stalled, otherwise nothing.
    std::optional<std::string> record(const TrainState &before, const Simulator &sim) {
        const TrainState &now = sim.state();
        const RiderG felt = sim.rider_g();
        const std::uint8_t mask = sim.active_zone_kinds();

        run_.max_speed = std::max(run_.max_speed, now.v);
        run_.max_vertical_g = std::max(run_.max_vertical_g, felt.vertical);
        run_.min_vertical_g = std::min(run_.min_vertical_g, felt.vertical);
        if (std::ranges::any_of(chains_, [&](const Zone &zone) { return in_zone(zone, now.s); })) {
            run_.chain_seconds += Simulator::kDt;
        }
        record_lateral(felt.lateral);
        record_g_step(felt, mask);
        record_markers(before, now, felt.vertical);

        // Stall: v ≤ 0 for more than kStallSeconds with no driving zone acting.
        backward_steps_ = (now.v <= 0.0 && (mask & kDrivingZones) == 0) ? backward_steps_ + 1 : 0;
        if (backward_steps_ > stall_limit_) {
            return "STALL at s=" + fixed(now.s, 1);
        }
        return std::nullopt;
    }

    /// The measurements so far, with marker times relative to the lift crest (once it has been
    /// passed) and the crest airtime.
    [[nodiscard]] RideRun finish() const {
        RideRun out = run_;
        const auto lift = std::ranges::find_if(
            passes_, [](const MarkerPass &pass) { return pass.name == kLiftCrest; });
        // NaN until the lift crest has been passed: no time can be relative to it before that.
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double lift_time = lift != passes_.end() ? lift->time.value_or(nan) : nan;
        for (const MarkerPass &pass : passes_) {
            if (!std::isnan(lift_time) && pass.time.has_value()) {
                out.marker_t_crest.emplace_back(pass.name, pass.time.value() - lift_time);
            }
            if (pass.min_vert.has_value()) {
                out.crest_min_vertical_g.emplace_back(pass.name, pass.min_vert.value());
            }
        }
        return out;
    }

  private:
    /// Moving average of the lateral g over the last `window_` steps, via a ring buffer.
    void record_lateral(double lateral) {
        const std::size_t slot = lateral_count_ % window_;
        lateral_sum_ += lateral - lateral_ring_[slot];
        lateral_ring_[slot] = lateral;
        ++lateral_count_;
        if (lateral_count_ >= window_) {
            const double mean = lateral_sum_ / static_cast<double>(window_);
            run_.max_sustained_lateral_g = std::max(run_.max_sustained_lateral_g, std::abs(mean));
        }
    }

    /// Largest component change since the previous step; geometry-only when no zone acted
    /// before or after the step.
    void record_g_step(const RiderG &felt, std::uint8_t mask) {
        const double step = std::max({std::abs(felt.vertical - prev_g_.vertical),
                                      std::abs(felt.lateral - prev_g_.lateral),
                                      std::abs(felt.longitudinal - prev_g_.longitudinal)});
        if (mask == 0 && prev_mask_ == 0) {
            run_.max_g_step = std::max(run_.max_g_step, step);
        } else {
            run_.max_zone_g_step = std::max(run_.max_zone_g_step, step);
        }
        prev_g_ = felt;
        prev_mask_ = mask;
    }

    /// First-pass times (interpolated within the step) and the airtime near crest markers.
    void record_markers(const TrainState &before, const TrainState &now, double vertical) {
        const double from = unwrapped(before, length_);
        const double upto = unwrapped(now, length_);
        for (MarkerPass &pass : passes_) {
            if (!pass.time && upto > from && pass.target_pos <= upto) {
                const double frac = std::clamp((pass.target_pos - from) / (upto - from), 0.0, 1.0);
                pass.time = before.t + (frac * (now.t - before.t));
            }
            if (pass.crest && std::abs(upto - pass.target_pos) <= kCrestWindow) {
                pass.min_vert = std::min(pass.min_vert.value_or(vertical), vertical);
            }
        }
    }

    double length_;
    std::vector<Zone> chains_;
    RideRun run_;
    std::vector<MarkerPass> passes_;
    std::size_t window_;
    std::vector<double> lateral_ring_;
    double lateral_sum_ = 0.0;
    std::size_t lateral_count_ = 0;
    long stall_limit_;
    long backward_steps_ = 0;
    RiderG prev_g_;
    std::uint8_t prev_mask_;
};

} // namespace

RideRun run_ride(const BakedTrack &baked, const TrainParams &train, double max_sim_seconds) {
    if (!std::isfinite(max_sim_seconds) || !(max_sim_seconds > 0.0)) {
        throw std::invalid_argument("run_ride: max_sim_seconds must be positive and finite");
    }
    const auto station = std::ranges::find_if(
        baked.zones, [](const Zone &zone) { return zone.kind == ZoneKind::Station; });
    if (station == baked.zones.end()) {
        throw std::invalid_argument("run_ride: the track has no Station zone");
    }
    const auto lift = std::ranges::find_if(
        baked.markers, [](const Marker &marker) { return marker.name == kLiftCrest; });
    if (lift == baked.markers.end()) {
        throw std::invalid_argument("run_ride: the track has no lift_crest marker");
    }

    // Midpoint of the station's interval; one that spans the seam (s_begin > s_end) covers
    // [s_begin, L) and [0, s_end), so its midpoint lies half its length past s_begin.
    const double length = baked.track.length();
    const double station_end = station->s_end + (station->s_begin > station->s_end ? length : 0.0);
    const double start = baked.track.wrap(0.5 * (station->s_begin + station_end));
    Simulator sim(baked.track, train, baked.zones, start);
    sim.dispatch();
    std::optional<RideMeter> meter;
    std::string failure;
    try {
        meter.emplace(baked, start, sim);
        while (!sim.stopped_in_station()) {
            if (sim.state().t >= max_sim_seconds) {
                failure = "TIMEOUT";
                break;
            }
            const TrainState before = sim.state();
            sim.step();
            if (auto stall = meter->record(before, sim)) {
                failure = std::move(*stall);
                break;
            }
        }
    } catch (const std::exception &err) {
        failure = std::string("EXCEPTION: ") + err.what();
    }

    RideRun run = meter ? meter->finish() : RideRun{};
    run.length = length;
    run.sim_seconds = sim.state().t;
    run.completed = failure.empty();
    run.failure = std::move(failure);
    run.energy_drift_conservative = conservative_drift(baked, train, *lift, max_sim_seconds);
    return run;
}

std::vector<Check> score(const RideRun &run, const BakedTrack &baked, bool calibration_gates) {
    std::vector<Check> out;
    // C1 (always hard). NaN (the conservative lap threw) fails.
    const double drift = run.energy_drift_conservative;
    add(out, "C1", true, drift < kMaxDrift,
        "conservative-lap energy drift " + sci(drift) + " (< 1e-3)");

    // C2: reported, not gated until better energy-loss data exists (rulings T12-C2 and
    // FR-C2wording). With the sourced rolling resistance and drag, only ~2% of the drop energy
    // is gone by the bottom, so the published 73 mph (a ~13% loss from the frictionless 78 mph)
    // is out of physical reach from a 62.5 m drop.
    const double lo_speed = (kTargetMph - kSpeedTolMph) * kMph;
    const double hi_speed = (kTargetMph + kSpeedTolMph) * kMph;
    add(out, "C2", false, run.max_speed >= lo_speed && run.max_speed <= hi_speed,
        "max speed " + fixed(run.max_speed / kMph, 1) +
            " mph (73 +/- 2; not gated until better energy-loss data exists: a 62.5 m drop "
            "loses ~2% to rolling resistance and drag, not the ~13% 73 mph implies)");

    // C3-C5: calibration targets, hard only with the gates on.
    const bool gate = calibration_gates;
    add(out, "C3", gate,
        run.chain_seconds >= kTargetChain - kChainTol &&
            run.chain_seconds <= kTargetChain + kChainTol,
        "lead car on the chain " + fixed(run.chain_seconds, 1) + " s (43 +/- 2)");
    for (const Marker &marker : baked.markers) {
        if (marker.name == kLiftCrest || std::isnan(marker.target_t_crest)) {
            continue;
        }
        const auto measured = std::ranges::find_if(
            run.marker_t_crest, [&](const auto &entry) { return entry.first == marker.name; });
        const std::string target = "target " + fixed(marker.target_t_crest, 1) + " +/- 2 s";
        if (measured == run.marker_t_crest.end()) {
            add(out, "C4-" + marker.name, gate, false, "not reached, " + target);
            continue;
        }
        const double t_crest = measured->second;
        add(out, "C4-" + marker.name, gate,
            t_crest >= marker.target_t_crest - kMarkerTol &&
                t_crest <= marker.target_t_crest + kMarkerTol,
            "t_crest " + fixed(t_crest, 2) + " s, " + target);
    }
    add(out, "C5", gate,
        run.length >= kTargetLength - kLengthTol && run.length <= kTargetLength + kLengthTol,
        "track length " + fixed(run.length, 1) + " m (1640 +/- 50)");

    // C7 (peaks hard, airtime soft).
    add(out, "C7-max", true, run.max_vertical_g <= kMaxVerticalG,
        "max vertical " + fixed(run.max_vertical_g, 3) + " g (<= 4.5)");
    add(out, "C7-min", true, run.min_vertical_g >= kMinVerticalG,
        "min vertical " + fixed(run.min_vertical_g, 3) + " g (>= -1.0)");
    bool airtime = true;
    std::string airtime_detail;
    for (const Marker &marker : baked.markers) {
        if (!is_crest(marker.name)) {
            continue;
        }
        const auto measured =
            std::ranges::find_if(run.crest_min_vertical_g,
                                 [&](const auto &entry) { return entry.first == marker.name; });
        const bool reached = measured != run.crest_min_vertical_g.end();
        airtime = airtime && reached && measured->second < kAirtimeG;
        airtime_detail += (airtime_detail.empty() ? "" : ", ") + marker.name + " " +
                          (reached ? fixed(measured->second, 2) + " g" : "not reached");
    }
    add(out, "C7-airtime", false, airtime,
        "min vertical near crests: " + (airtime_detail.empty() ? "none" : airtime_detail) +
            " (< 0.3)");

    // C8-C10 (always hard; C9-zones too, by ruling FR-P5).
    add(out, "C8", true, run.max_sustained_lateral_g <= kMaxLateralG,
        "max 0.5 s mean |lateral| " + fixed(run.max_sustained_lateral_g, 3) + " g (<= 0.3)");
    add(out, "C9", true, run.max_g_step <= kMaxGStep,
        "max g step, no zone acting " + fixed(run.max_g_step, 4) + " g (<= 0.5)");
    add(out, "C9-zones", true, run.max_zone_g_step <= kMaxGStep,
        "max g step, zone acting " + fixed(run.max_zone_g_step, 4) + " g (<= 0.5)");
    add(out, "C10", true, run.completed, run.completed ? "stopped in the station" : run.failure);
    return out;
}

bool hard_checks_pass(const std::vector<Check> &checks) {
    return std::ranges::all_of(checks, [](const Check &chk) { return !chk.hard || chk.pass; });
}

} // namespace coaster::calibrate
