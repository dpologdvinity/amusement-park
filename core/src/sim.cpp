/**
 * @file sim.cpp
 * @brief Equation of motion, implicit friction solve, RK4 step, and lap bookkeeping for
 *        coaster::Simulator (spec section 6.3).
 *
 * For each car i the centre of mass is p_i(s) = H(s_i) + δ·up(s_i), with s_i = s − i·pitch. Its
 * arc-length derivatives come straight from the Hermite track evaluation:
 *   p_i'  = H' + δ·up',   p_i'' = H'' + δ·up''.
 * The generalized quantities are
 *   M  = Σ m|p_i'|²,  M' = Σ 2m (p_i'·p_i''),  Q_grav = Σ m (0,0,−g)·p_i',
 *   N_i = |F_i − (F_i·t_i) t_i|,  F_i = m(p_i''v² + p_i'a + (0,0,g)),  t_i = p_i'/|p_i'|,
 *   Q_fric = −sign(v)·μ_r·Σ N_i,  Q_drag = −sign(v)·½ρ·C_dA·v².
 * The acceleration solves a = (Q_grav + Q_fric(a) + Q_drag + Q_zones − ½M'v²)/M.
 *
 * Q_fric follows the spec: rolling resistance μ_r·N per metre of heartline arc length. By
 * virtual work, the exact generalized force would weight each N_i by the wheel-contact speed
 * ratio (|R_i'| for the rail path R = H − h·up). That ratio differs from 1 by O(h·κ), a few
 * percent in tight valleys, and the calibrated μ_r absorbs it.
 */
#include "coaster/sim.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

#include "coaster/implicit.hpp"

namespace coaster {

namespace {

/// Slack (m) on the lap check of `stopped_in_station`, for rounding in the unwrapped position.
constexpr double kReentryTolerance = 1e-6;

/// Rate (1/s) at which the station tire speed setpoint tapers with distance to the boarding spot.
constexpr double kStationApproachRate = 1.0;

/// sign(x) with sign(0) = 0, so a train at rest feels no friction or drag.
double sign0(double val) {
    if (val > 0.0) {
        return 1.0;
    }
    if (val < 0.0) {
        return -1.0;
    }
    return 0.0;
}

/// True for finite values >= 0 (false for NaN and infinities).
bool non_negative(double val) { return std::isfinite(val) && val >= 0.0; }

/// True if the wrapped arc length @p arc lies in `[s_begin, s_end)`. A zone with
/// `s_begin > s_end` spans the seam: it covers `[s_begin, L)` and `[0, s_end)`.
bool in_zone(const Zone &zone, double arc) {
    if (zone.s_begin <= zone.s_end) {
        return arc >= zone.s_begin && arc < zone.s_end;
    }
    return arc >= zone.s_begin || arc < zone.s_end;
}

/// Bit for @p kind in the active-zone mask.
std::uint8_t kind_bit(ZoneKind kind) {
    return static_cast<std::uint8_t>(1U << static_cast<unsigned>(kind));
}

} // namespace

Simulator::Simulator(const Track &track, TrainParams params, std::vector<Zone> zones,
                     double start_s)
    : track_(&track), params_(params), zones_(std::move(zones)) {
    if (!std::isfinite(start_s)) {
        throw std::invalid_argument("Simulator: start_s must be finite");
    }
    if (params_.cars < 1) {
        throw std::invalid_argument("Simulator: need at least one car");
    }
    if (!std::isfinite(params_.car_mass_empty) || !(params_.car_mass_empty > 0.0)) {
        throw std::invalid_argument("Simulator: car_mass_empty must be finite and positive");
    }
    if (!non_negative(params_.rider_mass) || params_.riders_per_car < 0) {
        throw std::invalid_argument(
            "Simulator: rider_mass must be finite and non-negative, riders_per_car non-negative");
    }
    if (!std::isfinite(params_.total_mass())) {
        throw std::invalid_argument("Simulator: train mass overflows");
    }
    if (!non_negative(params_.car_pitch)) {
        throw std::invalid_argument("Simulator: car pitch must be non-negative");
    }
    if (!std::isfinite(params_.com_offset) || !non_negative(params_.mu_r) ||
        !non_negative(params_.cda) || !non_negative(params_.air_density) ||
        !non_negative(params_.gravity)) {
        throw std::invalid_argument(
            "Simulator: com_offset must be finite; mu_r, cda, air_density and gravity must be "
            "finite and non-negative");
    }
    if (static_cast<double>(params_.cars - 1) * params_.car_pitch >= track.length()) {
        throw std::invalid_argument("Simulator: train is as long as the track");
    }
    for (const Zone &zone : zones_) {
        validate_zone(zone, track.length());
    }
    loads_.resize(static_cast<std::size_t>(params_.cars));
    state_.s = track.wrap(start_s);
    mark_dispatch_point();
    refresh_accel();
    note_speed();
}

void Simulator::set_dissipation(Dissipation diss) {
    dissipation_ = diss;
    refresh_accel();
}

void Simulator::set_velocity(double speed) {
    if (!std::isfinite(speed)) {
        throw std::invalid_argument("Simulator: speed must be finite");
    }
    state_.v = speed;
    refresh_accel();
    note_speed();
}

void Simulator::dispatch() {
    if (dispatched_) {
        return;
    }
    dispatched_ = true;
    mark_dispatch_point();
}

double Simulator::travelled(const Phase &phase) const {
    return (static_cast<double>(phase.lap) * track_->length()) + phase.s - dispatch_arc_;
}

void Simulator::mark_dispatch_point() {
    const double length = track_->length();
    dispatch_arc_ = (static_cast<double>(state_.lap) * length) + state_.s;
    station_pass_.assign(zones_.size(), StationPass{.exit = 0.0, .reentry = 0.0, .boarding = 0.0});
    const double car_span = static_cast<double>(params_.cars - 1) * params_.car_pitch;
    for (std::size_t idx = 0; idx < zones_.size(); ++idx) {
        const Zone &zone = zones_[idx];
        if (zone.kind != ZoneKind::Station) {
            continue;
        }
        // Forward distance from the dispatch point to the zone's end, in (0, L]: the end of
        // the zone's first pass.
        const double to_end = track_->wrap(zone.s_end - state_.s);
        station_pass_[idx].exit = to_end > 0.0 ? to_end : length;
        // Distance at which the zone is next entered after a lap: from the dispatch point
        // back to the zone's start when it is inside the zone, or a lap plus the distance
        // forward to the zone's start when it is outside.
        const double back = track_->wrap(state_.s - zone.s_begin);
        const bool starts_inside = in_zone(zone, state_.s);
        station_pass_[idx].reentry =
            starts_inside ? length - back : length + track_->wrap(zone.s_begin - state_.s);
        // Return to the dispatch position when it puts the whole train on the platform.
        // Otherwise use the station entrance as the holding point.
        station_pass_[idx].boarding =
            starts_inside && back >= car_span ? length : station_pass_[idx].reentry;
    }
}

void Simulator::note_speed() {
    if (std::abs(state_.v) >= kStillSpeed) {
        still_since_ = -1;
    } else if (still_since_ < 0) {
        still_since_ = steps_;
    }
}

double Simulator::zone_weight(const Zone &zone, double lead_arc) const {
    if (zone.kind == ZoneKind::Station) {
        return in_zone(zone, track_->wrap(lead_arc)) ? 1.0 : 0.0;
    }
    int inside = 0;
    for (int i = 0; i < params_.cars; ++i) {
        if (in_zone(zone, track_->wrap(car_arc(i, lead_arc)))) {
            ++inside;
        }
    }
    if (zone.kind == ZoneKind::Chain) {
        return inside > 0 ? 1.0 : 0.0;
    }
    return static_cast<double>(inside) / static_cast<double>(params_.cars);
}

double Simulator::zone_force(const Phase &phase) const {
    const double total_mass = params_.total_mass();
    const double dist = travelled(phase);
    double force = 0.0;
    for (std::size_t idx = 0; idx < zones_.size(); ++idx) {
        const Zone &zone = zones_[idx];
        const double weight = zone_weight(zone, phase.s);
        if (weight == 0.0) {
            continue;
        }
        const double scale = zone.gain * total_mass;
        if (zone.kind == ZoneKind::Brake) {
            // Eddy-current style: opposes the motion in either direction, never pushes, and is
            // zero once |v| is at or below the target.
            const double drag =
                std::clamp(scale * (std::abs(phase.v) - zone.target_speed), 0.0, zone.max_force);
            force -= weight * sign0(phase.v) * drag;
            continue;
        }
        double target = zone.target_speed;
        double lower = -zone.max_force;
        double upper = zone.max_force;
        switch (zone.kind) {
        case ZoneKind::Chain:
            lower = 0.0; // Pushes only, which also stops rollback.
            break;
        case ZoneKind::Station: {
            const StationPass &pass = station_pass_[idx];
            if (!dispatched_) {
                target = 0.0;
            } else if (dist >= pass.exit) {
                target = 0.0;
                if (dist >= pass.reentry - kReentryTolerance) {
                    const double remaining = pass.boarding - dist;
                    target = std::clamp(kStationApproachRate * remaining, 0.0, zone.target_speed);
                }
            }
            break;
        }
        case ZoneKind::TireDrive:
        case ZoneKind::Brake: // Handled above.
            break;
        }
        force += weight * std::clamp(scale * (target - phase.v), lower, upper);
    }
    return force;
}

bool Simulator::stopped_in_station() const {
    if (still_since_ < 0) {
        return false;
    }
    if (static_cast<double>(steps_ - still_since_) < kStillTime * kStepRate) {
        return false;
    }
    const double dist = travelled({.s = state_.s, .v = state_.v, .lap = state_.lap});
    for (std::size_t idx = 0; idx < zones_.size(); ++idx) {
        const Zone &zone = zones_[idx];
        // The tolerance absorbs rounding in the unwrapped position, so a train that stops
        // exactly on the zone's entrance still counts as having re-entered it.
        if (zone.kind == ZoneKind::Station && in_zone(zone, state_.s) &&
            dist >= station_pass_[idx].reentry - kReentryTolerance) {
            return true;
        }
    }
    return false;
}

std::uint8_t Simulator::active_zone_kinds() const {
    std::uint8_t mask = 0;
    if (!dissipation_.zones) {
        return mask;
    }
    for (const Zone &zone : zones_) {
        if (zone_weight(zone, state_.s) > 0.0) {
            mask = static_cast<std::uint8_t>(mask | kind_bit(zone.kind));
        }
    }
    return mask;
}

double Simulator::car_arc(int index, double lead_arc) const {
    return lead_arc - (static_cast<double>(index) * params_.car_pitch);
}

Simulator::CarPoint Simulator::car_point(double arc) const {
    // Track::eval wraps, so trailing cars behind s = 0 evaluate at L + s - i*pitch.
    const TrackPoint pnt = track_->eval(arc);
    const double offset = params_.com_offset;
    return {.pos = pnt.pos + (offset * pnt.up),
            .d1 = pnt.d1 + (offset * pnt.up_d1),
            .d2 = pnt.d2 + (offset * pnt.up_d2)};
}

CarPose Simulator::car_pose(int car) const {
    if (car < 0 || car >= params_.cars) {
        throw std::out_of_range("Simulator::car_pose: car " + std::to_string(car) +
                                " is outside [0, " + std::to_string(params_.cars) + ")");
    }
    // The heartline point is the track point itself; `car_point` shifts it by `com_offset`.
    const TrackPoint pnt = track_->eval(car_arc(car, state_.s));
    // Interpolation leaves d1/up only approximately unit and perpendicular: re-orthonormalize.
    const Vec3 tangent = normalized(pnt.d1);
    const Vec3 rider_up = normalized(pnt.up - (dot(pnt.up, tangent) * tangent));
    return {.pos = pnt.pos, .tangent = tangent, .up = rider_up};
}

void Simulator::refresh_accel() {
    last_iterations_ = 0;
    state_.a = accel_at({.s = state_.s, .v = state_.v, .lap = state_.lap}, state_.a);
}

double Simulator::accel_at(const Phase &phase, double seed) {
    const double mass = params_.car_mass();
    const double grav = params_.gravity;
    const Vec3 lift{.x = 0.0, .y = 0.0, .z = grav}; // −(0,0,−g)
    const double speed_sq = phase.v * phase.v;

    double gen_mass = 0.0;
    double gen_mass_d1 = 0.0;
    double q_grav = 0.0;
    for (int i = 0; i < params_.cars; ++i) {
        const CarPoint car = car_point(car_arc(i, phase.s));
        gen_mass += mass * dot(car.d1, car.d1);
        gen_mass_d1 += 2.0 * mass * dot(car.d1, car.d2);
        q_grav -= mass * grav * car.d1.z;
        loads_[static_cast<std::size_t>(i)] = {.force0 = mass * ((car.d2 * speed_sq) + lift),
                                               .mass_d1 = mass * car.d1,
                                               .tangent = normalized(car.d1)};
    }
    if (!(gen_mass > 0.0)) {
        throw std::runtime_error("Simulator: generalized mass is not positive at s=" +
                                 std::to_string(phase.s));
    }

    const double dir = sign0(phase.v);
    const double q_drag =
        dissipation_.drag ? -dir * 0.5 * params_.air_density * params_.cda * speed_sq : 0.0;
    const double q_zones = dissipation_.zones ? zone_force(phase) : 0.0;
    const double q_fixed = q_grav + q_drag + q_zones - (0.5 * gen_mass_d1 * speed_sq);
    const bool friction = dissipation_.friction && dir != 0.0;

    const auto rhs = [&](double acc) {
        double q_fric = 0.0;
        if (friction) {
            double normal = 0.0;
            for (const CarLoad &load : loads_) {
                const Vec3 force = load.force0 + (load.mass_d1 * acc);
                normal += norm(force - (dot(force, load.tangent) * load.tangent));
            }
            q_fric = -dir * params_.mu_r * normal;
        }
        return (q_fixed + q_fric) / gen_mass;
    };
    const ImplicitSolution sol = solve_implicit(rhs, {.seed = seed, .arc = phase.s});
    last_iterations_ = std::max(last_iterations_, sol.iterations);
    return sol.accel;
}

void Simulator::step() {
    constexpr double kHalf = 0.5 * kDt;
    const double arc0 = state_.s;
    const int lap0 = state_.lap;
    const double vel0 = state_.v;
    const double seed = state_.a;
    last_iterations_ = 0;

    const double acc1 = accel_at({.s = arc0, .v = vel0, .lap = lap0}, seed);
    const double vel2 = vel0 + (kHalf * acc1);
    const double acc2 = accel_at({.s = arc0 + (kHalf * vel0), .v = vel2, .lap = lap0}, seed);
    const double vel3 = vel0 + (kHalf * acc2);
    const double acc3 = accel_at({.s = arc0 + (kHalf * vel2), .v = vel3, .lap = lap0}, seed);
    const double vel4 = vel0 + (kDt * acc3);
    const double acc4 = accel_at({.s = arc0 + (kDt * vel3), .v = vel4, .lap = lap0}, seed);

    const double arc1 = arc0 + ((kDt / 6.0) * (vel0 + (2.0 * vel2) + (2.0 * vel3) + vel4));
    const double vel1 = vel0 + ((kDt / 6.0) * (acc1 + (2.0 * acc2) + (2.0 * acc3) + acc4));

    // Wrap into [0, L) and count net forward wraps. floor() handles both directions; the
    // second check catches rounding that lands exactly on L.
    const double length = track_->length();
    const double turns = std::floor(arc1 / length);
    double wrapped = arc1 - (turns * length);
    int lap = state_.lap + static_cast<int>(turns);
    if (wrapped >= length) {
        wrapped -= length;
        ++lap;
    }
    wrapped = std::max(wrapped, 0.0);

    // The closing solve can throw, so run it before touching state_ (a failed step changes
    // nothing).
    const double acc_end = accel_at({.s = wrapped, .v = vel1, .lap = lap}, seed);
    state_.s = wrapped;
    state_.v = vel1;
    state_.a = acc_end;
    state_.lap = lap;
    ++steps_;
    // Divide by the rate instead of accumulating kDt, so t is the correctly rounded step time.
    state_.t = static_cast<double>(steps_) / kStepRate;
    note_speed();
}

void Simulator::step_n(int count) {
    for (int i = 0; i < count; ++i) {
        step();
    }
}

double Simulator::generalized_mass() const { return energy_terms().gen_mass; }

double Simulator::mechanical_energy() const {
    const EnergyTerms terms = energy_terms();
    return (0.5 * terms.gen_mass * state_.v * state_.v) + terms.potential;
}

RiderG Simulator::rider_g() const {
    return coaster::rider_g(track_->eval(state_.s), state_.v, state_.a, params_.gravity);
}

Simulator::EnergyTerms Simulator::energy_terms() const {
    EnergyTerms terms{.gen_mass = 0.0, .potential = 0.0};
    const double mass = params_.car_mass();
    for (int i = 0; i < params_.cars; ++i) {
        const CarPoint car = car_point(car_arc(i, state_.s));
        terms.gen_mass += mass * dot(car.d1, car.d1);
        terms.potential += mass * params_.gravity * car.pos.z;
    }
    return terms;
}

} // namespace coaster
