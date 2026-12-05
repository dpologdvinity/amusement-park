/**
 * @file sim.hpp
 * @brief 1-DOF Lagrangian train simulator (spec section 6.3): gravity, implicit rolling
 *        friction, aerodynamic drag and force zones (chain, tire drive, brake, station),
 *        integrated with fixed-step RK4 at 1 kHz, plus rider g-forces from the integrated state.
 *
 * The coupled train has one degree of freedom: the lead car's heartline arc length `s`. Car `i`
 * (0 = lead) sits at `wrap(s − i·car_pitch)`, with its centre of mass at `p_i = H + δ·up`. The
 * equation of motion is
 *
 *     M(s)·a + ½·M'(s)·v² = Q_grav + Q_fric(a) + Q_drag + Q_zones,
 *
 * with `M = Σ m|p_i'|²`. Friction depends on the wheel loads, so it's solved by fixed-point
 * iteration (see implicit.hpp). `Q_zones` sums the force-zone terms (zone_force in sim.cpp).
 */
#pragma once

#include <cstdint>
#include <vector>

#include "coaster/rider.hpp"
#include "coaster/track.hpp"
#include "coaster/train.hpp"
#include "coaster/vec3.hpp"
#include "coaster/zones.hpp"

namespace coaster {

/// Switches for the non-conservative forces; all off gives a conservative system.
struct Dissipation {
    bool friction = true;
    bool drag = true;
    bool zones = true;
};

/// Integrated train state. `s` is the lead car's arc length in [0, L); `lap` counts net forward
/// wraps past `s = 0`, so `lap·L + s` is the unwrapped position. `a` is the acceleration at the
/// current `(s, v)`.
struct TrainState {
    double s = 0;
    double v = 0;
    double a = 0;
    double t = 0;
    int lap = 0;
};

/// Pose of one car: heartline point and orthonormal frame (unit vectors).
struct CarPose {
    Vec3 pos;     ///< Heartline point (m).
    Vec3 tangent; ///< Direction of travel.
    Vec3 up;      ///< Rider up, perpendicular to `tangent`.
};

/// Deterministic fixed-step train simulator.
///
/// Lifetime: the simulator stores a reference to @p track, not a copy. The caller must keep the
/// Track alive, and at the same address, for as long as the Simulator is used.
class Simulator {
  public:
    static constexpr double kDt = 0.001;
    /// Steps per second, 1 / kDt.
    static constexpr double kStepRate = 1000.0;
    /// `stopped_in_station` needs |v| below this (m/s) for kStillTime seconds.
    static constexpr double kStillSpeed = 0.01;
    static constexpr double kStillTime = 1.0;

    /// Place the train at rest with its lead car at `wrap(start_s)`.
    /// @throws std::invalid_argument if @p start_s isn't finite, there are no cars,
    ///         `car_mass_empty` isn't finite and positive, `rider_mass` isn't finite and
    ///         non-negative, `riders_per_car` is negative, the train mass overflows, the pitch,
    ///         `mu_r`, `cda`, `air_density` or `gravity` is negative or non-finite, `com_offset`
    ///         isn't finite, the train is as long as the track, or a zone fails `validate_zone`.
    Simulator(const Track &track, TrainParams params, std::vector<Zone> zones, double start_s);

    /// Enable or disable friction, drag and zones; `a` is recomputed for the current state.
    void set_dissipation(Dissipation diss);
    /// Set the speed (m/s along +s); `a` is recomputed for the current state.
    /// @throws std::invalid_argument if @p speed isn't finite (the state is left unchanged).
    void set_velocity(double speed);
    /// Release the train from the station: the Station zone drives it out on its first pass and
    /// targets the dispatch position on return when the train fits on the platform. Records the
    /// dispatch point, from which the ride is measured (`stopped_in_station`); a repeated call
    /// changes nothing.
    void dispatch();
    [[nodiscard]] bool dispatched() const { return dispatched_; }
    /// True once the train has come back to a Station zone it left on the first pass (the lead
    /// car has travelled one full lap from the dispatch point, less the stretch of the zone
    /// behind that point), is inside that zone, and `|v| < 0.01` has held for at least 1.0 s.
    /// Independent of where `s = 0` lies, so a Station that spans the seam works. Before
    /// `dispatch()` the construction point serves as the dispatch point.
    [[nodiscard]] bool stopped_in_station() const;
    /// Bitmask `1 << kind` over the zones acting on the train now: Chain, TireDrive and Brake
    /// zones with any car inside, Station zones with the lead car inside. 0 if zones are disabled.
    [[nodiscard]] std::uint8_t active_zone_kinds() const;

    /// Advance one RK4 step of `kDt`.
    /// @throws std::runtime_error if the implicit friction solve fails to converge or yields a
    ///         non-finite acceleration, or the generalized mass isn't positive. The state is left
    ///         as it was before the call.
    void step();
    /// Advance @p count steps (none if count <= 0).
    void step_n(int count);

    [[nodiscard]] const TrainState &state() const { return state_; }
    /// ½·M(s)·v² + Σ m_i·g·z_i, with z_i the height of car i's centre of mass.
    [[nodiscard]] double mechanical_energy() const;
    /// Generalized mass M(s) = Σ m_i |p_i'(s)|².
    [[nodiscard]] double generalized_mass() const;
    /// Largest number of fixed-point passes among the solves of the most recent step (or of the
    /// last `set_velocity`/`set_dissipation` refresh).
    [[nodiscard]] int last_implicit_iterations() const { return last_iterations_; }
    [[nodiscard]] const TrainParams &params() const { return params_; }
    /// Pose of car @p car (0 = lead): `pos` is its heartline point on the track, `tangent` and
    /// `up` are orthonormal unit vectors (the track tangent, and the track up made exactly
    /// perpendicular to it).
    /// @throws std::out_of_range if @p car is outside `[0, params().cars)`.
    [[nodiscard]] CarPose car_pose(int car) const;
    /// Rider g-forces at the lead car's heartline for the current `(s, v, a)` (see rider.hpp).
    /// @throws std::invalid_argument if `params().gravity` is 0 (the constructor allows it).
    [[nodiscard]] RiderG rider_g() const;

  private:
    /// A point in phase space: lead-car arc length, speed, and the lap that `s` is measured from.
    struct Phase {
        double s;
        double v;
        int lap; ///< Lap count that applies at `s = 0`, before adding whole turns of `s` beyond L.
    };
    /// Centre-of-mass position and its first two arc-length derivatives for one car.
    struct CarPoint {
        Vec3 pos, d1, d2;
    };
    /// Generalized mass and potential energy Σ m·g·z of the current configuration.
    struct EnergyTerms {
        double gen_mass;
        double potential;
    };
    /// Per-car terms of the wheel-load force `F = force0 + mass_d1·a`, and its unit tangent.
    struct CarLoad {
        Vec3 force0;
        Vec3 mass_d1;
        Vec3 tangent;
    };

    /// Centre of mass of the car whose heartline point is at arc length @p arc (wrapped).
    [[nodiscard]] CarPoint car_point(double arc) const;
    /// Arc length of car @p index (0 = lead) when the lead car is at @p lead_arc (unwrapped).
    [[nodiscard]] double car_arc(int index, double lead_arc) const;
    /// Fraction of the zone's force that acts with the lead car at @p lead_arc (unwrapped): 1 or 0
    /// for Chain (any car inside) and Station (lead car inside), the share of cars inside for
    /// TireDrive and Brake.
    [[nodiscard]] double zone_weight(const Zone &zone, double lead_arc) const;
    /// Generalized force from all zones at @p phase. A Station drives while the first pass is
    /// still leaving the zone, measured by distance travelled from the dispatch point (RK4 stage
    /// arcs can lie beyond [0, L) before `lap` ticks, so `phase.lap·L + phase.s` is used).
    [[nodiscard]] double zone_force(const Phase &phase) const;
    /// Where a Station zone sits on the ride, as distances travelled from the dispatch point.
    struct StationPass {
        double exit;     ///< Travelled distance at which the first pass leaves the zone (m).
        double reentry;  ///< Travelled distance at which the train re-enters it after a lap (m).
        double boarding; ///< Travelled distance of the station tires' return target (m).
    };
    /// Make the lead car's current unwrapped position the dispatch point and recompute
    /// `station_pass_` for it.
    void mark_dispatch_point();
    /// Distance the lead car has travelled from the dispatch point at @p phase (unwrapped).
    [[nodiscard]] double travelled(const Phase &phase) const;
    /// Record whether the train is slower than kStillSpeed, and since which step.
    void note_speed();
    /// Solve for the acceleration at @p phase seeded with @p seed; updates last_iterations_.
    double accel_at(const Phase &phase, double seed);
    [[nodiscard]] EnergyTerms energy_terms() const;
    /// Recompute `state_.a` at the current state and reset the iteration count to that solve.
    void refresh_accel();

    const Track *track_; ///< Non-owning; see the class lifetime note.
    TrainParams params_;
    std::vector<Zone> zones_;
    Dissipation dissipation_;
    TrainState state_;
    bool dispatched_ = false;
    double dispatch_arc_ = 0.0;             ///< Unwrapped lead-car position at the dispatch point.
    std::vector<StationPass> station_pass_; ///< One per zone (unused for non-Station zones).
    std::int64_t steps_ = 0;                ///< Steps taken; t = steps_ / kStepRate exactly.
    int last_iterations_ = 0;
    std::int64_t still_since_ = -1; ///< Step at which |v| dropped below kStillSpeed; -1 if not.
    std::vector<CarLoad> loads_;    ///< Scratch for accel_at, sized to the car count.
};

} // namespace coaster
