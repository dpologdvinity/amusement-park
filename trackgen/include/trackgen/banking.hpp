/**
 * @file banking.hpp
 * @brief Physics-derived track banking: roll every point of the track so that the rider feels
 *        no sideways force at the speed the simulated train actually reaches there.
 *
 * The solver alternates simulation and geometry until the bank stops changing:
 *  1. bake the track with the current bank (the first pass uses only the bank overrides);
 *  2. simulate one lap from the station and record the lead car's `v(s)` and `a(s)`;
 *  3. from the felt specific force `f = H''·v² + H'·a + (0, 0, g)` and the unbanked frame
 *     `(u0, l0 = T × u0)`, take the zero-lateral bank `φ* = atan2(f·l0, f·u0)`;
 *  4. fill the samples where an upright car would feel under 0.2 g into its seat (the felt
 *     force is weak or points out of the seat, so no bank cancels it) from their defined
 *     neighbours, unwrap, smooth, clamp the roll rate and apply the authored overrides.
 * See banking.cpp for each step in detail.
 *
 * Bank sign: a positive bank rolls `up` toward `T × u0`, the rider's right (the bake_track
 * convention). Profile bank overrides use the opposite, authored convention (positive = rolled
 * left) and are negated when composed into the bank.
 */
#pragma once

#include <cstddef>
#include <functional>
#include <vector>

#include "coaster/baked.hpp"
#include "coaster/train.hpp"
#include "trackgen/plan.hpp"
#include "trackgen/profile.hpp"

namespace coaster::trackgen {

/// Tuning for solve_banking().
struct BankingOptions {
    /// Standard deviation (m of `s`) of the Gaussian that smooths the solved bank; 0 disables it.
    /// The kernel reaches at most half the loop each side, so a σ far beyond the loop length
    /// smooths to the loop mean rather than failing.
    double smooth_sigma_m = 8.0;
    /// Largest roll rate of the solved bank (degrees per metre of `s`).
    double max_roll_rate_deg_per_m = 2.0;
    /// The iteration stops once no sample's bank changes by this much (degrees) in one pass.
    double tol_deg = 0.5;
    /// Simulate/re-bank passes allowed before giving up.
    int max_iters = 20;
    /// Where the train starts (`sh`) if the profile has no Station zone; with one, the train
    /// starts at the Station zone's midpoint instead.
    double start_sh = 1300.0;
};

/// The converged bank on a uniform grid `s_k = k·L/N` (spacing at most 1 m).
struct BankingResult {
    std::vector<double> s;        ///< Sample arc lengths, `s[0] = 0`.
    std::vector<double> bank_rad; ///< Bank at each sample (radians, bake_track convention).
    int iterations = 0;           ///< Simulate/re-bank passes run.
    double max_change_deg = 0.0;  ///< Largest bank change of the last pass (degrees).
    double length = 0.0;          ///< Track length `L` (m); the grid is periodic with it.
};

/// Speed and acceleration of the lead car on its first pass over each grid point.
struct LapRecord {
    std::vector<double> s;     ///< Grid arc lengths `k·L/N`.
    std::vector<double> v;     ///< m/s; a placeholder 0 where `reached` is false.
    std::vector<double> a;     ///< m/s²; a placeholder 0 where `reached` is false.
    std::vector<bool> reached; ///< Whether the lead car passed the point during the run.
};

/// Solve the zero-lateral bank of @p plan and @p profile (see the file comment).
/// @throws std::invalid_argument on bad @p options (non-finite values, a negative sigma, a
///         non-positive roll rate, tolerance or iteration count, or, without a Station zone, a
///         `start_sh` outside the plan).
/// @throws std::runtime_error if the bank has not converged after `max_iters` passes, a lap
///         simulation stalls (`STALL at s=…`, see record_first_pass) or runs past 600 simulated
///         seconds, the felt force points out of the seat
///         everywhere, or the solved bank winds a whole turn round the loop; also anything
///         bake_track and the Simulator throw.
BankingResult solve_banking(const PlanCurve &plan, const Profile &profile,
                            const BankingOptions &options);

/// The bank of @p result as a function of `s` for bake_track: a periodic C2 cubic spline through
/// the samples, so the bank and its first two derivatives are continuous across `s = 0 / L`.
/// @throws std::invalid_argument if @p result has fewer than 4 samples, mismatched vectors, a
///         non-uniform grid or a non-positive length.
std::function<double(double)> bank_function(const BankingResult &result);

/// Simulate @p train on @p baked from rest with its lead car at @p start_s, dispatched at once,
/// and record the lead car's speed and acceleration on its first pass over each of the
/// @p samples grid points `k·L/samples` (linear interpolation between integrator steps). The run
/// ends when every point has been passed or the train has stopped in a station after a lap;
/// points never reached are flagged in `reached` (solve_banking fills them from their
/// neighbours, like the negative-g stretches).
/// @throws std::invalid_argument if @p samples is below 4.
/// @throws std::runtime_error naming `STALL at s=…` if the train stalls by the calibrate rule
///         (StallDetector: `v ≤ 0` for over 0.5 s with no Chain, TireDrive or Station zone
///         acting, e.g. rolling back from a hill it can't clear), or if neither ending happens
///         within 600 simulated seconds; also anything the Simulator throws.
LapRecord record_first_pass(const BakedTrack &baked, std::size_t samples, const TrainParams &train,
                            double start_s);

} // namespace coaster::trackgen
