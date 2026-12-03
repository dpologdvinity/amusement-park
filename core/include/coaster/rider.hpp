/**
 * @file rider.hpp
 * @brief Rider g-forces: the force the seat applies to the rider, resolved along the rider's
 *        vertical, lateral and longitudinal axes and expressed in multiples of g.
 *
 * The rider's acceleration along the heartline at arc-length speed `v` and tangential
 * acceleration `a` is `p'' v² + p' a`. The seat must also cancel gravity, so the specific force
 * is `f = (p'' v² + p' a + (0, 0, g)) / g`. It is resolved on the track frame
 *
 *     t    = p' / |p'|        (direction of travel)
 *     up   = rider "up"       (out of the seat, towards the rider's head)
 *     left = up × t           (the rider's left when facing along t)
 *
 * Sign conventions (all are the force the seat exerts on the rider):
 *  - `vertical`:     +1 at rest on level track; 0 in free fall; negative when the rider is
 *                    lifted out of the seat (airtime).
 *  - `lateral`:      positive when the seat pushes the rider left, i.e. the rider feels thrown
 *                    right (a left turn on flat track gives positive lateral).
 *  - `longitudinal`: positive when the seat pushes the rider forward, i.e. the rider is pressed
 *                    back into the seat while accelerating.
 */
#pragma once

#include "coaster/track.hpp"

namespace coaster {

/// Seat force on the rider in g along the rider's axes; see the file comment for the signs.
struct RiderG {
    double vertical;
    double lateral;
    double longitudinal;
};

/// Rider g-forces at track point @p point for arc-length speed @p speed (m/s), tangential
/// acceleration @p accel (m/s²) and gravity @p gravity (m/s², positive, acting along −z).
/// @throws std::invalid_argument if @p gravity isn't finite and positive, or @p speed or @p accel
///         isn't finite.
/// @throws std::domain_error if `point.d1` has zero length.
/// @throws std::overflow_error if the g-forces aren't finite (e.g. `speed²` overflows).
[[nodiscard]] RiderG rider_g(const TrackPoint &point, double speed, double accel, double gravity);

} // namespace coaster
