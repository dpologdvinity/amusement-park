/**
 * @file rider.cpp
 * @brief Rider g-force computation; see rider.hpp for the conventions.
 */
#include "coaster/rider.hpp"

#include <cmath>
#include <stdexcept>

#include "coaster/vec3.hpp"

namespace coaster {

RiderG rider_g(const TrackPoint &point, double speed, double accel, double gravity) {
    // g = 0 would divide by zero and give NaN, which silently passes every g-limit comparison.
    if (!std::isfinite(gravity) || gravity <= 0.0) {
        throw std::invalid_argument("rider_g: gravity must be finite and positive");
    }
    if (!std::isfinite(speed) || !std::isfinite(accel)) {
        throw std::invalid_argument("rider_g: speed and acceleration must be finite");
    }
    const Vec3 force =
        (point.d2 * (speed * speed) + point.d1 * accel + Vec3{.x = 0.0, .y = 0.0, .z = gravity}) /
        gravity;
    const Vec3 tangent = normalized(point.d1);
    const Vec3 left = cross(point.up, tangent);
    const RiderG result{
        .vertical = dot(force, point.up),
        .lateral = dot(force, left),
        .longitudinal = dot(force, tangent),
    };
    // Finite inputs can still overflow (speed² or accel/g), and 0·inf then turns into NaN.
    if (!std::isfinite(result.vertical) || !std::isfinite(result.lateral) ||
        !std::isfinite(result.longitudinal)) {
        throw std::overflow_error("rider_g: g-forces overflow for this speed and acceleration");
    }
    return result;
}

} // namespace coaster
