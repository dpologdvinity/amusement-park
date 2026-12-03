/**
 * @file rider.cpp
 * @brief Rider g-force computation; see rider.hpp for the conventions.
 */
#include "coaster/rider.hpp"

#include "coaster/vec3.hpp"

namespace coaster {

RiderG rider_g(const TrackPoint &point, double speed, double accel, double gravity) {
    const Vec3 force =
        (point.d2 * (speed * speed) + point.d1 * accel + Vec3{.x = 0.0, .y = 0.0, .z = gravity}) /
        gravity;
    const Vec3 tangent = normalized(point.d1);
    const Vec3 left = cross(point.up, tangent);
    return {
        .vertical = dot(force, point.up),
        .lateral = dot(force, left),
        .longitudinal = dot(force, tangent),
    };
}

} // namespace coaster
