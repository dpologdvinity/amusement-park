/**
 * @file vec3.hpp
 * @brief Minimal 3D double-precision vector used throughout the physics core.
 *
 * Header-only and constexpr where possible. Units are the caller's concern
 * (the core uses metres, seconds, kg; x = east, y = north, z = up).
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace coaster {

/// 3D vector of doubles.
struct Vec3 {
    double x;
    double y;
    double z;

    constexpr Vec3 &operator+=(const Vec3 &rhs) {
        x += rhs.x;
        y += rhs.y;
        z += rhs.z;
        return *this;
    }
    constexpr Vec3 &operator-=(const Vec3 &rhs) {
        x -= rhs.x;
        y -= rhs.y;
        z -= rhs.z;
        return *this;
    }
};

constexpr Vec3 operator+(Vec3 lhs, const Vec3 &rhs) { return lhs += rhs; }
constexpr Vec3 operator-(Vec3 lhs, const Vec3 &rhs) { return lhs -= rhs; }
constexpr Vec3 operator-(const Vec3 &vec) { return {.x = -vec.x, .y = -vec.y, .z = -vec.z}; }
constexpr Vec3 operator*(const Vec3 &vec, double scale) {
    return {.x = vec.x * scale, .y = vec.y * scale, .z = vec.z * scale};
}
constexpr Vec3 operator*(double scale, const Vec3 &vec) { return vec * scale; }
constexpr Vec3 operator/(const Vec3 &vec, double scale) {
    return {.x = vec.x / scale, .y = vec.y / scale, .z = vec.z / scale};
}

/// Dot product.
constexpr double dot(const Vec3 &lhs, const Vec3 &rhs) {
    return (lhs.x * rhs.x) + (lhs.y * rhs.y) + (lhs.z * rhs.z);
}

/// Right-handed cross product lhs x rhs.
constexpr Vec3 cross(const Vec3 &lhs, const Vec3 &rhs) {
    return {
        .x = (lhs.y * rhs.z) - (lhs.z * rhs.y),
        .y = (lhs.z * rhs.x) - (lhs.x * rhs.z),
        .z = (lhs.x * rhs.y) - (lhs.y * rhs.x),
    };
}

/// Euclidean length.
inline double norm(const Vec3 &vec) { return std::sqrt(dot(vec, vec)); }

/// Unit vector in the direction of @p vec.
/// Components are first divided by the largest magnitude so squaring them can neither overflow
/// nor underflow, which keeps very large and very small vectors normalizable.
/// @throws std::domain_error if @p vec has a non-finite component or zero length.
inline Vec3 normalized(const Vec3 &vec) {
    if (!std::isfinite(vec.x) || !std::isfinite(vec.y) || !std::isfinite(vec.z)) {
        throw std::domain_error("normalized: non-finite vector");
    }
    const double big = std::max({std::abs(vec.x), std::abs(vec.y), std::abs(vec.z)});
    if (big == 0.0) {
        throw std::domain_error("normalized: zero-length vector");
    }
    const Vec3 scaled = vec / big;
    return scaled / norm(scaled);
}

} // namespace coaster
