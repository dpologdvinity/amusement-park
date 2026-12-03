/**
 * @file test_tracks.cpp
 * @brief Closed-form test tracks (straight, incline, flat/banked/tilted circles, parabola) with
 * exact derivatives.
 */
#include "support/test_tracks.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <vector>

namespace coaster::test {

namespace {

constexpr std::size_t kMinSamples = 4;
constexpr double kNewtonTolerance = 1e-14;
constexpr int kNewtonIterations = 50;

/// Arc length of y = -k x^2 from the apex (x = 0) to x >= 0.
double parabola_arc(double kay, double xpos) {
    const double root = std::sqrt(1.0 + (4.0 * kay * kay * xpos * xpos));
    return 0.5 * ((xpos * root) + (std::asinh(2.0 * kay * xpos) / (2.0 * kay)));
}

/// Inverse of parabola_arc via Newton's method (derivative of arc length is sqrt(1 + 4k^2x^2)).
double parabola_x_from_arc(double kay, double arc) {
    double xpos = arc;
    for (int i = 0; i < kNewtonIterations; ++i) {
        const double err = parabola_arc(kay, xpos) - arc;
        xpos -= err / std::sqrt(1.0 + (4.0 * kay * kay * xpos * xpos));
        if (std::abs(err) < kNewtonTolerance) {
            break;
        }
    }
    return xpos;
}

/// Exact point on a banked circle of radius @p radius at arc length @p arc.
TrackPoint banked_circle_at(double radius, double bank_rad, double arc) {
    const double sinb = std::sin(bank_rad);
    const double cosb = std::cos(bank_rad);
    const double phi = arc / radius;
    const double sinp = std::sin(phi);
    const double cosp = std::cos(phi);
    // up = cos(b) z + sin(b) n, with n = (-sin phi, cos phi, 0) pointing to the centre.
    return TrackPoint{
        .pos = {radius * sinp, radius * (1.0 - cosp), 0.0},
        .d1 = {cosp, sinp, 0.0},
        .d2 = {-sinp / radius, cosp / radius, 0.0},
        .up = {-sinb * sinp, sinb * cosp, cosb},
        .up_d1 = {-sinb * cosp / radius, -sinb * sinp / radius, 0.0},
        .up_d2 = {sinb * sinp / (radius * radius), -sinb * cosp / (radius * radius), 0.0},
    };
}

} // namespace

Track make_track(const PointFn &func, double length, double ds) {
    const auto count = std::max(kMinSamples, static_cast<std::size_t>(std::ceil(length / ds)));
    const double spacing = length / static_cast<double>(count);
    std::vector<TrackSample> samples;
    samples.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        const double arc = static_cast<double>(i) * spacing;
        const TrackPoint pnt = func(arc);
        samples.push_back({.s = arc,
                           .pos = pnt.pos,
                           .d1 = pnt.d1,
                           .d2 = pnt.d2,
                           .up = pnt.up,
                           .up_d1 = pnt.up_d1,
                           .up_d2 = pnt.up_d2});
    }
    return {std::move(samples), length};
}

PointFn straight_point() {
    return [](double arc) {
        return TrackPoint{.pos = {arc, 0, 0},
                          .d1 = {1, 0, 0},
                          .d2 = {0, 0, 0},
                          .up = {0, 0, 1},
                          .up_d1 = {0, 0, 0},
                          .up_d2 = {0, 0, 0}};
    };
}

PointFn incline_point(double angle_rad) {
    const double cosa = std::cos(angle_rad);
    const double sina = std::sin(angle_rad);
    return [=](double arc) {
        return TrackPoint{.pos = {arc * cosa, 0, arc * sina},
                          .d1 = {cosa, 0, sina},
                          .d2 = {0, 0, 0},
                          .up = {-sina, 0, cosa},
                          .up_d1 = {0, 0, 0},
                          .up_d2 = {0, 0, 0}};
    };
}

PointFn banked_circle_point(double radius, double bank_rad) {
    return [=](double arc) { return banked_circle_at(radius, bank_rad, arc); };
}

PointFn tilted_circle_point(double radius, double bank_rad, double tilt_rad) {
    const double cost = std::cos(tilt_rad);
    const double sint = std::sin(tilt_rad);
    // Rotation about +x: (x, y, z) -> (x, y cos t - z sin t, y sin t + z cos t).
    const auto rot = [=](const Vec3 &vec) {
        return Vec3{
            .x = vec.x, .y = (vec.y * cost) - (vec.z * sint), .z = (vec.y * sint) + (vec.z * cost)};
    };
    return [=](double arc) {
        const TrackPoint pnt = banked_circle_at(radius, bank_rad, arc);
        return TrackPoint{.pos = rot(pnt.pos),
                          .d1 = rot(pnt.d1),
                          .d2 = rot(pnt.d2),
                          .up = rot(pnt.up),
                          .up_d1 = rot(pnt.up_d1),
                          .up_d2 = rot(pnt.up_d2)};
    };
}

PointFn parabola_crest_point(double speed, double grav) {
    // A body leaving the apex horizontally at `speed` follows z = -k x^2 with k = g / (2 v^2).
    const double kay = grav / (2.0 * speed * speed);
    return [=](double arc) {
        const double sigma = arc - kParabolaApexS;
        const double xpos = std::copysign(parabola_x_from_arc(kay, std::abs(sigma)), sigma);
        const double w2 = 1.0 + (4.0 * kay * kay * xpos * xpos);
        const double wgt = std::sqrt(w2);
        const double w4 = w2 * w2;
        const double w7 = w4 * w2 * wgt;
        const Vec3 d1{.x = 1.0 / wgt, .y = 0.0, .z = -2.0 * kay * xpos / wgt};
        const Vec3 d2{.x = -4.0 * kay * kay * xpos / w4, .y = 0.0, .z = -2.0 * kay / w4};
        const Vec3 d3{.x = ((-4.0 * kay * kay) + (48.0 * std::pow(kay, 4) * xpos * xpos)) / w7,
                      .y = 0.0,
                      .z = 32.0 * std::pow(kay, 3) * xpos / w7};
        // "up" is the tangent rotated +90 degrees in the xz plane: (tx, tz) -> (-tz, tx).
        return TrackPoint{.pos = {xpos, 0.0, -kay * xpos * xpos},
                          .d1 = d1,
                          .d2 = d2,
                          .up = {-d1.z, 0.0, d1.x},
                          .up_d1 = {-d2.z, 0.0, d2.x},
                          .up_d2 = {-d3.z, 0.0, d3.x}};
    };
}

Track straight(double length) { return make_track(straight_point(), length, kTestSpacing); }

Track incline(double angle_rad, double length) {
    return make_track(incline_point(angle_rad), length, kTestSpacing);
}

Track banked_circle(double radius, double bank_rad) {
    return make_track(banked_circle_point(radius, bank_rad), 2.0 * std::numbers::pi * radius,
                      kTestSpacing);
}

Track flat_circle(double radius) { return banked_circle(radius, 0.0); }

Track tilted_circle(double radius, double bank_rad, double tilt_rad) {
    return make_track(tilted_circle_point(radius, bank_rad, tilt_rad),
                      2.0 * std::numbers::pi * radius, kTestSpacing);
}

Track parabola_crest(double speed, double grav) {
    return make_track(parabola_crest_point(speed, grav), kParabolaLength, kTestSpacing);
}

} // namespace coaster::test
