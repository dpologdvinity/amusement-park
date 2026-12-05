/**
 * @file track.hpp
 * @brief Sampled closed track: uniform samples of the heartline plus orientation, with
 *        quintic Hermite evaluation at any arc length.
 *
 * `s` is 3D arc length along the heartline from the lift crest, increasing in the direction of
 * travel; the loop is closed so `s` wraps modulo `length()`. Each sample stores position,
 * first and second derivative with respect to `s`, and the same for the rider "up" vector.
 */
#pragma once

#include <vector>

#include "coaster/vec3.hpp"

namespace coaster {

/// Height of the rider's chest (the heartline) above the rail plane, along the track `up`
/// (m). The rail-plane centre is `heartline - kHeartlineHeight * up`. Defined once here so no
/// consumer hard-codes it.
inline constexpr double kHeartlineHeight = 1.1;

/// One stored sample. `s` is its arc length; derivatives are with respect to `s`.
/// `Track` does not check that `d1` is unit length or that `up` is unit length and perpendicular
/// to `d1`; the bake step (`trackgen::bake_track`) enforces that orthonormality on every sample it
/// produces.
struct TrackSample {
    double s;
    Vec3 pos, d1, d2;
    Vec3 up, up_d1, up_d2;
};

/// Interpolated track state at some `s` (derivatives with respect to `s`).
/// Between samples the interpolated `d1` and `up` are only approximately unit length, and `up` is
/// only approximately perpendicular to `d1`: each component is interpolated independently, so
/// callers that need an orthonormal frame must re-normalize.
struct TrackPoint {
    Vec3 pos, d1, d2;
    Vec3 up, up_d1, up_d2;
};

/// Closed, uniformly sampled track.
class Track {
  public:
    /// @param samples Uniformly spaced samples with `samples[0].s == 0`; sample k sits at
    /// k*spacing.
    /// @param length Total loop length; must equal `samples.size() * spacing` (closed loop).
    /// @throws std::invalid_argument on fewer than 4 samples, any non-finite length or sample
    ///         value, `samples[0].s != 0`, a non-positive spacing, any sample whose `s` is more
    ///         than 1e-6 spacings from `k * spacing` (spacing is `samples[1].s`), or a length
    ///         more than 1e-6 spacings from `samples.size() * spacing`.
    Track(std::vector<TrackSample> samples, double length);

    [[nodiscard]] double length() const { return length_; }
    [[nodiscard]] double spacing() const { return spacing_; }
    [[nodiscard]] const std::vector<TrackSample> &samples() const { return samples_; }

    /// Map any finite `s` into [0, length) (exact remainder).
    /// @throws std::invalid_argument if @p arc is NaN or infinite.
    [[nodiscard]] double wrap(double arc) const;

    /// Quintic Hermite evaluation at `s` (wrapped first, so it throws like `wrap`). `d1` and `d2`
    /// are the derivatives of the interpolant, so they are consistent with `pos`.
    [[nodiscard]] TrackPoint eval(double arc) const;

  private:
    std::vector<TrackSample> samples_;
    double length_;
    double spacing_ = 0.0;
};

} // namespace coaster
