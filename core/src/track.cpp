/**
 * @file track.cpp
 * @brief Track construction checks, arc-length wrapping, and Hermite evaluation.
 */
#include "coaster/track.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>

#include "coaster/hermite.hpp"

namespace coaster {

namespace {
/// Tolerance on sample positions and loop closure, as a fraction of one sample spacing. It is
/// relative so it scales with the track (an absolute bound would accept 4 samples a picometre
/// apart on a wrong length), and far above double rounding in `k * spacing` (about 1e-16 per
/// unit) yet small enough that eval treats each sample as sitting exactly at `k * spacing`.
constexpr double kRelativeTolerance = 1e-6;
constexpr std::size_t kMinSamples = 4;

bool finite(const Vec3 &vec) {
    return std::isfinite(vec.x) && std::isfinite(vec.y) && std::isfinite(vec.z);
}

/// True when the arc length and every vector in @p smp are finite.
bool finite(const TrackSample &smp) {
    return std::isfinite(smp.s) && finite(smp.pos) && finite(smp.d1) && finite(smp.d2) &&
           finite(smp.up) && finite(smp.up_d1) && finite(smp.up_d2);
}
} // namespace

Track::Track(std::vector<TrackSample> samples, double length)
    : samples_(std::move(samples)), length_(length) {
    if (samples_.size() < kMinSamples) {
        throw std::invalid_argument("Track: need at least 4 samples");
    }
    // Reject NaN/inf up front: NaN compares false, so it would slip past the checks below.
    if (!std::isfinite(length_) ||
        !std::all_of(samples_.begin(), samples_.end(),
                     [](const TrackSample &smp) { return finite(smp); })) {
        throw std::invalid_argument("Track: length and every sample value must be finite");
    }
    if (samples_.front().s != 0.0) {
        throw std::invalid_argument("Track: samples[0].s must be 0");
    }
    spacing_ = samples_[1].s - samples_[0].s;
    if (!(spacing_ > 0.0)) {
        throw std::invalid_argument("Track: sample spacing must be positive");
    }
    const double tolerance = kRelativeTolerance * spacing_;
    // Check each sample against k * spacing directly: checking only successive differences would
    // let a small per-step error accumulate across thousands of samples.
    for (std::size_t i = 2; i < samples_.size(); ++i) {
        if (!(std::abs(samples_[i].s - (static_cast<double>(i) * spacing_)) <= tolerance)) {
            throw std::invalid_argument("Track: sample spacing is not uniform");
        }
    }
    if (!(std::abs((static_cast<double>(samples_.size()) * spacing_) - length_) <= tolerance)) {
        throw std::invalid_argument("Track: length must equal sample count * spacing");
    }
}

double Track::wrap(double arc) const {
    if (!std::isfinite(arc)) {
        throw std::invalid_argument("Track: arc length must be finite");
    }
    // fmod is exact for finite inputs; it keeps the sign of arc, so shift negatives up by L.
    double out = std::fmod(arc, length_);
    if (out < 0.0) {
        out += length_;
    }
    // The shift can round up to exactly L for a tiny negative arc; that point is s = 0.
    if (out >= length_) {
        out = 0.0;
    }
    return out;
}

TrackPoint Track::eval(double arc) const {
    const double wrapped = wrap(arc);
    const std::size_t count = samples_.size();
    const auto seg = std::min(static_cast<std::size_t>(wrapped / spacing_), count - 1);
    const double frac = (wrapped - (static_cast<double>(seg) * spacing_)) / spacing_;
    const TrackSample &low = samples_[seg];
    const TrackSample &high = samples_[(seg + 1) % count];
    const HermiteSpot spot{.length = spacing_, .frac = frac};

    const auto posn =
        hermite_eval<Vec3>({low.pos, low.d1, low.d2}, {high.pos, high.d1, high.d2}, spot);
    const auto upv =
        hermite_eval<Vec3>({low.up, low.up_d1, low.up_d2}, {high.up, high.up_d1, high.up_d2}, spot);
    return {.pos = posn.value,
            .d1 = posn.d1,
            .d2 = posn.d2,
            .up = upv.value,
            .up_d1 = upv.d1,
            .up_d2 = upv.d2};
}

} // namespace coaster
