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
constexpr double kSpacingTolerance = 1e-9;
constexpr std::size_t kMinSamples = 4;
} // namespace

Track::Track(std::vector<TrackSample> samples, double length)
    : samples_(std::move(samples)), length_(length) {
    if (samples_.size() < kMinSamples) {
        throw std::invalid_argument("Track: need at least 4 samples");
    }
    if (samples_.front().s != 0.0) {
        throw std::invalid_argument("Track: samples[0].s must be 0");
    }
    spacing_ = samples_[1].s - samples_[0].s;
    if (!(spacing_ > 0.0)) {
        throw std::invalid_argument("Track: sample spacing must be positive");
    }
    for (std::size_t i = 1; i < samples_.size(); ++i) {
        if (std::abs((samples_[i].s - samples_[i - 1].s) - spacing_) > kSpacingTolerance) {
            throw std::invalid_argument("Track: sample spacing is not uniform");
        }
    }
    if (!(std::abs((static_cast<double>(samples_.size()) * spacing_) - length_) <=
          kSpacingTolerance)) {
        throw std::invalid_argument("Track: length must equal sample count * spacing");
    }
}

double Track::wrap(double arc) const {
    double out = arc - (length_ * std::floor(arc / length_));
    // Rounding can land exactly on length_ (e.g. tiny negative arc); fold it back to 0.
    if (out >= length_ || out < 0.0) {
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
