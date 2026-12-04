/**
 * @file stall.cpp
 * @brief Implementation of StallDetector; see stall.hpp.
 */
#include "coaster/stall.hpp"

#include <cstdint>

#include "coaster/zones.hpp"

namespace coaster {

namespace {

constexpr std::uint8_t kind_bit(ZoneKind kind) {
    return static_cast<std::uint8_t>(1U << static_cast<unsigned>(kind));
}

/// Zones that drive or hold the train, where standing still or rolling back is expected.
constexpr std::uint8_t kDrivingZones =
    kind_bit(ZoneKind::Chain) | kind_bit(ZoneKind::TireDrive) | kind_bit(ZoneKind::Station);

/// kStallSeconds in simulator steps (0.5 s × 1000 steps/s is exactly 500).
constexpr auto kStallSteps =
    static_cast<std::int64_t>(StallDetector::kStallSeconds * Simulator::kStepRate);
static_assert(static_cast<double>(kStallSteps) ==
                  StallDetector::kStallSeconds * Simulator::kStepRate,
              "the stall window must be a whole number of steps");

} // namespace

bool StallDetector::record(const Simulator &sim) {
    const bool stalling = sim.state().v <= 0.0 && (sim.active_zone_kinds() & kDrivingZones) == 0;
    backward_steps_ = stalling ? backward_steps_ + 1 : 0;
    return backward_steps_ > kStallSteps;
}

} // namespace coaster
