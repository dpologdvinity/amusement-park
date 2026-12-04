/**
 * @file stall.hpp
 * @brief The stall rule shared by every full-lap simulation (the calibrate ride and the banking
 *        solver's lap): a train that can't clear a hill stops, rolls back and oscillates in the
 *        valley, so without this rule its run would only end at a time cap.
 *
 * Outside the zones that move or hold the train on purpose (Chain, TireDrive, Station), a healthy
 * ride always moves forward, so `v ≤ 0` held for more than StallDetector::kStallSeconds there
 * means the train has stalled.
 */
#pragma once

#include <cstdint>

#include "coaster/sim.hpp"

namespace coaster {

/// Watches a Simulator step by step for a stall (see the file comment).
class StallDetector {
  public:
    /// Seconds of `v ≤ 0` with no driving zone acting that count as a stall.
    static constexpr double kStallSeconds = 0.5;

    /// Record the state of @p sim after one step.
    /// @return true once `v ≤ 0` has held for more than kStallSeconds of consecutive steps with
    ///         no Chain, TireDrive or Station zone acting (and on every later step until it
    ///         moves forward or a driving zone acts again).
    [[nodiscard]] bool record(const Simulator &sim);

  private:
    std::int64_t backward_steps_ = 0; ///< Consecutive steps that met the stall condition.
};

} // namespace coaster
