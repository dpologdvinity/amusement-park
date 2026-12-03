/**
 * @file implicit.hpp
 * @brief Fixed-point solve for the train acceleration when the generalized forces depend on it.
 *
 * The equation of motion is written as `a = map(a)`. The solve iterates from a seed (normally
 * the previous step's acceleration) until successive iterates differ by less than
 * `kImplicitTolerance`. If it hasn't converged after `kImplicitMaxIterations` passes, it throws
 * instead of returning an unconverged value (Review Focus 5). A non-finite iterate (NaN or ±∞,
 * for instance from degenerate geometry) throws at once with its own message, so it isn't
 * mistaken for slow convergence.
 */
#pragma once

#include <array>
#include <charconv>
#include <cmath>
#include <concepts>
#include <stdexcept>
#include <string>

namespace coaster {

/// Convergence threshold on |Δa| (m/s²).
inline constexpr double kImplicitTolerance = 1e-9;
/// Maximum number of map evaluations before giving up.
inline constexpr int kImplicitMaxIterations = 20;

/// Converged acceleration and the number of map evaluations it took.
struct ImplicitSolution {
    double accel;
    int iterations;
};

/// Where the solve starts: the seed acceleration and the lead-car arc length it belongs to.
struct ImplicitStart {
    double seed; ///< Initial guess, normally the previous acceleration (m/s²).
    double arc;  ///< Lead-car arc length (m), used only in the error message.
};

/// Arc length @p arc formatted for the error messages.
inline std::string implicit_arc_text(double arc) {
    std::array<char, 32> buf{};
    const auto res = std::to_chars(buf.data(), buf.data() + buf.size(), arc);
    return {buf.data(), res.ptr};
}

/// Throw the non-convergence error for lead-car arc length @p arc.
[[noreturn]] inline void throw_implicit_divergence(double arc) {
    throw std::runtime_error("implicit friction did not converge at s=" + implicit_arc_text(arc) +
                             " after " + std::to_string(kImplicitMaxIterations) + " iterations");
}

/// Throw the error for a NaN or infinite acceleration at lead-car arc length @p arc.
[[noreturn]] inline void throw_implicit_non_finite(double arc) {
    throw std::runtime_error("acceleration is not finite at s=" + implicit_arc_text(arc));
}

/// Solve `a = map(a)` by fixed-point iteration from `start.seed`.
/// @throws std::runtime_error if an iterate isn't finite, or it doesn't converge within
///         `kImplicitMaxIterations` passes.
template <std::invocable<double> Map>
[[nodiscard]] ImplicitSolution solve_implicit(const Map &map, ImplicitStart start) {
    double prev = start.seed;
    for (int iter = 1; iter <= kImplicitMaxIterations; ++iter) {
        const double next = map(prev);
        if (!std::isfinite(next)) {
            throw_implicit_non_finite(start.arc);
        }
        if (std::abs(next - prev) < kImplicitTolerance) {
            return {.accel = next, .iterations = iter};
        }
        prev = next;
    }
    throw_implicit_divergence(start.arc);
}

} // namespace coaster
