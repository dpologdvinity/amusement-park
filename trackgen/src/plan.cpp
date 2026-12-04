/**
 * @file plan.cpp
 * @brief Heading-spline plan curve, its least-squares fit to the OSM loop, and self-crossings.
 *
 * Representation. The heading is `θ(σ) = Σᵢ cᵢ·Bᵢ(σ/h) + 2π·W·σ/L` over the loop's arc length
 * `σ ∈ [0, L)`, with `Bᵢ` the periodic uniform cubic B-splines on `NK` spans of length
 * `h = L/NK` and `W` the loop's turning number. The position is
 * `P(σ) = P₀ + ∫₀^σ (cos θ, sin θ) dσ'`, evaluated span by span with 8-point Gauss–Legendre
 * quadrature (θ is a cubic per span, so this is accurate to rounding). Curvature is `θ'`: C1,
 * and quadratic on each span, so its extremes can be found exactly.
 *
 * Fit. The unknowns are `x = (c₀…c_{NK−1}, L, P₀)`. The fit works in the normalized parameter
 * `τ = σ/L ∈ [0, 1)`, so `θ(τ)` does not depend on `L` and `P(τ) = P₀ + L·∫₀^τ u(θ) dτ'` with
 * `u = (cos θ, sin θ)`. It minimizes
 *
 *     Σ_k w_k·(n_k·(P(τ_k) − d_k))²  +  λ·∫(dκ/dσ)² dσ  +  W_cap·Σ_j max(|κ_j| − κ_max, 0)²
 *
 * subject to the closure `F = P(1) − P₀ = 0`. Data points `d_k` are the OSM nodes plus points
 * along long straight OSM segments, each matched to its foot point `τ_k` on the current curve
 * (re-projected every iteration), so only the normal distance counts. Levenberg–Marquardt
 * solves the damped Gauss–Newton step with the linearized closure as an exact constraint
 * (Schur complement on a Cholesky factor). Jacobians are analytic:
 * `∂P(τ)/∂cᵢ = L·∫₀^τ Bᵢ·u⊥ dτ'`, `∂P/∂L = (P − P₀)/L`, `∂P/∂P₀ = I`, with `u⊥ = (−sin θ, cos θ)`.
 */
#include "trackgen/plan.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace coaster::trackgen {

namespace {

constexpr double kTwoPi = 2.0 * std::numbers::pi;

// --- Fit tuning ----------------------------------------------------------------------------
constexpr double kSpanLength = 4.0;       ///< Target knot spacing of the heading spline (m).
constexpr double kNodeWeight = 4.0;       ///< Weight of an OSM node's squared normal distance.
constexpr double kLineStep = 5.0;         ///< Spacing of extra data points along long segments.
constexpr double kLineWeight = 0.2;       ///< Weight per metre of those segment points.
constexpr double kSmoothing = 1e5;        ///< λ on ∫(dκ/dσ)² dσ (m³ per m² of residual).
constexpr double kCapWeight = 1e6;        ///< W_cap on the curvature-cap hinge.
constexpr double kCapMargin = 1.01;       ///< The cap is 1/(min_radius·margin) to land above min.
constexpr double kCapSampleStep = 0.25;   ///< Spacing of curvature-cap samples (m).
constexpr double kCappedFraction = 0.9;   ///< |κ| above this fraction of the cap counts as capped.
constexpr double kReliefWindow = 20.0;    ///< Down-weight data within this of a capped spot (m).
constexpr double kReliefFactor = 0.1;     ///< Weight multiplier for that relief.
constexpr double kCapNeighborhood = 40.0; ///< Deviation exemption around capped spots (m).
constexpr double kTightenFactor = 3.0;    ///< Weight multiplier for points beyond max_deviation.
constexpr int kMaxTighten = 8;            ///< Re-fits allowed to pull points within tolerance.
constexpr int kMaxIterations = 100;       ///< LM iterations per fit.
/// Relative merit gain counted as no progress. After the fast phase the merit only creeps
/// (about 1e-6 per step, sub-millimetre shape changes), so stopping there loses nothing.
constexpr double kStallGain = 1e-5;
/// LM damping floor. Sliding the parameter origin along the curve is a near-null direction of
/// the objective; without a floor the steps along it grow until the linearized closure breaks.
constexpr double kMinDamping = 1e-4;
constexpr double kMaxClosureGap = 1e-6; ///< Largest accepted closure gap after a fit (m).

// --- Small vector helpers ------------------------------------------------------------------

PlanPoint operator+(PlanPoint lhs, PlanPoint rhs) { return {lhs.x + rhs.x, lhs.y + rhs.y}; }
PlanPoint operator-(PlanPoint lhs, PlanPoint rhs) { return {lhs.x - rhs.x, lhs.y - rhs.y}; }
PlanPoint operator*(PlanPoint lhs, double scale) { return {lhs.x * scale, lhs.y * scale}; }
double dot(PlanPoint lhs, PlanPoint rhs) { return (lhs.x * rhs.x) + (lhs.y * rhs.y); }
double cross(PlanPoint lhs, PlanPoint rhs) { return (lhs.x * rhs.y) - (lhs.y * rhs.x); }
double norm(PlanPoint vec) { return std::hypot(vec.x, vec.y); }
PlanPoint unit(double ang) { return {std::cos(ang), std::sin(ang)}; }
PlanPoint left(double ang) { return {-std::sin(ang), std::cos(ang)}; }

/// @p val wrapped into [0, @p period).
double wrap(double val, double period) {
    double out = std::fmod(val, period);
    if (out < 0.0) {
        out += period;
    }
    return out >= period ? 0.0 : out;
}

// --- Gauss–Legendre and B-spline helpers ----------------------------------------------------

/// 8-point Gauss–Legendre rule on [0, 1].
struct GaussNode {
    double pos, wgt;
};
constexpr std::array<GaussNode, 8> kGauss{{
    {0.5 - (0.5 * 0.9602898564975363), 0.5 * 0.1012285362903763},
    {0.5 - (0.5 * 0.7966664774136267), 0.5 * 0.2223810344533745},
    {0.5 - (0.5 * 0.5255324099163290), 0.5 * 0.3137066458778873},
    {0.5 - (0.5 * 0.1834346424956498), 0.5 * 0.3626837833783620},
    {0.5 + (0.5 * 0.1834346424956498), 0.5 * 0.3626837833783620},
    {0.5 + (0.5 * 0.5255324099163290), 0.5 * 0.3137066458778873},
    {0.5 + (0.5 * 0.7966664774136267), 0.5 * 0.2223810344533745},
    {0.5 + (0.5 * 0.9602898564975363), 0.5 * 0.1012285362903763},
}};

/// Derivative order of a B-spline evaluation, with respect to the span fraction.
enum class Order : std::uint8_t { Value, First, Second };

using Quad = std::array<double, 4>;

/// Uniform cubic B-spline weights of the 4 coefficients active on a span, at fraction @p frac.
Quad basis(double frac, Order order) {
    const double one = 1.0 - frac;
    switch (order) {
    case Order::Value:
        return {one * one * one / 6.0,
                ((3.0 * frac * frac * frac) - (6.0 * frac * frac) + 4.0) / 6.0,
                ((-3.0 * frac * frac * frac) + (3.0 * frac * frac) + (3.0 * frac) + 1.0) / 6.0,
                frac * frac * frac / 6.0};
    case Order::First:
        return {-0.5 * one * one, ((1.5 * frac) - 2.0) * frac, (((-1.5 * frac) + 1.0) * frac) + 0.5,
                0.5 * frac * frac};
    case Order::Second:
        break;
    }
    return {one, (3.0 * frac) - 2.0, 1.0 - (3.0 * frac), frac};
}

/// Where a position falls on the periodic knot grid.
struct SpanSpot {
    std::size_t span;
    double frac;
};

/// Periodic uniform knot grid with @p count spans of unit length.
struct Spans {
    std::size_t count;

    /// Span and fraction of @p pos (in span units, wrapped into [0, count)).
    [[nodiscard]] SpanSpot locate(double pos) const {
        const double wrapped = wrap(pos, static_cast<double>(count));
        const auto span = std::min(static_cast<std::size_t>(wrapped), count - 1);
        return {span, std::clamp(wrapped - static_cast<double>(span), 0.0, 1.0)};
    }

    /// Coefficient indices active on @p span: span−1 … span+2 (mod count).
    [[nodiscard]] std::array<std::size_t, 4> active(std::size_t span) const {
        return {(span + count - 1) % count, span, (span + 1) % count, (span + 2) % count};
    }

    /// Σ coefficient·weight over the coefficients active on @p spot, for derivative @p order.
    [[nodiscard]] double eval(const std::vector<double> &coef, SpanSpot spot, Order order) const {
        const auto idx = active(spot.span);
        const Quad wgt = basis(spot.frac, order);
        double sum = 0.0;
        for (std::size_t slot = 0; slot < 4; ++slot) {
            sum += coef[idx.at(slot)] * wgt.at(slot);
        }
        return sum;
    }
};

/// Gram matrix ∫Bᵢ''·Bⱼ'' of the periodic cubic B-splines on unit knot spacing (dense, row
/// major). Exact: the integrand is quadratic on each span.
std::vector<double> curvature_gram(Spans grid) {
    const std::size_t count = grid.count;
    std::vector<double> gram(count * count, 0.0);
    for (std::size_t span = 0; span < count; ++span) {
        const auto idx = grid.active(span);
        for (const GaussNode &node : kGauss) {
            const Quad wgt = basis(node.pos, Order::Second);
            for (std::size_t row = 0; row < 4; ++row) {
                for (std::size_t col = 0; col < 4; ++col) {
                    gram[(idx.at(row) * count) + idx.at(col)] +=
                        node.wgt * wgt.at(row) * wgt.at(col);
                }
            }
        }
    }
    return gram;
}

// --- Dense symmetric solver ----------------------------------------------------------------

/// In-place Cholesky factorization of the dim×dim row-major SPD matrix @p mat (lower
/// triangle). Returns false if a pivot is not positive.
bool cholesky(std::vector<double> &mat, std::size_t dim) {
    for (std::size_t col = 0; col < dim; ++col) {
        double diag = mat[(col * dim) + col];
        for (std::size_t k = 0; k < col; ++k) {
            diag -= mat[(col * dim) + k] * mat[(col * dim) + k];
        }
        if (!(diag > 0.0)) {
            return false;
        }
        const double piv = std::sqrt(diag);
        mat[(col * dim) + col] = piv;
        for (std::size_t row = col + 1; row < dim; ++row) {
            double sum = mat[(row * dim) + col];
            for (std::size_t k = 0; k < col; ++k) {
                sum -= mat[(row * dim) + k] * mat[(col * dim) + k];
            }
            mat[(row * dim) + col] = sum / piv;
        }
    }
    return true;
}

/// Solve L·Lᵀ·x = rhs in place with the factor from cholesky().
void cholesky_solve(const std::vector<double> &fac, std::size_t dim, std::vector<double> &rhs) {
    for (std::size_t row = 0; row < dim; ++row) {
        double sum = rhs[row];
        for (std::size_t k = 0; k < row; ++k) {
            sum -= fac[(row * dim) + k] * rhs[k];
        }
        rhs[row] = sum / fac[(row * dim) + row];
    }
    for (std::size_t row = dim; row-- > 0;) {
        double sum = rhs[row];
        for (std::size_t k = row + 1; k < dim; ++k) {
            sum -= fac[(k * dim) + row] * rhs[k];
        }
        rhs[row] = sum / fac[(row * dim) + row];
    }
}

double dot_all(const std::vector<double> &lhs, const std::vector<double> &rhs) {
    double sum = 0.0;
    for (std::size_t i = 0; i < lhs.size(); ++i) {
        sum += lhs[i] * rhs[i];
    }
    return sum;
}

// --- Fit state -----------------------------------------------------------------------------

/// The heading-spline loop in the normalized parameter τ ∈ [0, 1) used during the fit.
struct Loop {
    std::vector<double> coef;
    int turns = 0;
    double len = 0.0;
    PlanPoint start;

    std::vector<PlanPoint> span_start; ///< P at every span start, NK + 1 entries.
    PlanPoint gap;                     ///< Closure residual F = P(1) − P₀.

    [[nodiscard]] Spans grid() const { return {coef.size()}; }
    [[nodiscard]] double span() const { return 1.0 / static_cast<double>(coef.size()); }
    [[nodiscard]] SpanSpot locate(double tau) const {
        return grid().locate(tau * static_cast<double>(coef.size()));
    }

    /// θ(τ), continuing past τ = 1 by 2π·turns.
    [[nodiscard]] double theta(double tau) const {
        return grid().eval(coef, locate(tau), Order::Value) + (kTwoPi * turns * tau);
    }

    /// dθ/dτ.
    [[nodiscard]] double theta_rate(double tau) const {
        const auto knots = static_cast<double>(coef.size());
        return (grid().eval(coef, locate(tau), Order::First) * knots) + (kTwoPi * turns);
    }

    /// Recompute span_start and gap after the parameters changed.
    void refresh() {
        span_start.assign(coef.size() + 1, start);
        for (std::size_t sp = 0; sp < coef.size(); ++sp) {
            PlanPoint sum{0.0, 0.0};
            for (const GaussNode &node : kGauss) {
                sum = sum + (unit(theta((static_cast<double>(sp) + node.pos) * span())) * node.wgt);
            }
            span_start[sp + 1] = span_start[sp] + (sum * (len * span()));
        }
        gap = span_start.back() - start;
    }

    /// P(τ) for τ ∈ [0, 1].
    [[nodiscard]] PlanPoint point(double tau) const {
        const SpanSpot spot = locate(tau);
        const double width = spot.frac * span();
        const double base = static_cast<double>(spot.span) * span();
        PlanPoint sum{0.0, 0.0};
        for (const GaussNode &node : kGauss) {
            sum = sum + (unit(theta(base + (node.pos * width))) * node.wgt);
        }
        return span_start[spot.span] + (sum * (len * width));
    }

    /// Curvature (1/m) at τ.
    [[nodiscard]] double curvature(double tau) const { return theta_rate(tau) / len; }

    /// Largest |κ| over the whole loop, exactly: κ is quadratic on each span, so its extremes
    /// are at the span ends or where the linear dκ/dτ vanishes.
    [[nodiscard]] double max_abs_curvature() const {
        double best = 0.0;
        const auto count = static_cast<double>(coef.size());
        for (std::size_t sp = 0; sp < coef.size(); ++sp) {
            const auto idx = grid().active(sp);
            const auto rate_at = [&](double frac) {
                double sum = 0.0;
                const Quad wgt = basis(frac, Order::Second);
                for (std::size_t slot = 0; slot < 4; ++slot) {
                    sum += coef[idx.at(slot)] * wgt.at(slot);
                }
                return sum;
            };
            const double rate0 = rate_at(0.0);
            const double rate1 = rate_at(1.0);
            const auto base = static_cast<double>(sp);
            best = std::max(best, std::abs(curvature(base / count)));
            best = std::max(best, std::abs(curvature((base + 1.0) / count)));
            if ((rate0 < 0.0) != (rate1 < 0.0)) {
                const double root = rate0 / (rate0 - rate1);
                best = std::max(best, std::abs(curvature((base + root) / count)));
            }
        }
        return best;
    }

    /// Foot point of @p target near @p tau (Newton on (P − d)·P' = 0).
    [[nodiscard]] double project(double tau, PlanPoint target) const {
        for (int iter = 0; iter < 8; ++iter) {
            const double ang = theta(tau);
            const PlanPoint off = point(tau) - target;
            const double grad = len * dot(off, unit(ang));
            const double hess = std::max(
                (len * len) + (len * theta_rate(tau) * dot(off, left(ang))), 0.2 * len * len);
            const double step = std::clamp(grad / hess, -2.0 * span(), 2.0 * span());
            tau = wrap(tau - step, 1.0);
            if (std::abs(step) * len < 1e-12) {
                break;
            }
        }
        return tau;
    }
};

/// A data point: target position, normalized foot parameter, and weight.
struct Datum {
    PlanPoint target;
    double tau = 0.0;
    double weight = 0.0;
};

/// Normal equations, gradient and closure Jacobian of one LM step.
struct Step {
    std::vector<double> normal;   ///< JᵀJ + penalty (dim × dim, row major).
    std::vector<double> gradient; ///< Jᵀr + penalty gradient.
    std::vector<double> close_x;  ///< ∂F_x/∂x.
    std::vector<double> close_y;  ///< ∂F_y/∂x.
};

/// One Levenberg–Marquardt problem: a loop, its data and its curvature cap.
class Fitter {
  public:
    Fitter(Loop loop, std::vector<Datum> data, double kappa_max)
        : loop_(std::move(loop)), data_(std::move(data)), kappa_max_(kappa_max),
          gram_(curvature_gram(loop_.grid())),
          cap_samples_(static_cast<std::size_t>(std::ceil(loop_.len / kCapSampleStep))) {
        loop_.refresh();
    }

    /// Run LM to convergence. @throws std::runtime_error if the closure doesn't converge.
    void solve() {
        double damping = 1e-3;
        double merit = evaluate(loop_, data_);
        int stalled = 0;
        for (int iter = 0; iter < kMaxIterations && stalled < 2; ++iter) {
            const Step step = linearize();
            bool accepted = false;
            for (int retry = 0; retry < 12 && !accepted; ++retry) {
                Loop trial = loop_;
                auto trial_data = data_;
                if (apply(trial, step, damping)) {
                    const double trial_merit = evaluate(trial, trial_data);
                    accepted = trial_merit <= merit * (1.0 + 1e-12);
                    if (accepted) {
                        stalled = merit - trial_merit <= kStallGain * merit ? stalled + 1 : 0;
                        merit = trial_merit;
                        loop_ = std::move(trial);
                        data_ = std::move(trial_data);
                    }
                }
                damping = accepted ? std::max(damping / 3.0, kMinDamping) : damping * 10.0;
            }
            if (!accepted) {
                break;
            }
        }
        close_gap();
        if (!(norm(loop_.gap) <= kMaxClosureGap)) {
            throw std::runtime_error("fit_plan: loop closure did not converge (gap " +
                                     std::to_string(norm(loop_.gap)) + " m)");
        }
    }

    [[nodiscard]] const Loop &loop() const { return loop_; }
    [[nodiscard]] std::vector<Datum> &data() { return data_; }

    /// τ of every cap sample where |κ| exceeds kCappedFraction of the cap.
    [[nodiscard]] std::vector<double> capped() const {
        std::vector<double> out;
        for (std::size_t i = 0; i < cap_samples_; ++i) {
            const double tau = cap_tau(i);
            if (std::abs(loop_.curvature(tau)) > kCappedFraction * kappa_max_) {
                out.push_back(tau);
            }
        }
        return out;
    }

  private:
    [[nodiscard]] double cap_tau(std::size_t sample) const {
        return static_cast<double>(sample) / static_cast<double>(cap_samples_);
    }
    [[nodiscard]] std::size_t knots() const { return loop_.coef.size(); }
    [[nodiscard]] std::size_t dim() const { return knots() + 3; }

    /// Remove the remaining closure gap with minimum-norm (in the damped normal metric)
    /// constraint-only Newton steps; LM stops on the objective, which barely sees a µm gap.
    void close_gap() {
        for (int iter = 0; iter < 5 && norm(loop_.gap) > 1e-12; ++iter) {
            Step step = linearize();
            std::fill(step.gradient.begin(), step.gradient.end(), 0.0);
            Loop trial = loop_;
            if (!apply(trial, step, 1e-6)) {
                break;
            }
            loop_ = std::move(trial);
        }
        static_cast<void>(evaluate(loop_, data_)); // re-project the data onto the new loop
    }

    /// Re-project @p data onto @p loop and return the objective. The closure is not part of
    /// it: every step enforces the linearized closure exactly, so the gap left after a step is
    /// second order and shrinks with the steps. Penalizing it would only force tiny steps.
    [[nodiscard]] double evaluate(const Loop &loop, std::vector<Datum> &data) const {
        double sum = 0.0;
        for (Datum &dat : data) {
            dat.tau = loop.project(dat.tau, dat.target);
            const double dist = dot(loop.point(dat.tau) - dat.target, left(loop.theta(dat.tau)));
            sum += dat.weight * dist * dist;
        }
        for (std::size_t i = 0; i < cap_samples_; ++i) {
            const double excess = std::abs(loop.curvature(cap_tau(i))) - kappa_max_;
            if (excess > 0.0) {
                sum += kCapWeight * excess * excess;
            }
        }
        const std::size_t count = loop.coef.size();
        double quad = 0.0;
        for (std::size_t row = 0; row < count; ++row) {
            for (std::size_t col = 0; col < count; ++col) {
                quad += loop.coef[row] * gram_[(row * count) + col] * loop.coef[col];
            }
        }
        return sum + (smoothing(loop) * quad);
    }

    /// Penalty scale λ/h³ (h = knot spacing in metres) for the unit-spacing Gram matrix. Its
    /// dependence on L (through h) is frozen within each step: the ∂/∂L term is left out of the
    /// normal equations. L moves by well under 1% during a fit, so this only nudges the
    /// optimum, and it keeps the smoothing a plain quadratic in the coefficients.
    [[nodiscard]] static double smoothing(const Loop &loop) {
        const double spacing = loop.len * loop.span();
        return kSmoothing / (spacing * spacing * spacing);
    }

    /// Cumulative ∫₀^{τ_j} Bᵢ·u⊥ dτ at every span start j: (NK + 1) rows of NK entries.
    [[nodiscard]] std::vector<PlanPoint> cumulative_jacobian() const {
        const std::size_t count = knots();
        const double span = loop_.span();
        std::vector<PlanPoint> out((count + 1) * count, PlanPoint{0.0, 0.0});
        for (std::size_t sp = 0; sp < count; ++sp) {
            std::copy_n(out.begin() + static_cast<std::ptrdiff_t>(sp * count), count,
                        out.begin() + static_cast<std::ptrdiff_t>((sp + 1) * count));
            const auto idx = loop_.grid().active(sp);
            for (const GaussNode &node : kGauss) {
                const PlanPoint perp =
                    left(loop_.theta((static_cast<double>(sp) + node.pos) * span));
                const Quad wgt = basis(node.pos, Order::Value);
                for (std::size_t slot = 0; slot < 4; ++slot) {
                    PlanPoint &cell = out[((sp + 1) * count) + idx.at(slot)];
                    cell = cell + (perp * (node.wgt * wgt.at(slot) * span));
                }
            }
        }
        return out;
    }

    /// Accumulate one dense residual row into the upper triangle of the normal equations.
    void add_dense_row(Step &out, const std::vector<double> &row, double residual) const {
        const std::size_t size = dim();
        for (std::size_t i = 0; i < size; ++i) {
            if (row[i] == 0.0) {
                continue;
            }
            out.gradient[i] += row[i] * residual;
            for (std::size_t j = i; j < size; ++j) {
                out.normal[(i * size) + j] += row[i] * row[j];
            }
        }
    }

    /// Data rows: weighted normal distance of every datum.
    void add_data_rows(Step &out, const std::vector<PlanPoint> &cumulative) const {
        const std::size_t count = knots();
        const double span = loop_.span();
        const double len = loop_.len;
        std::vector<double> row(dim(), 0.0);
        for (const Datum &dat : data_) {
            const SpanSpot spot = loop_.locate(dat.tau);
            const PlanPoint nrm = left(loop_.theta(dat.tau));
            const PlanPoint pos = loop_.point(dat.tau);
            const double root = std::sqrt(dat.weight);
            for (std::size_t i = 0; i < count; ++i) {
                row[i] = dot(cumulative[(spot.span * count) + i], nrm);
            }
            // Partial span [τ_span, τ].
            const double width = spot.frac * span;
            const double base = static_cast<double>(spot.span) * span;
            const auto idx = loop_.grid().active(spot.span);
            for (const GaussNode &node : kGauss) {
                const double proj = dot(left(loop_.theta(base + (node.pos * width))), nrm);
                const Quad wgt = basis(spot.frac * node.pos, Order::Value);
                for (std::size_t slot = 0; slot < 4; ++slot) {
                    row[idx.at(slot)] += node.wgt * wgt.at(slot) * proj * width;
                }
            }
            for (std::size_t i = 0; i < count; ++i) {
                row[i] *= root * len;
            }
            row[count] = root * dot(pos - loop_.start, nrm) / len;
            row[count + 1] = root * nrm.x;
            row[count + 2] = root * nrm.y;
            add_dense_row(out, row, root * dot(pos - dat.target, nrm));
        }
    }

    /// Curvature-cap rows: sparse, touching 4 coefficients and L.
    void add_cap_rows(Step &out) const {
        const std::size_t count = knots();
        const std::size_t size = dim();
        const double root = std::sqrt(kCapWeight);
        for (std::size_t sample = 0; sample < cap_samples_; ++sample) {
            const double tau = cap_tau(sample);
            const double kappa = loop_.curvature(tau);
            const double excess = std::abs(kappa) - kappa_max_;
            if (excess <= 0.0) {
                continue;
            }
            const double sgn = kappa > 0.0 ? 1.0 : -1.0;
            const SpanSpot spot = loop_.locate(tau);
            const auto idx = loop_.grid().active(spot.span);
            const Quad wgt = basis(spot.frac, Order::First);
            std::array<std::pair<std::size_t, double>, 5> entries{};
            for (std::size_t slot = 0; slot < 4; ++slot) {
                entries.at(slot) = {idx.at(slot), root * sgn * wgt.at(slot) *
                                                      static_cast<double>(count) / loop_.len};
            }
            entries.at(4) = {count, -root * std::abs(kappa) / loop_.len};
            for (const auto &[col_i, val_i] : entries) {
                out.gradient[col_i] += val_i * root * excess;
                for (const auto &[col_j, val_j] : entries) {
                    if (col_j >= col_i) {
                        out.normal[(col_i * size) + col_j] += val_i * val_j;
                    }
                }
            }
        }
    }

    /// Smoothing penalty: quadratic in the coefficients (upper triangle and gradient).
    void add_smoothing(Step &out) const {
        const std::size_t count = knots();
        const std::size_t size = dim();
        const double pen = smoothing(loop_);
        for (std::size_t i = 0; i < count; ++i) {
            for (std::size_t j = 0; j < count; ++j) {
                const double val = pen * gram_[(i * count) + j];
                if (j >= i) {
                    out.normal[(i * size) + j] += val;
                }
                out.gradient[i] += val * loop_.coef[j];
            }
        }
    }

    /// Normal equations, gradient and closure Jacobian at the current loop.
    [[nodiscard]] Step linearize() const {
        const std::size_t count = knots();
        const std::size_t size = dim();
        Step out{std::vector<double>(size * size, 0.0), std::vector<double>(size, 0.0),
                 std::vector<double>(size, 0.0), std::vector<double>(size, 0.0)};
        const auto cumulative = cumulative_jacobian();
        add_data_rows(out, cumulative);
        add_cap_rows(out);
        add_smoothing(out);
        for (std::size_t i = 0; i < size; ++i) { // mirror the upper triangle
            for (std::size_t j = 0; j < i; ++j) {
                out.normal[(i * size) + j] = out.normal[(j * size) + i];
            }
        }
        // Closure Jacobian: ∂F/∂cᵢ = L·∫₀¹ Bᵢ·u⊥, ∂F/∂L = F/L, ∂F/∂P₀ = 0.
        for (std::size_t i = 0; i < count; ++i) {
            const PlanPoint full = cumulative[(count * count) + i];
            out.close_x[i] = loop_.len * full.x;
            out.close_y[i] = loop_.len * full.y;
        }
        out.close_x[count] = loop_.gap.x / loop_.len;
        out.close_y[count] = loop_.gap.y / loop_.len;
        return out;
    }

    /// Apply the damped, closure-constrained step to @p trial. False if the damped matrix is
    /// not positive definite or the step is unusable.
    [[nodiscard]] bool apply(Loop &trial, const Step &step, double damping) const {
        const std::size_t size = dim();
        std::vector<double> mat = step.normal;
        for (std::size_t i = 0; i < size; ++i) {
            mat[(i * size) + i] += damping * std::max(mat[(i * size) + i], 1e-9);
        }
        if (!cholesky(mat, size)) {
            return false;
        }
        std::vector<double> free_step(size);
        std::transform(step.gradient.begin(), step.gradient.end(), free_step.begin(),
                       [](double val) { return -val; });
        cholesky_solve(mat, size, free_step);
        std::vector<double> sol_x = step.close_x;
        std::vector<double> sol_y = step.close_y;
        cholesky_solve(mat, size, sol_x);
        cholesky_solve(mat, size, sol_y);
        // Constraint C·δ = −F with δ = y − Z·μ  ⇒  (C·Z)·μ = C·y + F.
        const double s11 = dot_all(step.close_x, sol_x);
        const double s12 = dot_all(step.close_x, sol_y);
        const double s21 = dot_all(step.close_y, sol_x);
        const double s22 = dot_all(step.close_y, sol_y);
        const double rhs1 = dot_all(step.close_x, free_step) + loop_.gap.x;
        const double rhs2 = dot_all(step.close_y, free_step) + loop_.gap.y;
        const double det = (s11 * s22) - (s12 * s21);
        if (!(std::abs(det) > 0.0) || !std::isfinite(det)) {
            return false;
        }
        const double mu1 = ((rhs1 * s22) - (s12 * rhs2)) / det;
        const double mu2 = ((s11 * rhs2) - (s21 * rhs1)) / det;
        const auto delta = [&](std::size_t idx) {
            return free_step[idx] - (sol_x[idx] * mu1) - (sol_y[idx] * mu2);
        };
        const std::size_t count = knots();
        for (std::size_t i = 0; i < count; ++i) {
            trial.coef[i] += delta(i);
        }
        trial.len += delta(count);
        trial.start.x += delta(count + 1);
        trial.start.y += delta(count + 2);
        if (!(trial.len > 0.0) || !std::isfinite(trial.len)) {
            return false;
        }
        trial.refresh();
        return true;
    }

    Loop loop_;
    std::vector<Datum> data_;
    double kappa_max_;
    std::vector<double> gram_;
    std::size_t cap_samples_;
};

/// The OSM loop as a closed polyline.
struct Polyline {
    std::vector<PlanPoint> pts;
    std::vector<double> arc; ///< Arc length at every point from the first.
    double total = 0.0;      ///< Closed length.
    int turns = 0;           ///< Turning number (total exterior angle / 2π, rounded).
};

Polyline make_polyline(const std::vector<PlanPoint> &osm) {
    const std::size_t size = osm.size();
    Polyline out{.pts = osm, .arc = std::vector<double>(size, 0.0), .total = 0.0, .turns = 0};
    double turning = 0.0;
    for (std::size_t i = 0; i < size; ++i) {
        const PlanPoint here = osm[(i + 1) % size] - osm[i];
        const PlanPoint next = osm[(i + 2) % size] - osm[(i + 1) % size];
        turning += std::atan2(cross(here, next), dot(here, next));
        if (i + 1 < size) {
            out.arc[i + 1] = out.arc[i] + norm(here);
        }
    }
    out.total = out.arc.back() + norm(osm.front() - osm.back());
    out.turns = static_cast<int>(std::lround(turning / kTwoPi));
    return out;
}

/// Initial heading spline on @p grid: smoothed least-squares fit to the segment headings.
Loop initial_loop(const Polyline &poly, Spans grid) {
    const std::size_t size = poly.pts.size();
    const std::size_t count = grid.count;
    std::vector<double> head(size); // unwrapped segment headings
    for (std::size_t i = 0; i < size; ++i) {
        const PlanPoint dir = poly.pts[(i + 1) % size] - poly.pts[i];
        const double raw = std::atan2(dir.y, dir.x);
        head[i] = i == 0 ? raw : head[i - 1] + std::remainder(raw - head[i - 1], kTwoPi);
    }
    const std::size_t samples = std::max<std::size_t>(4000, 8 * count);
    std::vector<double> normal(count * count, 0.0);
    std::vector<double> rhs(count, 0.0);
    std::size_t seg = 0;
    for (std::size_t sample = 0; sample < samples; ++sample) {
        const double tau = (static_cast<double>(sample) + 0.5) / static_cast<double>(samples);
        while (seg + 1 < size && poly.arc[seg + 1] <= tau * poly.total) {
            ++seg;
        }
        const double target = head[seg] - (kTwoPi * poly.turns * tau);
        const SpanSpot spot = grid.locate(tau * static_cast<double>(count));
        const auto idx = grid.active(spot.span);
        const Quad wgt = basis(spot.frac, Order::Value);
        for (std::size_t row = 0; row < 4; ++row) {
            rhs[idx.at(row)] += wgt.at(row) * target;
            for (std::size_t col = 0; col < 4; ++col) {
                normal[(idx.at(row) * count) + idx.at(col)] += wgt.at(row) * wgt.at(col);
            }
        }
    }
    // Light curvature smoothing keeps the system well posed and rounds polyline corners.
    const auto gram = curvature_gram(grid);
    const double reg = 1e-2 * static_cast<double>(samples) / static_cast<double>(count);
    for (std::size_t i = 0; i < count * count; ++i) {
        normal[i] += reg * gram[i];
    }
    for (std::size_t i = 0; i < count; ++i) {
        normal[(i * count) + i] += 1e-9;
    }
    if (!cholesky(normal, count)) {
        throw std::runtime_error("fit_plan: initial heading fit is singular");
    }
    cholesky_solve(normal, count, rhs);
    Loop loop{.coef = std::move(rhs),
              .turns = poly.turns,
              .len = poly.total,
              .start = poly.pts.front(),
              .span_start = {},
              .gap = {}};
    loop.refresh();
    return loop;
}

/// Data: every node, plus points every ~kLineStep along long segments so straights stay
/// straight between sparse nodes.
std::vector<Datum> make_data(const Polyline &poly) {
    const std::size_t size = poly.pts.size();
    std::vector<Datum> data;
    for (std::size_t i = 0; i < size; ++i) {
        const PlanPoint from = poly.pts[i];
        const PlanPoint dir = poly.pts[(i + 1) % size] - from;
        const double seg = norm(dir);
        data.push_back({from, poly.arc[i] / poly.total, kNodeWeight});
        const auto pieces = static_cast<std::size_t>(std::floor(seg / kLineStep));
        for (std::size_t piece = 1; piece < pieces; ++piece) {
            const double frac = static_cast<double>(piece) / static_cast<double>(pieces);
            data.push_back({from + (dir * frac), (poly.arc[i] + (frac * seg)) / poly.total,
                            kLineWeight * seg / static_cast<double>(pieces)});
        }
    }
    return data;
}

void check_inputs(const std::vector<PlanPoint> &osm, const PlanFitOptions &opt) {
    if (osm.size() < 4) {
        throw std::invalid_argument("fit_plan: need at least 4 points");
    }
    for (std::size_t i = 0; i < osm.size(); ++i) {
        if (!std::isfinite(osm[i].x) || !std::isfinite(osm[i].y)) {
            throw std::invalid_argument("fit_plan: point " + std::to_string(i) + " is not finite");
        }
        if (norm(osm[(i + 1) % osm.size()] - osm[i]) <= 0.0) {
            throw std::invalid_argument("fit_plan: point " + std::to_string(i) + " is repeated");
        }
    }
    if (!(opt.min_radius > 0.0) || !std::isfinite(opt.min_radius)) {
        throw std::invalid_argument("fit_plan: min_radius must be positive and finite");
    }
    if (!(opt.max_deviation > 0.0) || !std::isfinite(opt.max_deviation)) {
        throw std::invalid_argument("fit_plan: max_deviation must be positive and finite");
    }
}

/// Whether @p tau is within @p window metres of any τ in @p spots on the loop @p loop.
bool near_any(double tau, const std::vector<double> &spots, double window, const Loop &loop) {
    return std::any_of(spots.begin(), spots.end(), [&](double spot) {
        return std::abs(std::remainder(tau - spot, 1.0)) * loop.len < window;
    });
}

/// Indices of data farther than 0.95·@p max_deviation that aren't near a capped spot.
std::vector<std::size_t> far_data(Fitter &fitter, double max_deviation) {
    const auto capped = fitter.capped();
    std::vector<std::size_t> far;
    for (std::size_t i = 0; i < fitter.data().size(); ++i) {
        const Datum &dat = fitter.data()[i];
        const double dev = norm(fitter.loop().point(dat.tau) - dat.target);
        if (dev > 0.95 * max_deviation &&
            !near_any(dat.tau, capped, kCapNeighborhood, fitter.loop())) {
            far.push_back(i);
        }
    }
    return far;
}

/// Distance from @p pos to the closed polyline @p poly.
double polyline_distance(const Polyline &poly, PlanPoint pos) {
    const std::size_t size = poly.pts.size();
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < size; ++i) {
        const PlanPoint from = poly.pts[i];
        const PlanPoint dir = poly.pts[(i + 1) % size] - from;
        const double frac = std::clamp(dot(pos - from, dir) / dot(dir, dir), 0.0, 1.0);
        best = std::min(best, norm(pos - (from + (dir * frac))));
    }
    return best;
}

/// Reject a fit that wandered from the map: the data checks only measure OSM → curve, and
/// relieved data near capped spots could otherwise let the curve detour without bound.
void check_excursion(const Loop &loop, const Polyline &poly, const PlanFitOptions &opt) {
    const double limit = opt.max_deviation + opt.min_radius;
    const auto samples = static_cast<std::size_t>(std::ceil(loop.len));
    for (std::size_t i = 0; i < samples; ++i) {
        const double tau = static_cast<double>(i) / static_cast<double>(samples);
        const double dist = polyline_distance(poly, loop.point(tau));
        if (dist > limit) {
            throw std::runtime_error("fit_plan: the curve strays " + std::to_string(dist) +
                                     " m from the OSM polyline (limit max_deviation + "
                                     "min_radius = " +
                                     std::to_string(limit) +
                                     " m); min_radius is too large "
                                     "for the mapped layout");
        }
    }
}

} // namespace

// --- PlanCurve -----------------------------------------------------------------------------

PlanCurve PlanCurve::from_heading(HeadingSpline spline, double sh_origin) {
    if (spline.coeffs.size() < 4) {
        throw std::invalid_argument("PlanCurve: need at least 4 heading coefficients");
    }
    if (!std::all_of(spline.coeffs.begin(), spline.coeffs.end(),
                     [](double val) { return std::isfinite(val); }) ||
        !std::isfinite(spline.start.x) || !std::isfinite(spline.start.y) ||
        !std::isfinite(sh_origin)) {
        throw std::invalid_argument("PlanCurve: non-finite input");
    }
    if (!(spline.length > 0.0) || !std::isfinite(spline.length)) {
        throw std::invalid_argument("PlanCurve: length must be positive and finite");
    }
    PlanCurve out;
    out.coeffs_ = std::move(spline.coeffs);
    out.turns_ = spline.turns;
    out.length_ = spline.length;
    out.span_ = spline.length / static_cast<double>(out.coeffs_.size());
    if (!std::isnormal(out.span_)) {
        throw std::invalid_argument("PlanCurve: length is too small to split into spans");
    }
    out.origin_ = wrap(sh_origin, spline.length);
    const std::size_t count = out.coeffs_.size();
    out.span_start_.assign(count + 1, spline.start);
    for (std::size_t sp = 0; sp < count; ++sp) {
        PlanPoint sum{0.0, 0.0};
        for (const GaussNode &node : kGauss) {
            sum = sum +
                  (unit(out.theta((static_cast<double>(sp) + node.pos) * out.span_)) * node.wgt);
        }
        out.span_start_[sp + 1] = out.span_start_[sp] + (sum * out.span_);
    }
    out.gap_ = out.span_start_.back() - spline.start;
    if (!(norm(out.gap_) <= kMaxClosureGap)) {
        throw std::invalid_argument("PlanCurve: the heading does not close the loop (gap " +
                                    std::to_string(norm(out.gap_)) + " m)");
    }
    return out;
}

double PlanCurve::sigma(double arc) const { return wrap(arc + origin_, length_); }

double PlanCurve::theta(double sig) const {
    const Spans grid{coeffs_.size()};
    return grid.eval(coeffs_, grid.locate(sig / span_), Order::Value) +
           (kTwoPi * turns_ * sig / length_);
}

double PlanCurve::turn_rate(double sig) const {
    const Spans grid{coeffs_.size()};
    return (grid.eval(coeffs_, grid.locate(sig / span_), Order::First) / span_) +
           (kTwoPi * turns_ / length_);
}

PlanPoint PlanCurve::point(double arc) const {
    const double sig = sigma(arc);
    const SpanSpot spot = Spans{coeffs_.size()}.locate(sig / span_);
    const double width = spot.frac * span_;
    const double base = static_cast<double>(spot.span) * span_;
    PlanPoint sum{0.0, 0.0};
    for (const GaussNode &node : kGauss) {
        sum = sum + (unit(theta(base + (node.pos * width))) * node.wgt);
    }
    // Spread the (tiny) closure gap linearly so the wrap is continuous.
    return span_start_[spot.span] + (sum * width) - (gap_ * (sig / length_));
}

PlanPoint PlanCurve::d1(double arc) const { return unit(theta(sigma(arc))); }

PlanPoint PlanCurve::d2(double arc) const {
    const double sig = sigma(arc);
    return left(theta(sig)) * turn_rate(sig);
}

double PlanCurve::curvature(double arc) const { return turn_rate(sigma(arc)); }

double PlanCurve::heading(double arc) const {
    // Each whole lap adds 2π·turns; within a lap σ runs from origin_ to origin_ + L, and past
    // L the heading continues by another 2π·turns.
    // The residual and the lap count are normalized together so that rel lies in [0, L).
    // Floating-point rounding can leave `arc - laps·L` at exactly L (e.g. arc = -1e-16 gives
    // laps = -1, rel = L); that case becomes rel = 0 with laps + 1, which keeps the heading
    // continuous at the seam.
    double laps = std::floor(arc / length_);
    double rel = arc - (laps * length_);
    if (rel < 0.0) {
        laps -= 1.0;
        rel += length_;
    }
    if (rel >= length_) {
        laps += 1.0;
        rel = 0.0;
    }
    const double sig = origin_ + rel;
    const double base = kTwoPi * turns_ * laps;
    return base + (sig < length_ ? theta(sig) : theta(sig - length_) + (kTwoPi * turns_));
}

double PlanCurve::nearest_sh(PlanPoint query) const {
    // Global search on a 1 m grid (at least 64 samples), then Newton on (P − q)·T = 0.
    const double step = std::min(1.0, length_ / 64.0);
    const auto samples = static_cast<std::size_t>(std::ceil(length_ / step));
    double best = 0.0;
    double best_dist = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < samples; ++i) {
        const double arc = static_cast<double>(i) * length_ / static_cast<double>(samples);
        const double dist = norm(point(arc) - query);
        if (dist < best_dist) {
            best_dist = dist;
            best = arc;
        }
    }
    double arc = best;
    for (int iter = 0; iter < 20; ++iter) {
        const PlanPoint off = point(arc) - query;
        const double grad = dot(off, d1(arc));
        const double hess = std::max(1.0 + dot(off, d2(arc)), 0.2);
        const double delta = std::clamp(grad / hess, -step, step);
        arc -= delta;
        if (std::abs(delta) < 1e-12) {
            break;
        }
    }
    return wrap(arc, length_);
}

// --- fit_plan ------------------------------------------------------------------------------

PlanCurve fit_plan(const std::vector<PlanPoint> &osm, const PlanFitOptions &opt) {
    check_inputs(osm, opt);
    const Polyline poly = make_polyline(osm);
    const Spans grid{
        std::max<std::size_t>(8, static_cast<std::size_t>(std::lround(poly.total / kSpanLength)))};

    Fitter fitter(initial_loop(poly, grid), make_data(poly), 1.0 / (opt.min_radius * kCapMargin));
    fitter.solve();

    // Let the curve leave over-tight mapped corners: relieve data near capped spots once.
    const auto capped = fitter.capped();
    if (!capped.empty()) {
        for (Datum &dat : fitter.data()) {
            if (near_any(dat.tau, capped, kReliefWindow, fitter.loop())) {
                dat.weight *= kReliefFactor;
            }
        }
        fitter.solve();
    }

    // Pull back any point beyond max_deviation that isn't near a capped spot.
    for (int round = 0;; ++round) {
        const auto far = far_data(fitter, opt.max_deviation);
        if (far.empty()) {
            break;
        }
        if (round == kMaxTighten) {
            throw std::runtime_error("fit_plan: point " + std::to_string(far.front()) +
                                     " stays farther than max_deviation from the curve");
        }
        for (const std::size_t idx : far) {
            fitter.data()[idx].weight *= kTightenFactor;
        }
        fitter.solve();
    }

    const Loop &loop = fitter.loop();
    check_excursion(loop, poly, opt);
    // The cap is a stiff penalty on samples, so verify it holds everywhere, exactly.
    if (loop.max_abs_curvature() > 1.0 / opt.min_radius) {
        throw std::runtime_error("fit_plan: the radius cap could not be met (min radius " +
                                 std::to_string(1.0 / loop.max_abs_curvature()) + " m)");
    }
    const HeadingSpline spline{
        .coeffs = loop.coef, .turns = loop.turns, .length = loop.len, .start = loop.start};
    // sh = 0 at the foot point of the first OSM point (the lift crest).
    const double origin = PlanCurve::from_heading(spline).nearest_sh(osm.front());
    return PlanCurve::from_heading(spline, origin);
}

// --- Crossings -----------------------------------------------------------------------------

namespace {

/// A chord of the sampled curve between consecutive samples.
struct Chord {
    PlanPoint from, to;
};

/// Fractions along @p first and @p second where the two chords intersect, if they do.
std::optional<std::pair<double, double>> intersect(const Chord &first, const Chord &second) {
    if (std::max(second.from.x, second.to.x) < std::min(first.from.x, first.to.x) ||
        std::min(second.from.x, second.to.x) > std::max(first.from.x, first.to.x) ||
        std::max(second.from.y, second.to.y) < std::min(first.from.y, first.to.y) ||
        std::min(second.from.y, second.to.y) > std::max(first.from.y, first.to.y)) {
        return std::nullopt;
    }
    const PlanPoint dir_a = first.to - first.from;
    const PlanPoint dir_b = second.to - second.from;
    const double den = cross(dir_a, dir_b);
    if (den == 0.0) {
        return std::nullopt;
    }
    const PlanPoint rel = second.from - first.from;
    const double frac_a = cross(rel, dir_b) / den;
    const double frac_b = cross(rel, dir_a) / den;
    if (frac_a < 0.0 || frac_a >= 1.0 || frac_b < 0.0 || frac_b >= 1.0) {
        return std::nullopt;
    }
    return std::pair{frac_a, frac_b};
}

/// Newton on P(a) = P(b) from the chord estimate, each kept within a sample of its chord.
/// Empty if it doesn't converge.
std::optional<Crossing> refine(const PlanCurve &curve, Crossing guess, double step) {
    const double lo_a = guess.sh_a - step;
    const double hi_a = guess.sh_a + step;
    const double lo_b = guess.sh_b - step;
    const double hi_b = guess.sh_b + step;
    for (int iter = 0; iter < 20; ++iter) {
        // Solve [Tₐ, −T_b]·(δa, δb) = −M with the miss M = P(a) − P(b), by Cramer's rule.
        const PlanPoint miss = curve.point(guess.sh_a) - curve.point(guess.sh_b);
        const PlanPoint tan_a = curve.d1(guess.sh_a);
        const PlanPoint tan_b = curve.d1(guess.sh_b);
        const double det = -cross(tan_a, tan_b);
        if (norm(miss) < 1e-12 || det == 0.0) {
            break;
        }
        guess.sh_a = std::clamp(guess.sh_a + (cross(miss, tan_b) / det), lo_a, hi_a);
        guess.sh_b = std::clamp(guess.sh_b - (cross(tan_a, miss) / det), lo_b, hi_b);
    }
    if (norm(curve.point(guess.sh_a) - curve.point(guess.sh_b)) > 1e-6) {
        return std::nullopt;
    }
    const double len = curve.length();
    const double first = wrap(guess.sh_a, len);
    const double second = wrap(guess.sh_b, len);
    return Crossing{std::min(first, second), std::max(first, second)};
}

} // namespace

std::vector<Crossing> find_plan_crossings(const PlanCurve &curve, double sample_step) {
    if (!(sample_step > 0.0) || !std::isfinite(sample_step)) {
        throw std::invalid_argument("find_plan_crossings: sample_step must be positive");
    }
    const double len = curve.length();
    const double wanted = std::ceil(len / sample_step);
    if (!(wanted <= 1e7)) {
        throw std::invalid_argument("find_plan_crossings: sample_step is too small");
    }
    const auto count = std::max<std::size_t>(8, static_cast<std::size_t>(wanted));
    const double step = len / static_cast<double>(count);
    std::vector<Chord> chords(count);
    for (std::size_t i = 0; i < count; ++i) {
        chords[i] = {curve.point(static_cast<double>(i) * step),
                     curve.point(static_cast<double>(i + 1) * step)};
    }
    std::vector<Crossing> out;
    for (std::size_t i = 0; i < count; ++i) {
        // Skip neighbouring chords: they share an endpoint (including across the wrap).
        const std::size_t last = i == 0 ? count - 1 : count;
        for (std::size_t j = i + 2; j < last; ++j) {
            if (const auto hit = intersect(chords[i], chords[j])) {
                const Crossing guess{(static_cast<double>(i) + hit->first) * step,
                                     (static_cast<double>(j) + hit->second) * step};
                const auto found = refine(curve, guess, step);
                // A crossing exactly on a shared chord endpoint can be hit from two chords.
                const bool known =
                    found && std::any_of(out.begin(), out.end(), [&](const Crossing &prev) {
                        return std::abs(prev.sh_a - found->sh_a) < 1e-6 &&
                               std::abs(prev.sh_b - found->sh_b) < 1e-6;
                    });
                if (found && !known) {
                    out.push_back(*found);
                }
            }
        }
    }
    std::sort(out.begin(), out.end(),
              [](const Crossing &lhs, const Crossing &rhs) { return lhs.sh_a < rhs.sh_a; });
    return out;
}

// --- Plan overrides --------------------------------------------------------------------------

namespace {

constexpr double kOverrideStep = 5.0; ///< Largest point spacing inside an override range (m).

/// Cosine-ramped plateau weight of @p over at polyline arc @p arc (see apply_plan_overrides).
double override_weight(const PlanOverride &over, double arc) {
    if (arc <= over.osm_s_begin || arc >= over.osm_s_end) {
        return 0.0;
    }
    const double ramp = 0.25 * (over.osm_s_end - over.osm_s_begin);
    const double edge = std::min(arc - over.osm_s_begin, over.osm_s_end - arc);
    if (edge >= ramp) {
        return 1.0;
    }
    return 0.5 * (1.0 - std::cos(std::numbers::pi * edge / ramp));
}

/// Sum of every override's `offset_m_left · w(arc)`; the ranges don't overlap.
double override_offset(const std::vector<PlanOverride> &overrides, double arc) {
    double sum = 0.0;
    for (const PlanOverride &over : overrides) {
        sum += over.offset_m_left * override_weight(over, arc);
    }
    return sum;
}

void check_overrides(const std::vector<PlanOverride> &overrides, double loop_length) {
    double previous_end = 0.0;
    for (std::size_t i = 0; i < overrides.size(); ++i) {
        const PlanOverride &over = overrides[i];
        const std::string name = "apply_plan_overrides: override " + std::to_string(i);
        if (!std::isfinite(over.osm_s_begin) || !std::isfinite(over.osm_s_end) ||
            !std::isfinite(over.offset_m_left)) {
            throw std::invalid_argument(name + " has a non-finite value");
        }
        if (over.osm_s_begin < previous_end || over.osm_s_begin >= over.osm_s_end) {
            throw std::invalid_argument(name + " must start at or after 0 and the previous "
                                               "range's end, and before its own end");
        }
        if (over.osm_s_end > loop_length) {
            throw std::invalid_argument(name + " ends past the OSM loop length " +
                                        std::to_string(loop_length));
        }
        if (std::abs(over.offset_m_left) > kMaxPlanOverrideOffset) {
            throw std::invalid_argument(name + " offset exceeds kMaxPlanOverrideOffset");
        }
        previous_end = over.osm_s_end;
    }
}

/// Unit left normal of the direction @p from -> @p to.
PlanPoint left_normal(PlanPoint from, PlanPoint target) {
    const double delta_x = target.x - from.x;
    const double delta_y = target.y - from.y;
    const double len = std::hypot(delta_x, delta_y);
    return {-delta_y / len, delta_x / len};
}

/// Sorted arcs in (seg_begin, seg_end) at which a densified override sample is wanted: each
/// range contributes its ramp transitions (begin, begin + ramp, end - ramp, end), subdivided
/// between them so spacing never exceeds kOverrideStep. Arcs may repeat (shared boundaries);
/// the caller drops duplicates.
std::vector<double> override_sample_arcs(const std::vector<PlanOverride> &overrides,
                                         std::pair<double, double> segment) {
    const auto [seg_begin, seg_end] = segment;
    std::vector<double> arcs;
    for (const PlanOverride &over : overrides) {
        const double ramp = 0.25 * (over.osm_s_end - over.osm_s_begin);
        const std::array<double, 4> knots{over.osm_s_begin, over.osm_s_begin + ramp,
                                          over.osm_s_end - ramp, over.osm_s_end};
        for (std::size_t j = 0; j + 1 < knots.size(); ++j) {
            const double low = std::max(seg_begin, knots.at(j));
            const double high = std::min(seg_end, knots.at(j + 1));
            if (high <= low) {
                continue;
            }
            const auto pieces = static_cast<std::size_t>(std::ceil((high - low) / kOverrideStep));
            for (std::size_t k = 0; k <= pieces; ++k) {
                arcs.push_back(
                    low + ((high - low) * static_cast<double>(k) / static_cast<double>(pieces)));
            }
        }
    }
    std::sort(arcs.begin(), arcs.end());
    return arcs;
}

} // namespace

std::vector<PlanPoint> apply_plan_overrides(const std::vector<PlanPoint> &osm,
                                            const std::vector<PlanOverride> &overrides) {
    const std::size_t count = osm.size();
    if (count < 3) {
        throw std::invalid_argument("apply_plan_overrides: needs at least 3 points");
    }
    if (overrides.empty()) {
        return osm;
    }
    // Arc length of every vertex along the closed polyline, and the loop length.
    std::vector<double> arcs(count + 1, 0.0);
    for (std::size_t i = 0; i < count; ++i) {
        const PlanPoint next = osm[(i + 1) % count];
        arcs[i + 1] = arcs[i] + std::hypot(next.x - osm[i].x, next.y - osm[i].y);
    }
    check_overrides(overrides, arcs[count]);

    std::vector<PlanPoint> out;
    out.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        const PlanPoint here = osm[i];
        const PlanPoint next = osm[(i + 1) % count];
        const PlanPoint prev = osm[(i + count - 1) % count];
        const PlanPoint seg_normal = left_normal(here, next);
        // Vertex normal: bisector of the incoming and outgoing segment normals.
        const PlanPoint in_normal = left_normal(prev, here);
        PlanPoint vertex_normal{in_normal.x + seg_normal.x, in_normal.y + seg_normal.y};
        const double vlen = std::hypot(vertex_normal.x, vertex_normal.y);
        vertex_normal =
            vlen > 1e-9 ? PlanPoint{vertex_normal.x / vlen, vertex_normal.y / vlen} : seg_normal;
        const double shift = override_offset(overrides, arcs[i]);
        out.push_back({here.x + (shift * vertex_normal.x), here.y + (shift * vertex_normal.y)});

        // Densify the part of segment (i, i + 1) that lies inside an override range. Each
        // range contributes its ramp transitions (begin, begin + ramp, end - ramp, end) and
        // is subdivided between them so spacing never exceeds kOverrideStep; short ranges
        // therefore still get samples on the plateau. Arcs are collected, sorted and
        // deduplicated so a boundary shared by adjacent ranges is emitted once.
        const double seg_begin = arcs[i];
        const double seg_end = arcs[i + 1];
        const std::vector<double> sample_arcs =
            override_sample_arcs(overrides, {seg_begin, seg_end});
        double last_arc = seg_begin; // the vertex itself was emitted above
        for (const double arc : sample_arcs) {
            if (arc - last_arc < 1e-6 || seg_end - arc < 1e-6) {
                continue; // duplicate of a prior sample, or the next vertex (emitted later)
            }
            last_arc = arc;
            const double frac = (arc - seg_begin) / (seg_end - seg_begin);
            const double off = override_offset(overrides, arc);
            out.push_back({here.x + (frac * (next.x - here.x)) + (off * seg_normal.x),
                           here.y + (frac * (next.y - here.y)) + (off * seg_normal.y)});
        }
    }
    return out;
}

} // namespace coaster::trackgen
