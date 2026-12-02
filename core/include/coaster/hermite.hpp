/**
 * @file hermite.hpp
 * @brief Quintic Hermite interpolation: value, first and second derivative on one segment.
 *
 * Given position, first and second derivative at both ends of a segment of length `seg`,
 * the unique degree-5 polynomial matching all six conditions is evaluated at the fraction
 * `frac` in [0, 1]. Derivatives are returned with respect to arc length (not to `frac`), so the
 * results are consistent with each other: `d1` is the derivative of `value`, `d2` of `d1`.
 * Works for any type `V` supporting `V + V` and `V * double` (e.g. `double`, `Vec3`).
 */
#pragma once

namespace coaster {

/// One coefficient per Hermite condition: position, first and second derivative at the start
/// of the segment, then second derivative, first derivative and position at its end.
struct HermiteWeights {
    double pos0, d1_0, d2_0, d2_1, d1_1, pos1;
};

/// Quintic Hermite basis values and their derivatives with respect to the segment fraction.
struct HermiteBasis {
    HermiteWeights value, d1, d2;
};

/// Basis functions at @p frac in [0, 1].
constexpr HermiteBasis hermite_basis(double frac) {
    const double sqr = frac * frac;
    const double cub = sqr * frac;
    const double qrt = cub * frac;
    const double qnt = qrt * frac;
    return {
        .value = {1.0 - (10.0 * cub) + (15.0 * qrt) - (6.0 * qnt),
                  frac - (6.0 * cub) + (8.0 * qrt) - (3.0 * qnt),
                  (0.5 * sqr) - (1.5 * cub) + (1.5 * qrt) - (0.5 * qnt),
                  (0.5 * cub) - qrt + (0.5 * qnt), (-4.0 * cub) + (7.0 * qrt) - (3.0 * qnt),
                  (10.0 * cub) - (15.0 * qrt) + (6.0 * qnt)},
        .d1 = {(-30.0 * sqr) + (60.0 * cub) - (30.0 * qrt),
               1.0 - (18.0 * sqr) + (32.0 * cub) - (15.0 * qrt),
               frac - (4.5 * sqr) + (6.0 * cub) - (2.5 * qrt),
               (1.5 * sqr) - (4.0 * cub) + (2.5 * qrt), (-12.0 * sqr) + (28.0 * cub) - (15.0 * qrt),
               (30.0 * sqr) - (60.0 * cub) + (30.0 * qrt)},
        .d2 = {(-60.0 * frac) + (180.0 * sqr) - (120.0 * cub),
               (-36.0 * frac) + (96.0 * sqr) - (60.0 * cub),
               1.0 - (9.0 * frac) + (18.0 * sqr) - (10.0 * cub),
               (3.0 * frac) - (12.0 * sqr) + (10.0 * cub),
               (-24.0 * frac) + (84.0 * sqr) - (60.0 * cub),
               (60.0 * frac) - (180.0 * sqr) + (120.0 * cub)},
    };
}

/// Position and first/second derivative (all with respect to arc length) at one segment end.
template <typename V> struct HermiteEnd {
    V pos, d1, d2;
};

/// Interpolant value and its derivatives with respect to arc length.
template <typename V> struct HermiteResult {
    V value, d1, d2;
};

/// Where on a segment to evaluate: its arc length and the fraction in [0, 1] along it.
struct HermiteSpot {
    double length;
    double frac;
};

/// Evaluate the quintic Hermite interpolant between segment ends @p begin and @p end.
template <typename V>
constexpr HermiteResult<V> hermite_eval(const HermiteEnd<V> &begin, const HermiteEnd<V> &end,
                                        const HermiteSpot &spot) {
    const HermiteBasis bas = hermite_basis(spot.frac);
    // The basis is for a unit-length segment, so the end data are scaled by length^order.
    const double len = spot.length;
    const double len2 = len * len;
    const V data_d1_0 = begin.d1 * len;
    const V data_d2_0 = begin.d2 * len2;
    const V data_d2_1 = end.d2 * len2;
    const V data_d1_1 = end.d1 * len;
    const auto combine = [&](const HermiteWeights &wgt) {
        return (begin.pos * wgt.pos0) + (data_d1_0 * wgt.d1_0) + (data_d2_0 * wgt.d2_0) +
               (data_d2_1 * wgt.d2_1) + (data_d1_1 * wgt.d1_1) + (end.pos * wgt.pos1);
    };
    return {.value = combine(bas.value),
            .d1 = combine(bas.d1) * (1.0 / len),
            .d2 = combine(bas.d2) * (1.0 / len2)};
}

} // namespace coaster
