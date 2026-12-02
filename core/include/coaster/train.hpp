/**
 * @file train.hpp
 * @brief Physical parameters of the coaster train: masses, geometry, and resistance terms.
 *
 * Units are SI (kg, m, s). Defaults match the spec's initial values: 8 cars of 850 kg empty with
 * 4 riders of 75 kg each, 2.5 m car pitch, and the centre of mass 0.4 m below the heartline.
 */
#pragma once

namespace coaster {

/// Train parameters. Every car has the same mass (empty car plus a full load of riders).
struct TrainParams {
    int cars = 8;
    int riders_per_car = 4;
    double car_mass_empty = 850.0; ///< kg, without riders.
    double rider_mass = 75.0;      ///< kg per rider.
    double car_pitch = 2.5;        ///< m of arc length between consecutive cars.
    double com_offset = -0.4;      ///< δ: car centre of mass offset along `up` from the heartline.
    double mu_r = 0.004;           ///< Rolling-resistance coefficient (dimensionless).
    double cda = 1.5;              ///< Effective drag area C_d·A of the whole train (m²).
    double air_density = 1.2;      ///< ρ (kg/m³).
    double gravity = 9.80665;      ///< g (m/s²), acting along −z.

    /// Mass of one loaded car (kg).
    [[nodiscard]] double car_mass() const {
        return car_mass_empty + (static_cast<double>(riders_per_car) * rider_mass);
    }
    /// Mass of the whole loaded train (kg).
    [[nodiscard]] double total_mass() const { return static_cast<double>(cars) * car_mass(); }
};

} // namespace coaster
