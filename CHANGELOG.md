# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Repository scaffolding and design documentation.
- Core: sampled closed track with quintic Hermite evaluation and the baked-track binary format.
- Core: 1-DOF Lagrangian train simulator with gravity, rolling friction, aerodynamic drag, and
  RK4 at 1 kHz.
- Core: chain, tire drive, brake and station force zones, with dispatch and station stop.
- Core: rider g-forces (vertical, lateral, longitudinal) at the lead car's heartline.
- Trackgen: OSM plan loading, a G2 heading-spline plan fit (radius ≥ 12 m, exact closure),
  plan self-crossing detection, and the validated `profile.json` loader with a C2 elevation
  interpolant.
- Trackgen: physics-derived banking (`solve_banking`): zero-lateral bank from simulated speeds,
  negative-g fill, smoothing, roll-rate clamp and authored overrides, iterated to convergence.
- Data: initial Ride of Steel `profile.json` (elevation knots, zones, markers, train).
- Tools: `calibrate` CLI and scorecard: rides the baked track from the station and scores it
  against the spec's section 8 criteria. The physics invariants (energy drift, vertical g,
  sustained lateral g, g step, completion) gate CI through `tools_tests`, and a stall on an
  unclearable hill is reported instead of running to the time cap.
- Trackgen: optional `plan_overrides` in `profile.json` (`osm_s_begin`, `osm_s_end`,
  `offset_m_left`, keyed by raw OSM arc length): a cosine-ramped lateral offset applied to the
  OSM points before the plan fit, for calibrated departures from the map. The OSM deviation tests
  exempt the override ranges.
- Data: `hill4_crest` and `hill5_crest` calibration markers from the 5 fps POV re-check.
- Docs: `docs/research/calibration-report.md` with the calibration scorecard, marker timeline,
  final parameters and the targets the physics can't meet.

### Changed

- Data: the Ride of Steel elevation profile is reshaped to meet the physics invariants: a
  curvature-limited first drop and pull-out, free-fall-shaped hill crests, graded valleys, a
  climbing helix-2 exit into a slow elevated finale and a descending first brake run, and a lift
  incline that starts at the chain. The lift-feed tire drive runs at chain speed.
- Data: calibrated the Ride of Steel profile against the POV timeline. The finale helix is low
  (about 4 to 20 m instead of an interim 38 m plateau), followed by the twisted hill on the
  S-bend, a small hop and a level brake run. Hill 2 and hill 3 are taller (58 m and 40 m), the
  first drop rolls over a longer crest, the chain runs at 3.4 m/s (43 s on the lift), and the
  train uses `mu_r` 0.006, `cda` 2.0 m² and a 700 kg empty car. Every marker is within 2 s of
  the video; the top speed (76.1 mph) stays above 73 ± 2 mph, so the calibration gates stay off.
- Core: brake zones act like eddy-current brakes. They oppose motion in either direction, slow
  a train rolling backward, and never push.
- Core: stricter input validation:
  - zone gain is capped at 100 s⁻¹ to keep RK4 stable
  - brake, chain and station target speeds must be non-negative
  - zone kinds must be in range
  - car and rider masses must be finite and non-negative
- Core: `Simulator::step()` leaves the state unchanged if its acceleration solve fails, and a
  non-finite iterate is reported separately from friction non-convergence.
