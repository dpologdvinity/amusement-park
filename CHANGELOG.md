# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Web: browser ride of Ride of Steel: the physics core compiled to WebAssembly, the baked track,
  Three.js scene (track, supports, train, environment), first-person and outside cameras, fisheye
  lens, HUD (speed, g, minimap) and keyboard controls.
- Web: Playwright smoke test (`npm run e2e`, run in CI), `npm run screenshot` and the README
  screenshot; `?warp=<seconds>` page option used only to capture it.
- Web: a failed physics step (`coaster_step` now returns a status) and a lost WebGL context that
  is not restored within 2 s show the error screen; HUD accessibility labels; the pixel ratio is
  capped at 2; support columns keep their own footprint clear of lower track.
- Repository scaffolding and design documentation.
- Core: sampled closed track with quintic Hermite evaluation and the baked-track binary format.
- Core: 1-DOF Lagrangian train simulator with gravity, rolling friction, aerodynamic drag, and
  RK4 at 1 kHz.
- Core: chain, tire drive, brake and station force zones, with dispatch and station stop.
- Core: rider g-forces (vertical, lateral, longitudinal) at the lead car's heartline.
- Trackgen: OSM plan loading, a G2 heading-spline plan fit (radius ≥ 12 m, exact closure),
  plan self-crossing detection, and the validated `profile.json` loader with a C2 elevation
  interpolant.
- Trackgen: `bake_track`: the 3D heartline `Track` from the plan curve and the elevation
  profile, resampled uniformly in arc length `s`, with a closed rotation-minimizing "up" frame,
  the bank as a pure roll on top, and zones and markers converted from `sh` to `s`.
- Trackgen: physics-derived banking (`solve_banking`): zero-lateral bank from simulated speeds,
  negative-g fill, smoothing, roll-rate clamp and authored overrides, iterated to convergence;
  `bank_function` hands the result to `bake_track` as a periodic C2 spline. A banking lap that
  stalls (a hill the train can't clear) fails with `STALL at s=…` instead of a 600 s timeout.
- Trackgen: `build_track_from_text`, the whole build chain on in-memory OSM and profile text (no
  file I/O), shared by `trackbuild` and `calibrate`. `validate_profile` rejects a malformed
  profile before the plan fit.
- Tools: `trackbuild --osm <geojson> --profile <json> --out <file.trk> [--report]` bakes the
  track and publishes it atomically (staged, fsynced, renamed).
- Build: the default build bakes `build/<preset>/ride-of-steel.trk` with `trackbuild`, re-baking
  when the profile, the OSM export or the tool changes; `tools_tests` reads it.
- Core: `StallDetector`, the stall rule (`v ≤ 0` for over 0.5 s with no Chain, TireDrive or
  Station zone acting) shared by the calibrate ride and the banking lap.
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

### Fixed

- Ride of Steel: leveled the rails across the final brake run and station, and moved the tight
  turn past the platform. The brakes slow the train before the station tires bring all eight
  cars to rest on the platform.

### Changed

- Data: the Ride of Steel elevation profile is reshaped to meet the physics invariants: a
  curvature-limited first drop and pull-out, free-fall-shaped hill crests, graded valleys, a
  climbing helix-2 exit into a slow elevated finale and a descending first brake run, and a lift
  incline that starts at the chain. The lift-feed tire drive runs at chain speed.
- Data: calibrated the Ride of Steel profile against the POV timeline:
  - The finale helix is low: about 3 to 15 m, where the interim profile had a 38 m plateau.
  - The twisted hill (24 m) sits on the S-bend, followed by a small hop and the brakes. The
    first brake zone (`sh` 1244–1262) descends about 5.4 m, from 6.9 m to 1.5 m; the second
    eases onto the level 1.1 m station grade.
  - Hill 2 is 55 m and hill 3 is 33 m.
  - The chain's setpoint is 3.4 m/s. Its proportional law droops under the lift's load, so the
    train actually climbs at about 3.18 m/s, for 43 s on the lift.
  - The train uses `mu_r` 0.0125, `cda` 1.5 m² and an 850 kg empty car.

  Every marker is within 1.5 s of the video. CI now runs `calibrate --gates`.
- Spec: the `mu_r` range is now [0.002, 0.015], sourced from rolling resistance of polyurethane
  coaster wheels on steel (0.010–0.017, US patent 6,598,919, medium confidence). It replaces an
  unsourced 0.006 cap. The profile loader accepts the new range.
- Tools: `calibrate --gates` gates C3–C5 only. C2 (top speed) is reported but not gated until
  better energy-loss data exists, because with the sourced losses a 62.5 m drop loses only about
  2% of its energy to rolling resistance and drag, not the 13% that 73 mph implies.
- Tools: `calibrate` takes `--osm` and `--profile` and builds the track in-process (ruling
  FR-calib); `--trk` is removed, so a stale baked track can't be scored against a newer profile.
- Tools: `C9-zones`, the rider-g step while a force zone acts, is a hard check with the same
  0.5 g bound as C9 (ruling FR-P5).
- Trackgen: `train.gravity` in `profile.json` must be standard gravity, 9.80665 m/s², or omitted
  (ruling FR-gravity); it is no longer a calibration input.
- Build: the test presets run ctest with 4 parallel jobs, and the Ride of Steel build checks
  share one build per test process, to keep the ASan CI leg well inside its time limit.
- Core: brake zones act like eddy-current brakes. They oppose motion in either direction, slow
  a train rolling backward, and never push.
- Core: stricter input validation:
  - zone gain is capped at 100 s⁻¹ to keep RK4 stable
  - brake, chain and station target speeds must be non-negative
  - zone kinds must be in range
  - car and rider masses must be finite and non-negative
- Core: `Simulator::step()` leaves the state unchanged if its acceleration solve fails, and a
  non-finite iterate is reported separately from friction non-convergence.
