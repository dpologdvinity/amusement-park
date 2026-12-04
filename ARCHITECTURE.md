# Architecture

Full rationale lives in [`docs/specs/2026-12-01-ride-of-steel-simulator-design.md`](docs/specs/2026-12-01-ride-of-steel-simulator-design.md) (section 6). This is the summary.

## Data flow

```
            build time                                     run time (browser)
docs/research/osm-track.geojson ─┐
data/ride-of-steel/profile.json ─┼─► track builder (C++) ─► baked track ─► physics core (C++ → WASM)
  (elevation + feature zones)    ┘    (native CLI)            (binary/JSON)      │ state per step
                                                                                  ▼
                                                              frontend (TypeScript + Three.js)
                                                              renders track, train, camera, HUD
```

## Components

| Component | Language | Responsibility |
|---|---|---|
| `core/` | C++20 library | Track representation, dynamics, rider-force computation. No I/O, no rendering. Builds natively and to WASM. |
| `trackgen/` | C++20 library | Build-time track generation: loads the OSM plan and authored profile, fits the plan curve, solves banking, and bakes the `Track`. All file I/O lives here, never in `core/`. Uses the vendored nlohmann/json. |
| `tools/trackbuild` | C++ CLI (native) | Turns OSM plan + authored profile into a baked, smooth, banked track. |
| `tools/calibrate` | C++ CLI (native) | Runs a full ride headless and prints the element timeline, speeds, and g-forces against the spec targets. |
| `web/` | TypeScript, Vite, Three.js | Loads the WASM core and the baked track, steps the sim, and renders. |

Currently implemented in `core/`: `Vec3`, the sampled closed `Track` (quintic Hermite `eval`, `wrap`),
feature `Zone`s and `Marker`s, the baked-track binary format (`serialize_baked` / `parse_baked`),
and the 1-DOF Lagrangian train (`TrainParams`, `Simulator`: gravity, rolling friction, drag, force zones, dispatch and
station stop, RK4 at 1 kHz, laps), rider g-forces (`RiderG`, `rider_g`, `Simulator::rider_g`),
plus the test/CI skeleton.

Currently implemented in `trackgen/`: `load_osm_plan` (GeoJSON loop, equirectangular projection
about the lift crest); `apply_plan_overrides`, which moves OSM points by the profile's
`plan_overrides` (cosine-ramped lateral offsets keyed by raw OSM arc length, read first with
`load_plan_overrides`) before the fit; `fit_plan` and `PlanCurve`, a closed plan curve parameterized by horizontal
arc length `sh`. The curve is stored as a heading spline: θ(sh) is a periodic cubic B-spline,
position is ∫(cos θ, sin θ), so speed is exactly 1, curvature is C1 and position is C3. It is fitted by
Levenberg–Marquardt with a radius ≥ 12 m cap, smoothing on dκ/dsh, and exact loop closure.
`find_plan_crossings` finds the plan self-crossings. `load_profile` validates `profile.json`, and
`Elevation` is a periodic C2 quintic-Hermite z(sh). `bake_track` combines them into the 3D heartline
`Track`: analytic arc-length derivatives, uniform resampling in `s` (adaptive Simpson arc length,
Newton inversion), a double-reflection rotation-minimizing "up" frame closed by a linear roll that
removes the loop's closure twist, the user bank as a pure roll on top, an orthonormality check on
every sample, and zones and markers converted from `sh` to `s` (`bake_sh_to_s`). `solve_banking`
derives the bank from physics: it simulates a lap from the station, takes the zero-lateral bank
`atan2(f·l0, f·u0)` from the felt force at the simulated speeds, fills negative-g stretches from their
neighbours, unwraps, smooths, clamps the roll rate, applies authored overrides, and re-bakes until the
bank converges; `bank_function` turns the result into a periodic C2 spline for `bake_track`. The rest
follows the [physics core plan](docs/plans/2026-12-01-physics-core.md).

## Module boundary rule

**`core/` has no I/O.** No files, streams, or global state, and no third-party runtime
dependencies (the standard library only). Loading and baking happen in `trackgen/` and `tools/`,
which hand `core/` plain in-memory data. This keeps the core deterministic, unit-testable, and
compilable to WASM unchanged.

## Conventions

Metres, seconds, kg. `x` = east, `y` = north, `z` = up; gravity acts along `-z`.
