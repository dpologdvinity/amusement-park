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

At run time the browser fetches the baked `.trk` and the `.wasm`. Each animation frame, the
fixed-step loop (`web/src/sim/loop.ts`) asks the WASM core for the 1 ms steps the elapsed wall
time covers, reads a snapshot (arc length, speed, g, car poses) after the last two steps and
interpolates between them. The scene poses the train and the camera from that view, the HUD reads
the same view, and the composer renders scene, optional fisheye, then sRGB output. Commands from
keys and buttons only call `reset`/`dispatch` on the sim or toggle view state; physics stays in C++.

## Components

| Component | Language | Responsibility |
|---|---|---|
| `core/` | C++20 library | Track representation, dynamics, rider-force computation. No I/O, no rendering. Builds natively and to WASM. |
| `trackgen/` | C++20 library | Build-time track generation on in-memory text: parses the OSM plan and authored profile, fits the plan curve, solves banking, and bakes the `Track`. `build_track_from_text` runs the whole chain. No file I/O: the CLIs read and write the files. Uses the vendored nlohmann/json. |
| `tools/trackbuild` | C++ CLI (native) | Reads the OSM export and the profile, builds the track with `build_track_from_text`, and publishes the baked `.trk` atomically. The default build runs it to bake `build/<preset>/ride-of-steel.trk`. |
| `tools/calibrate` | C++ CLI (native) | Reads the same two files, builds the track in-process with `build_track_from_text` (never from a `.trk`, so the track and the train come from one profile), rides it headless from the station, and prints the section 8 scorecard and the marker timeline. Exit 0 pass, 1 a hard check failed, 2 usage/validation/build error. |
| `wasm/` | C ABI + Emscripten build | `coaster_api.h`: a plain-C ABI over `core/` (one global ride: load a baked track, reset, dispatch, step, snapshot). `scripts/build-wasm.sh` compiles it to `web/src/wasm/generated/coaster.{mjs,wasm}`. |
| `web/` | TypeScript, Vite, Three.js | Loads the WASM core and the baked track, steps the sim, and renders. `src/sim/` wraps the ABI (`CoasterSim`) and drives the fixed-step loop; `src/scene/` builds the track, supports, train and environment; `src/camera/` has the first-person pose, orbit camera and fisheye pass; `src/ui/` has the ride rules (`controller.ts`), HUD and minimap; `src/app.ts` wires them. `e2e/` is the Playwright smoke test. |

Currently implemented in `core/`: `Vec3`, the sampled closed `Track` (quintic Hermite `eval`, `wrap`),
feature `Zone`s and `Marker`s, the baked-track binary format (`serialize_baked` / `parse_baked`),
and the 1-DOF Lagrangian train (`TrainParams`, `Simulator`: gravity, rolling friction, drag, force zones, dispatch and
station stop, RK4 at 1 kHz, laps), rider g-forces (`RiderG`, `rider_g`, `Simulator::rider_g`),
plus the test/CI skeleton. On return, the station tires drive the train toward its dispatch
position when all cars fit at that position. Their target speed tapers with the remaining
distance. The train's approach and stop still come from the force-limited dynamics.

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
bank converges; `bank_function` turns the result into a periodic C2 spline for `bake_track`.
`build_track_from_text` chains it all on in-memory text (`validate_profile` first, so a malformed
profile fails before the slow fit; then plan overrides, OSM load, fit, `load_profile`,
`solve_banking`, `bake_track`) and returns the baked track with its plan, profile and bank.
A lap that stalls (`StallDetector` in `core/`, shared with `calibrate`) fails the build with
`STALL at s=…`. The rest follows the [physics core plan](docs/plans/2026-12-01-physics-core.md).

## Module boundary rule

**`core/` has no I/O.** No files, streams, or global state, and no third-party runtime
dependencies (the standard library only). Loading and baking happen in `trackgen/` and `tools/`,
which hand `core/` plain in-memory data. Within those, `trackgen/` works on in-memory text too;
only the `tools/` CLIs touch the filesystem. This keeps the core deterministic, unit-testable, and
compilable to WASM unchanged.

## Conventions

Metres, seconds, kg. `x` = east, `y` = north, `z` = up; gravity acts along `-z`.
