# amusement-park

[![CI](https://github.com/dpologdvinity/amusement-park/actions/workflows/ci.yml/badge.svg?branch=master)](https://github.com/dpologdvinity/amusement-park/actions/workflows/ci.yml)
![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus)

A physics-driven roller coaster simulator. The first ride is a front-seat recreation of
**Superman: Ride of Steel** (Six Flags America, Bowie, MD), with train motion computed by a
real rigid-body physics core written in C/C++ rather than scripted animation.

![First-person view from the top of the lift hill: the track drops away ahead, with the speed and g-force HUD and the minimap](docs/images/ride-pov.png)

> **Status:** the browser ride works end to end (see [Web app](#web-app)). The physics core
> (track, train dynamics, force zones, rider g-forces, track generation and calibration against the
> real ride's timeline) is done and compiled to WebAssembly. See [`docs/specs/`](docs/specs/) for
> the design and [`docs/research/`](docs/research/) for reference data on the real ride.

## Goals

- Ride a faithful recreation of a real coaster from the front seat.
- Speeds, airtime, and g-forces emerge from actual physics (gravity, friction, drag).
- Track first; park surroundings come later.

## Build and test

Requires CMake ≥ 3.25, Ninja and a C++20 compiler (gcc or clang).

```sh
cmake --preset native-debug
cmake --build --preset native-debug
ctest --preset native-debug --output-on-failure
```

## Build the track

The default build bakes `build/<preset>/ride-of-steel.trk` from the OSM plan and the elevation
profile (it re-bakes when either file or `trackbuild` changes). To run the tool by hand:

```sh
build/native-debug/tools/trackbuild/trackbuild \
  --osm docs/research/osm-track.geojson --profile data/ride-of-steel/profile.json \
  --out /tmp/r.trk --report
```

`--report` prints the length, sample count, banking grid size, banking iterations, max bank and every zone and
marker with its `s`. Exit code 2 means a usage, I/O or validation error.

## Score a ride

`calibrate` builds the track in-process from the OSM export and the profile (the same
`build_track_from_text` pipeline as `trackbuild`, so the track and the train always come from the
same profile), rides it once from the station and prints the spec's section 8 scorecard
(`id | hard | result | detail`) and the marker timeline (measured vs target time after the lift
crest):

```sh
build/native-release/tools/calibrate/calibrate \
  --osm docs/research/osm-track.geojson --profile data/ride-of-steel/profile.json --gates
```

The physics invariants (C1 energy drift, C7 vertical g, C8 sustained lateral g, C9 and C9-zones g
step, C10 completion) are always hard; `--gates` also makes the calibration targets C3–C5 hard. C2
(top speed) is only reported until better energy-loss data exists: with the sourced losses a
62.5 m drop can't lose the ~13% that 73 mph implies. Exit code 1 means a hard check failed, 2 a
usage, I/O, validation or track-build error (including a profile whose train stalls while the
banking is solved). `--json` prints the scorecard as one JSON document (every check's id, hard,
pass and detail, plus the measured `max_speed_mps`) instead of the table. The same invariants run as
`tools_tests` in `ctest`, and CI prints the scorecard.
The first calibration pass, its scorecard and the targets still out of reach are in
[docs/research/calibration-report.md](docs/research/calibration-report.md).

## Web app

The browser front end (`web/`) runs the C++ physics core compiled to WebAssembly. It needs Node 24,
npm, and the native `trackbuild` and `calibrate` tools (the track is baked natively; `calibrate`
records the top speed the WASM ride is tested against). The first `build:wasm` downloads the
Emscripten SDK pinned in `wasm/EMSDK_VERSION` to `~/.cache/emsdk`.

```sh
cmake --preset native-release
cmake --build --preset native-release --target trackbuild calibrate
cd web
npm ci
npm run build:wasm    # web/src/wasm/generated/coaster.{mjs,wasm}
npm run build:track   # web/public/ride-of-steel.trk and ride-of-steel.expect.json
npm run dev           # the ride, at the URL Vite prints
```

Other scripts: `npm test`, `npm run lint`, `npm run typecheck`, `npm run build`, `npm run e2e`
(Playwright smoke test) and `npm run screenshot` (regenerates `docs/images/ride-pov.png`).

`?warp=<seconds>` (a number greater than 0 and at most 300) is an unsupported debug option: it
dispatches the train and fast-forwards the simulation that long before the first frame (used by
`npm run screenshot`). It only steps the real simulation; it does not change the physics.

Controls (also buttons on screen):

| Key | Action |
|---|---|
| Space | Dispatch the train (or ride again after the ride completes) |
| P | Pause / resume |
| R | Restart in the station |
| C | Toggle first-person and outside camera (drag to orbit, wheel to zoom) |
| H | Show / hide the readouts and minimap |
| F | Toggle the fisheye lens |

See [CONTRIBUTING.md](CONTRIBUTING.md) and [ARCHITECTURE.md](ARCHITECTURE.md).
