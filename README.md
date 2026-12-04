# amusement-park

[![CI](https://github.com/dpologdvinity/amusement-park/actions/workflows/ci.yml/badge.svg?branch=master)](https://github.com/dpologdvinity/amusement-park/actions/workflows/ci.yml)
![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus)

A physics-driven roller coaster simulator. The first ride is a front-seat recreation of
**Superman: Ride of Steel** (Six Flags America, Bowie, MD), with train motion computed by a
real rigid-body physics core written in C/C++ rather than scripted animation.

> **Status:** physics core in progress. The track representation, the train dynamics (gravity,
> friction, drag), the force zones (chain, tire drive, brake, station) and rider g-forces are in
> place. Track generation has started: the OSM plan fit and the elevation profile are done, and
> baking the 3D track is next ([plan](docs/plans/2026-12-01-physics-core.md)). See
> [`docs/specs/`](docs/specs/) for the design and [`docs/research/`](docs/research/) for reference
> data on the real ride.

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

`calibrate` rides the baked track once from the station and prints the spec's section 8 scorecard
(`id | hard | result | detail`) and the marker timeline (measured vs target time after the lift
crest):

```sh
build/native-release/tools/calibrate/calibrate \
  --trk build/native-release/ride-of-steel.trk --profile data/ride-of-steel/profile.json
```

The physics invariants (C1 energy drift, C7 vertical g, C8 sustained lateral g, C9 g step, C10
completion) are always hard; `--gates` also makes the calibration targets C3–C5 hard. C2 (top
speed) is only reported: a 62.5 m drop can't physically lose the ~13% that 73 mph implies. Exit code
1 means a hard check failed, 2 a usage, I/O or validation error. The same invariants run as
`tools_tests` in `ctest`, and CI prints the scorecard.
The first calibration pass, its scorecard and the targets still out of reach are in
[docs/research/calibration-report.md](docs/research/calibration-report.md).

See [CONTRIBUTING.md](CONTRIBUTING.md) and [ARCHITECTURE.md](ARCHITECTURE.md).
