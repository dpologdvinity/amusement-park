# amusement-park

![CI](https://github.com/dpologdvinity/amusement-park/actions/workflows/ci.yml/badge.svg)

A physics-driven roller coaster simulator. The first ride is a front-seat recreation of
**Superman: Ride of Steel** (Six Flags America, Bowie, MD), with train motion computed by a
real rigid-body physics core written in C/C++ rather than scripted animation.

> **Status:** design phase. See [`docs/specs/`](docs/specs/) for the
> design and [`docs/research/`](docs/research/) for reference data on the real ride.

## Goals

- Ride a faithful recreation of a real coaster from the front seat.
- Speeds, airtime, and g-forces emerge from actual physics (gravity, friction, drag).
- Track first; park surroundings come later.

## Build and test

```sh
cmake --preset native-debug
cmake --build --preset native-debug
ctest --preset native-debug --output-on-failure
```

See [CONTRIBUTING.md](CONTRIBUTING.md) and [ARCHITECTURE.md](ARCHITECTURE.md).
