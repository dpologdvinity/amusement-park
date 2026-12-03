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

### Changed

- Core: brake zones act like eddy-current brakes. They oppose motion in either direction, slow
  a train rolling backward, and never push.
- Core: stricter input validation:
  - zone gain is capped at 100 s⁻¹ to keep RK4 stable
  - brake, chain and station target speeds must be non-negative
  - zone kinds must be in range
  - car and rider masses must be finite and non-negative
- Core: `Simulator::step()` leaves the state unchanged if its acceleration solve fails, and a
  non-finite iterate is reported separately from friction non-convergence.
