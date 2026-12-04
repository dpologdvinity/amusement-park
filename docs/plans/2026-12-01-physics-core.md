# Ride of Steel Physics Core: Implementation Plan (Plan A of 2)

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a headless C++20 coaster simulator that runs a fully physical front-seat ride of Superman: Ride of Steel from dispatch back to the station, calibrated against the POV video.

**Architecture:** `core/` is a pure C++ library: a sampled track evaluated with quintic Hermite interpolation, a 1-DOF Lagrangian train integrated with RK4 at 1 kHz, and rider g-forces. It does no file I/O, so Plan B can compile it to WASM. `trackgen/` is a native library that turns the OSM plan view and an authored `profile.json` into a baked, banked track. Two CLIs (`trackbuild`, `calibrate`) wrap them. Plan B (WASM + Three.js frontend) is written after this plan lands, against the `core/` API produced here.

**Tech Stack:** C++20, CMake ≥ 3.25 + Ninja, doctest 2.4.11 (vendored), nlohmann/json 3.11.3 (vendored, trackgen/tools only), clang-format, clang-tidy, cppcheck, GitHub Actions.

**Spec:** `docs/specs/2026-12-01-ride-of-steel-simulator-design.md`. Research inputs: `docs/research/ride-stats.md`, `docs/research/pov-timeline.md`, `docs/research/osm-track.geojson`.

## Global Constraints

- Physics/motion code in C++20. `core/` has **no third-party runtime dependencies** and no file or stream I/O. It may use the standard library.
- Coordinates: metres, seconds, kg. `x` = east, `y` = north, `z` = up. Gravity `g = 9.80665 m/s²` acting along `−z`.
- `s` = 3D arc length along the **heartline** (the riders' chest path), measured from the lift crest and increasing in the direction of travel. `sh` = horizontal arc length along the fitted plan curve, also starting at the lift crest. Track loops are closed: `s ∈ [0, L)` wraps.
- The heartline sits `h = 1.1 m` above the rail. Profile `z` values are **heartline** heights above the station rail level, so the station heartline is `z = 1.1`.
- Fixed anchors: lift crest rail 63.4 m (heartline 64.5), drop 62.5 m (drop-bottom heartline 2.0), max drop angle 68°.
- Integrator: fixed `dt = 0.001 s`, RK4, deterministic.
- Parameter ranges that calibration must not leave: `mu_r ∈ [0.002, 0.015]`, `cda ∈ [1.0, 2.0] m²`. The `mu_r` cap was widened from an unsourced 0.006 by ruling T12-mu. The new value is sourced: polyurethane coaster wheels on steel have a rolling resistance of 0.010–0.017 of the load, per US patent 6,598,919 (medium confidence). Car mass 850 kg empty plus 4 × 75 kg riders, with empty mass tunable within [700, 1000] kg.
- Anti-goal: no forces, speed overrides or keyframes added to hit timing. Timing comes only from geometry and the parameters within their ranges.
- Conflict priority (owner): physics > video > map (spec section 7).
- Repo rules: Conventional Commits; every file gets a header docstring; no absolute home paths in any file; POV footage stays in gitignored `docs/research/raw/`.

## Review Focus

1. **Helix self-crossings:** the 540° and 500° helices cross themselves in plan view (OSM tags them `layer` 1/2). Expect the heartline at every plan crossing to have ≥ 6.0 m of vertical separation so the train doesn't pass through its own track. Test in Task 7.
2. **Train stalls on an edited profile:** during calibration a hill can be made too tall. Expect `calibrate` to report `STALL at s=…` and exit non-zero, never loop forever. It caps simulated time at 600 s. Test in Task 11.
3. **Cars behind the lead car wrapping past s = 0:** expect car *i* at `s − d_i < 0` to evaluate at `L + s − d_i`, with the energy and forces continuous across the wrap. Test in Task 3.
4. **Negative-g crests in the banking solver:** where the felt force points out of the seat, the zero-lateral bank is undefined. Expect the bank to hold its smoothed neighbour value and never flip by ~180°. Test in Task 9.
5. **Implicit friction iteration failing to converge:** expect a `std::runtime_error` naming `s` and the iteration count, never silently using an unconverged `s̈`. Test in Task 4. (As built, `N` doesn't depend on `s̈` because the `p'·s̈` term cancels in the projection, so the guard is tested directly through `solve_implicit` with a map that diverges.)

---

## File Structure

```
CMakeLists.txt                     top level: options, subdirs, ctest; track bake custom command (planned, Task 8)
CMakePresets.json                  presets: native-debug, native-release, native-asan, native-coverage
.clang-format, .clang-tidy         style + lint config
third_party/doctest/doctest.h      vendored
third_party/nlohmann/json.hpp      vendored
core/
  CMakeLists.txt
  include/coaster/vec3.hpp         Vec3 + ops (header-only)
  include/coaster/hermite.hpp      quintic Hermite basis (header-only)
  include/coaster/track.hpp        TrackSample, TrackPoint, Track
  include/coaster/zones.hpp        ZoneKind, Zone, Marker, validate_zone(), validate_marker()
  include/coaster/implicit.hpp     solve_implicit(): implicit friction iteration (header-only)
  include/coaster/baked.hpp        BakedTrack + byte (de)serialization
  include/coaster/train.hpp        TrainParams
  include/coaster/rider.hpp        RiderG, rider_g()
  include/coaster/sim.hpp          Simulator
  src/track.cpp  src/zones.cpp  src/baked.cpp  src/rider.cpp  src/sim.cpp
trackgen/
  CMakeLists.txt
  include/trackgen/osm.hpp         PlanPoint, load_osm_plan()
  include/trackgen/plan.hpp        PlanCurve, fit_plan(), find_plan_crossings()
  include/trackgen/profile.hpp     Profile, load_profile(), Elevation
  include/trackgen/bake.hpp        bake_track()
  include/trackgen/banking.hpp     solve_banking()
  src/osm.cpp src/plan.cpp src/profile.cpp src/bake.cpp src/banking.cpp
tools/trackbuild/main.cpp
tools/calibrate/main.cpp  tools/calibrate/scorecard.hpp/.cpp
data/ride-of-steel/profile.json
tests/
  CMakeLists.txt
  support/test_tracks.hpp/.cpp     analytic test tracks (line, incline, circle, helix, parabola)
  core/test_*.cpp  trackgen/test_*.cpp  tools/test_*.cpp   (core: test_vec3, test_track, test_baked,
                                   test_sim_gravity, test_sim_dissipation, test_sim_zones, test_rider)
.github/workflows/ci.yml
ARCHITECTURE.md  CONTRIBUTING.md
```

---

### Task 1: Build skeleton, Vec3, CI

**Files:**
- Create: `CMakeLists.txt`, `CMakePresets.json`, `.clang-format` (LLVM base, 4-space indent, 100 cols), `.clang-tidy` (`bugprone-*, cppcoreguidelines-*, modernize-*, performance-*, readability-*`, minus `readability-magic-numbers`, `cppcoreguidelines-avoid-magic-numbers`, `modernize-use-trailing-return-type`; `WarningsAsErrors: '*'`), `third_party/doctest/doctest.h`, `third_party/nlohmann/json.hpp`, `core/CMakeLists.txt`, `core/include/coaster/vec3.hpp`, `tests/CMakeLists.txt`, `tests/core/test_vec3.cpp`, `.github/workflows/ci.yml`, `ARCHITECTURE.md`, `CONTRIBUTING.md`
- Modify: `README.md` (build/test quickstart)

**Interfaces:**
- Produces: `struct coaster::Vec3 { double x, y, z; }` with `+ - (unary -) * / (scalar)`, `+= -=`, `dot(a,b)`, `cross(a,b)`, `norm(a)`, `normalized(a)` (throws `std::domain_error` on zero length). CMake targets: `coaster_core` (static lib), `coaster_tests` (doctest executable, registered with ctest by test-case discovery via `doctest_discover_tests` from `third_party/doctest/doctest.cmake`, or one `add_test` per suite).
- Compiler flags for all targets: `-Wall -Wextra -Wpedantic -Werror -Wconversion -Wshadow`.

- [ ] **Step 1: Write failing tests** in `tests/core/test_vec3.cpp`: `cross({1,0,0},{0,1,0}) == {0,0,1}`; `dot({1,2,3},{4,5,6}) == 32`; `norm({3,4,0}) == 5`; `normalized({0,0,2}) == {0,0,1}`; `CHECK_THROWS_AS(normalized({0,0,0}), std::domain_error)`.
- [ ] **Step 2:** `cmake --preset native-debug && cmake --build --preset native-debug`. Expected: compile FAIL (`vec3.hpp` missing).
- [ ] **Step 3: Implement** `core/include/coaster/vec3.hpp`, header-only, `constexpr` where possible.
- [ ] **Step 4:** `ctest --preset native-debug --output-on-failure`. Expected: all pass.
- [ ] **Step 5: CI** `.github/workflows/ci.yml`: triggers on push and PR to `master`; one job on `ubuntu-24.04`. Steps: `actions/checkout@v4`, install `ninja-build clang clang-tidy cppcheck`, `ccache` via `hendrikmuhs/ccache-action@v1.2`, configure/build/test with preset `native-release`, `clang-format --dry-run --Werror` over `core trackgen tools tests`, `cppcheck --enable=warning,performance --error-exitcode=1 core trackgen tools`, `run-clang-tidy -p build/native-release core trackgen tools`. Pin every action version and add `permissions: contents: read`. Run `actionlint` and `zizmor` locally on the workflow; both must be clean.
- [ ] **Step 6: Docs.** Write `ARCHITECTURE.md` (spec section 6 component table and data-flow diagram, plus the module boundary rule "core has no I/O") and `CONTRIBUTING.md` (presets, test, format and lint commands, Conventional Commits, `master` branch). Add a build quickstart to `README.md` and the CI badge `![CI](https://github.com/dpologdvinity/amusement-park/actions/workflows/ci.yml/badge.svg)`.
- [ ] **Step 7: Commit** `chore: add CMake skeleton, Vec3, and CI`. Push, then check `gh run watch --exit-status` is green.

### Task 2: Open research. Frame-accurate POV re-check (parallel with Tasks 3–9)

No code. Hard wall-time cap: **30 minutes**. At the cap, write whatever you have and stop.

**Files:** Modify `docs/research/pov-timeline.md` (append section `## Frame-accurate re-check (5 fps)`).

- [ ] **Step 1:** Extract 5 fps frames for 105–180 s of the video in `docs/research/raw/` into `docs/research/raw/f5/` with `ffmpeg -ss 105 -to 180 -i <video> -vf fps=5,scale=640:-1 docs/research/raw/f5/f_%04d.jpg`. Build 5×4 tile montages with `ffmpeg -i docs/research/raw/f5/f_%04d.jpg -vf tile=5x4 docs/research/raw/f5/m_%02d.jpg`. Read the montages, not individual frames, except where a question needs one specific frame. Write no custom image-analysis tooling. Run every command in the foreground with `timeout 120`.
- [ ] **Step 2:** Answer spec section 10 questions 1–4, each with timestamps, evidence and a confidence level (high/med/low). Refine to ±0.3 s: lift crest, drop start, drop bottom, every crest, and brakes start.
- [ ] **Step 3: Commit** `docs(research): add frame-accurate POV re-check`.

### Task 3: Track representation and baked format (core)

**Files:**
- Create: `core/include/coaster/hermite.hpp`, `core/include/coaster/track.hpp`, `core/src/track.cpp`, `core/include/coaster/zones.hpp`, `core/include/coaster/baked.hpp`, `core/src/baked.cpp`, `tests/support/test_tracks.hpp`, `tests/support/test_tracks.cpp`, `tests/core/test_track.cpp`, `tests/core/test_baked.cpp`

**Interfaces:**
- Consumes: `Vec3` (Task 1).
- Produces:
  ```cpp
  namespace coaster {
  struct TrackSample { double s; Vec3 pos, d1, d2; Vec3 up, up_d1, up_d2; };
  struct TrackPoint  { Vec3 pos, d1, d2; Vec3 up, up_d1, up_d2; };   // derivatives w.r.t. s
  class Track {
   public:
    Track(std::vector<TrackSample> samples, double length);  // uniform spacing, closed; samples[0].s == 0
    [[nodiscard]] double length() const;
    [[nodiscard]] double spacing() const;
    [[nodiscard]] double wrap(double s) const;                // → [0, length)
    [[nodiscard]] TrackPoint eval(double s) const;            // wraps s first
    [[nodiscard]] const std::vector<TrackSample>& samples() const;
  };
  enum class ZoneKind : std::uint8_t { TireDrive = 1, Chain = 2, Brake = 3, Station = 4 };
  struct Zone   { ZoneKind kind; double s_begin, s_end, target_speed, max_force, gain; };
  struct Marker { std::string name; double s; double target_t_crest; };  // NaN = no target
  struct BakedTrack { Track track; std::vector<Zone> zones; std::vector<Marker> markers; };
  std::vector<std::uint8_t> serialize_baked(const BakedTrack&);
  BakedTrack parse_baked(std::span<const std::uint8_t> bytes);   // throws std::runtime_error
  }
  ```
  Test support: `coaster::test::make_track(std::function<TrackPoint(double s)> f, double length, double ds) -> Track`, with these analytic generators, each returning exact derivatives: `straight(double length)`, `incline(double angle_rad, double length)` (open-ended track; tests never reach the wrap), `flat_circle(double r)` (counter-clockwise, i.e. a left turn), `banked_circle(double r, double bank_rad)`, and `parabola_crest(double v0, double g)` (free-fall arc for speed `v0`).
- Constructor validation: throws `std::invalid_argument` if fewer than 4 samples, if spacing isn't uniform within 1e-9, or if `samples[0].s != 0`.
- `eval`: locate segment `k = floor(s / spacing)` and use quintic Hermite on `(pos,d1,d2)` and on `(up,up_d1,up_d2)` between samples `k` and `(k+1) % n`, with the end of the last segment at `length`. The returned `d1` and `d2` are the derivatives of the interpolant, so they are consistent with `pos`.
- Binary format v1, little-endian: magic `"RTRK"`, `u32 version = 1`, `f64 length`, `u32 n_samples`, then per sample 19 × `f64` (`s`, then pos, d1, d2, up, up_d1, up_d2 as xyz each). Then `u32 n_zones` with zones packed as `u8 kind, f64 s_begin, s_end, target_speed, max_force, gain`. Then `u32 n_markers` with markers packed as `u16 name_len, bytes, f64 s, f64 target`.

- [ ] **Step 1: Failing tests** `test_track.cpp`:
  - `flat_circle(30)` sampled at `ds = 0.25` matches the analytic position at 1,000 random `s` within 1e-6 m, and `d2` within 1e-5.
  - `wrap(-1.0) == length - 1.0` and `eval(length + 0.3).pos ≈ eval(0.3).pos`.
  - `eval` is continuous across `s = 0`: `|eval(1e-9).pos - eval(length - 1e-9).pos| < 1e-6`.
  - The constructor throws on non-uniform spacing.

  `test_baked.cpp`: `parse_baked(serialize_baked(x))` round-trips every field exactly; a bad magic throws `std::runtime_error` whose message contains `"magic"`; truncated input throws.
- [ ] **Step 2:** Run `ctest --preset native-debug -R track|baked`. Expected: FAIL (compile).
- [ ] **Step 3: Implement** per the interfaces above.
- [ ] **Step 4:** Run the tests. Expected: PASS.
- [ ] **Step 5: Commit** `feat(core): add sampled track with quintic Hermite eval and baked format`.

### Task 4: Train dynamics, gravity, friction, drag (core)

**Files:**
- Create: `core/include/coaster/train.hpp`, `core/include/coaster/sim.hpp`, `core/src/sim.cpp`, `tests/core/test_sim_gravity.cpp`, `tests/core/test_sim_dissipation.cpp`

**Interfaces:**
- Consumes: `Track`, `TrackPoint`, `Zone` (Task 3).
- Produces:
  ```cpp
  struct TrainParams {
    int cars = 8; int riders_per_car = 4;
    double car_mass_empty = 850.0, rider_mass = 75.0;
    double car_pitch = 2.5, com_offset = -0.4;     // δ along up from heartline
    double mu_r = 0.004, cda = 1.5, air_density = 1.2, gravity = 9.80665;
    [[nodiscard]] double car_mass() const; [[nodiscard]] double total_mass() const;
  };
  struct Dissipation { bool friction = true, drag = true, zones = true; };
  struct TrainState { double s = 0, v = 0, a = 0, t = 0; int lap = 0; };
  class Simulator {
   public:
    static constexpr double kDt = 0.001;
    Simulator(const Track& track, TrainParams params, std::vector<Zone> zones, double start_s);
    void set_dissipation(Dissipation d);
    void set_velocity(double v);                     // added in Task 4: tests need v0
    void dispatch(); [[nodiscard]] bool dispatched() const;
    void step();  void step_n(int n);
    [[nodiscard]] const TrainState& state() const;
    [[nodiscard]] double mechanical_energy() const;   // ½M(s)v² + Σ mᵢ g zᵢ
    [[nodiscard]] double generalized_mass() const;    // M(s)
    [[nodiscard]] int last_implicit_iterations() const;
    [[nodiscard]] const TrainParams& params() const;
  };
  ```
  `Simulator` keeps a `const Track&`, and the caller keeps the track alive (document this in the header).
- Equations (spec section 6.3). Car *i* (0 = lead) is at `sᵢ = wrap(s − i·car_pitch)`, with `pᵢ = H + δ·up`, `pᵢ' = H' + δ·up'`, `pᵢ'' = H'' + δ·up''`:
  - `M = Σ mᵢ|pᵢ'|²` and `M' = Σ 2mᵢ (pᵢ'·pᵢ'')`.
  - `Q_grav = Σ mᵢ (0,0,−g)·pᵢ'`.
  - `Nᵢ = |Fᵢ − (Fᵢ·tᵢ)tᵢ|` with `Fᵢ = mᵢ(pᵢ''v² + pᵢ'a − (0,0,−g))` and `tᵢ = normalized(pᵢ')`; then `Q_fric = −sign(v)·μ_r·Σ Nᵢ`. Use `sign(0) = 0`: at rest, friction doesn't drive motion. Static friction is out of scope.
  - `Q_drag = −sign(v)·½ρ·cda·v²`.
  - Solve `a = (Q_grav + Q_fric(a) + Q_drag + Q_zones − ½M'v²)/M` by fixed-point iteration seeded with the previous `a`, until `|Δa| < 1e-9`. If it hasn't converged after 20 iterations, throw `std::runtime_error("implicit friction did not converge at s=<s> after 20 iterations")`.
  - RK4 on `(s, v)`. After each step, wrap `s`. When `s` wraps forward, increment `lap`; when it wraps backward, decrement `lap`.
  - Leave `Q_zones = 0` in this task. Task 5 fills it in.

- [ ] **Step 1: Failing tests** `test_sim_gravity.cpp`, all with `Dissipation{false,false,false}`:
  - On `straight`, `v` stays at 10 m/s for 10 s within 1e-9.
  - On `incline(0.3)` with `com_offset = 0`, `a = −g·sin(0.3)` within 1e-9.
  - On `banked_circle(40, 0.6)` tilted 10° (add a test generator `tilted_circle(r, tilt)` if needed), starting at 15 m/s for 120 s, the relative energy drift is `|E−E0|/E0 < 1e-6`.
  - **Wrap (Review Focus 3):** with lead `s = 1.0` on `flat_circle(30)`, all 8 cars evaluate with no throw, `M` is continuous as the lead crosses `s = 0` (`|ΔM|/M < 1e-6` across one step), and the energy test passes across the wrap.

  `test_sim_dissipation.cpp`:
  - On `straight`, friction only, `v0 = 10`: `a = −μ_r·g` within 1e-6.
  - On `straight`, drag only, `v0 = 30`: `a = −½ρ·cda·900/total_mass` within 1e-6.
  - On `flat_circle(30)`, friction only, with `com_offset = 0` and `v = 20`: `a = −μ_r·√(g² + (v²/r)²)` within 1e-6, which exercises the implicit `N`.
  - **Review Focus 5:** ~~`mu_r = 50` on `flat_circle(5)` at `v = 30` throws~~. As built, this case converges, because `N` doesn't depend on `a`. It now checks the closed form instead. The throw (`"did not converge"`, `s=`, `after 20 iterations`) is tested through `solve_implicit` (`coaster/implicit.hpp`) with a map that diverges.
  - With dissipation on, energy decreases monotonically on `banked_circle`.
- [ ] **Step 2:** Run with `-R sim_`. Expected: FAIL.
- [ ] **Step 3: Implement** in `core/src/sim.cpp`.
- [ ] **Step 4:** Run the tests. Expected: PASS.
- [ ] **Step 5: Commit** `feat(core): add 1-DOF Lagrangian train with implicit friction and drag`.

### Task 5: Force zones, dispatch, station stop (core)

**Files:**
- Modify: `core/src/sim.cpp`, `core/include/coaster/sim.hpp`
- Create: `tests/core/test_sim_zones.cpp`

**Interfaces:**
- Consumes: `Zone`, `Simulator` (Tasks 3–4).
- Produces: `Simulator::stopped_in_station() const -> bool`, true when `lap ≥ 1`, the lead car is in a `Station` zone, and `|v| < 0.01` has held for ≥ 1.0 s. Also `Simulator::active_zone_kinds() const -> std::uint8_t`, a bitmask `1 << kind` used by later HUD and calibration code.
- Zone force `F = clamp(gain·total_mass·(target − v), lo, hi)·w`, added to `Q_zones`, where `w` and the bounds depend on the kind (`Brake` uses the speed-magnitude form below the table):

  | Kind | Weight `w` | `lo` | `hi` | Target |
  |---|---|---|---|---|
  | `Chain` | 1 if any car is in the zone, else 0 | 0 | `max_force` | `target_speed` |
  | `TireDrive` | fraction of cars in the zone | `−max_force` | `max_force` | `target_speed` |
  | `Brake` | fraction of cars in the zone | see below | see below | `target_speed` |
  | `Station` | 1 if the lead car is in the zone | `−max_force` | `max_force` | `target_speed` when `dispatched && lap == 0`, else 0 |

  `Chain` can only push, which gives anti-rollback. `Brake` is eddy-current style: `F = −sign(v)·clamp(gain·total_mass·(|v| − target), 0, max_force)·w`. It opposes the motion in either direction, never pushes, and is zero once `|v| ≤ target`, so it also slows a train that rolls backward. `validate_zone` requires `target_speed ≥ 0` for `Brake`, `Chain` and `Station` (a negative target makes the brake force jump at `v = 0`, lets a chain roll the train back, and makes a station drive it backward); only `TireDrive` may have a negative target.

- [ ] **Step 1: Failing tests** `test_sim_zones.cpp`:
  - On `incline(0.49)` (28°) with a chain zone over the whole length (`target 3.3`, `gain 20`, `max_force 120000`), starting at rest, `v` stays within `3.3 ± 0.25` after 3 s and `v ≥ −0.01` throughout.
  - With the same chain and `v0 = 6`, the chain force is 0: `a` equals the gravity-only value.
  - On `straight` with a full-length brake zone (`target 4`, `gain 3`, `max_force = 0.6·g·total_mass`) and `v0 = 30`, `v` never goes below `4 − 1e-6` and reaches `< 4.1` within 10 s.
  - The same brake does not push a train slower than its target (`a = 0` at `v = ±2`), and with `target 0` and `v0 = −5` it decelerates the backward motion monotonically without reversing it.
  - Station cycle on `flat_circle(40)`:
    - Set up a station zone (`target 1.5`, `gain 2`, `max_force 20000`) on `[0, 30)`, a tire drive (`target 8`) on `[30, 200)`, and a brake to 1.5 on `[200, L)`.
    - Undispatched for 10 s: `v` stays 0.
    - After `dispatch()`, the train eventually gets `stopped_in_station() == true` with `lap == 1`, within 300 s.
- [ ] **Step 2:** Run with `-R zones`. Expected: FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4:** Run the tests. Expected: PASS, and all earlier tests still pass.
- [ ] **Step 5: Commit** `feat(core): add chain, tire drive, brake, and station zones`.

### Task 6: Rider g-forces (core)

**Files:** Create `core/include/coaster/rider.hpp`, `core/src/rider.cpp`, `tests/core/test_rider.cpp`. Modify `sim.hpp/.cpp` to add `Simulator::rider_g() const -> RiderG` at the lead car's heartline.

**Interfaces:**
- Produces:
  ```cpp
  struct RiderG { double vertical, lateral, longitudinal; };
  RiderG rider_g(const TrackPoint& p, double v, double a, double gravity);
  ```
  Use `f = (p.d2·v² + p.d1·a + (0,0,g)) / g`, `t = normalized(p.d1)`, `left = cross(up, t)`, and set `vertical = f·up`, `lateral = f·left`, `longitudinal = f·t`. These are the forces the seat applies, in g:
  - **vertical:** +1 at rest on level track.
  - **lateral:** positive when the seat pushes the rider left, so the rider feels thrown right.
  - **longitudinal:** positive when the rider is pressed back while accelerating.

  Document these conventions in the header.

- [ ] **Step 1: Failing tests:**
  - At rest on `straight`: `(1, 0, 0)` within 1e-12.
  - On `flat_circle(30)`, `v = 15`, `a = 0`: `vertical = 1` and `lateral = +225/(30g)` within 1e-6. The circle turns left, so the lateral value is positive.
  - On `banked_circle(30, atan(225/(30g)))`, `v = 15`: `|lateral| < 1e-6` and `vertical = √(1 + (225/(30g))²)` within 1e-6.
  - On `parabola_crest(12, g)` at speed 12 near the apex: `|vertical| < 1e-4`.
  - `a = 2` on `straight`: `longitudinal = 2/g`.
- [ ] **Step 2:** Run. Expected: FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4:** Run. Expected: PASS.
- [ ] **Step 5: Commit** `feat(core): add rider g-force computation`.

### Task 7: OSM plan loading, G2 plan fit, profile (trackgen)

**Files:**
- Create: `trackgen/CMakeLists.txt`, `trackgen/include/trackgen/{osm,plan,profile}.hpp`, `trackgen/src/{osm,plan,profile}.cpp`, `data/ride-of-steel/profile.json`, `tests/trackgen/test_osm_plan.cpp`, `tests/trackgen/test_profile.cpp`

**Interfaces:**
- Produces:
  ```cpp
  namespace coaster::trackgen {
  struct PlanPoint { double x, y; };
  // Uses the LineString feature that has a "node_ids" property; drops a duplicated closing point.
  // Equirectangular projection about the first coordinate (lift crest), R = 6371008.8 m.
  std::vector<PlanPoint> load_osm_plan(std::string_view geojson);
  struct PlanFitOptions { double min_radius = 12.0; double max_deviation = 5.0; };
  class PlanCurve {                // closed, C2 in sh (=> G2), unit horizontal speed
   public:
    [[nodiscard]] double length() const;
    [[nodiscard]] PlanPoint point(double sh) const;     // wraps
    [[nodiscard]] PlanPoint d1(double sh) const;  [[nodiscard]] PlanPoint d2(double sh) const;
    [[nodiscard]] double curvature(double sh) const;    // signed, + = left turn
    [[nodiscard]] double nearest_sh(PlanPoint p) const;
  };
  PlanCurve fit_plan(const std::vector<PlanPoint>& osm, const PlanFitOptions& opt);
  struct Crossing { double sh_a, sh_b; };
  std::vector<Crossing> find_plan_crossings(const PlanCurve&, double sample_step = 0.5);
  struct ElevationKnot { double sh, z, slope, z2; };   // z2 = d²z/dsh², default 0
  struct ZoneSpec { ZoneKind kind; double sh_begin, sh_end, target_speed, max_force, gain; };
  struct MarkerSpec { std::string name; double sh; double target_t_crest; };
  struct BankOverride { double sh_begin, sh_end; std::vector<std::pair<double,double>> sh_bank_deg; };
  struct Profile { std::vector<ElevationKnot> knots; std::vector<ZoneSpec> zones;
                   std::vector<MarkerSpec> markers; std::vector<BankOverride> bank_overrides;
                   TrainParams train; };
  Profile load_profile(std::string_view json, double plan_length);  // throws std::runtime_error
  class Elevation {  // periodic piecewise quintic Hermite through knots (C2)
   public:
    explicit Elevation(std::vector<ElevationKnot> knots, double plan_length);
    [[nodiscard]] double z(double sh) const; [[nodiscard]] double dz(double sh) const;
    [[nodiscard]] double d2z(double sh) const;
  };
  }
  ```
- Fit method is the builder's choice (spec section 11). A periodic smoothing cubic B-spline with local weights works. Where the fit would drop below `min_radius` (the station hairpin), deviation from OSM is allowed. Re-parameterize to horizontal arc length.
- Profile JSON:
  - Top-level keys: `knots`, `zones`, `markers`, `bank_overrides`, and `train`, which holds `TrainParams` fields.
  - Knot `sh` values are relative to the fitted curve's origin, the point nearest the lift crest.
  - The loader rejects, each with a message naming the offending key and index: unsorted or duplicate knot `sh`; any `sh` outside `[0, plan_length)`; `sh_begin ≥ sh_end`; an unknown zone `kind`; and train params outside the ranges in Global Constraints.
- Initial `data/ride-of-steel/profile.json` (all of it is calibrated in Task 12). Knots as `[sh, z, slope, z2]`:
  - **Lift:** `[1360,1.1,0,0]`, `[1395,15.0,0.53,0]`, `[1470,54.9,0.53,0]`, crest `[0,64.5,0,-0.05]`.
  - **First drop:** `[12,62.0,-0.6,0]`, `[32,33.0,-2.475,0]`, bottom `[62,2.0,0,0.025]`.
  - **Pull-out and Hill 2:** `[130,2.5,0,0]`, `[175,25,1.4,0]`, crest `[215,47,0,-0.069]`, `[255,25,-1.4,0]`, `[300,2.5,0,0.02]`.
  - **540° helix (350–677), rising:** `[350,4,0,0]`, `[677,14,0,0]`.
  - **Hill 3:** `[735,3,0,0.02]`, `[770,18,1.0,0]`, crest `[800,30,0,-0.06]`, `[830,18,-1.0,0]`, `[865,4,0,0.02]`.
  - **500° helix (890–1133), rising:** `[890,4,0,0]`, `[1133,12,0,0]`.
  - **Finale hills:** `[1150,10,0,-0.05]`, `[1175,3,0,0]`.
  - **Brakes and station:** `[1195,1.1,0,0]`, `[1300,1.1,0,0]`.

  Zones (`sh`):

  | Kind | sh range | Target speed (m/s) | Gain | Max force (N) |
  |---|---|---|---|---|
  | Brake (final) | 1195–1235 | 4.0 | 3 | 60000 |
  | Brake (transfer) | 1240–1275 | 1.5 | 3 | 60000 |
  | Station | 1280–1315 | 1.5 | 2 | 20000 |
  | TireDrive | 1315–1375 | 2.0 | 3 | 20000 |
  | Chain | 1375–1495 | 3.3 | 20 | 120000 |

  Markers (`name`, `sh`, `t_crest`):

  | Name | sh | t_crest (s) |
  |---|---|---|
  | `lift_crest` | 0 | 0 |
  | `drop_bottom` | 62 | 9.5 |
  | `hill2_crest` | 215 | 16 |
  | `turnaround_begin` | 350 | 24.5 |
  | `turnaround_end` | 677 | 36.5 |
  | `hill3_crest` | 800 | 42 |
  | `finale_begin` | 890 | 45.5 |
  | `finale_end` | 1133 | 59.5 |
  | `brakes_begin` | 1195 | 66.5 |

  These `sh` values come from `ride-stats.md`. Adjust them to the fitted curve and record the changes in the commit message.

- [ ] **Step 1: Failing tests** `test_osm_plan.cpp`, using the real `docs/research/osm-track.geojson` (pass the path through a CMake `target_compile_definitions(… REPO_ROOT="${CMAKE_SOURCE_DIR}")`):
  - 95 or 96 points, depending on the closing duplicate, with the first point at `(0,0)`.
  - Fitted length is `1502 ± 30` m.
  - Deviation of every OSM point from the curve is ≤ 5 m, except within 40 m of the hairpin at OSM `sh ≈ 1320–1337`.
  - `min |radius| ≥ 12` m everywhere.
  - Curvature continuity: max `|Δκ|` between consecutive 0.25 m samples < 0.002 m⁻¹.
  - Total turning over `sh ∈ [350, 677]` is −540° ± 30° (right), and over `[890, 1133]` it is +500° ± 30° (left).
  - `find_plan_crossings` returns ≥ 2 crossings, inside the helix ranges.

  `test_profile.cpp`:
  - `Elevation` hits every knot's `z`, `slope` and `z2` exactly, and `d2z` is continuous (max jump at the knots < 1e-9).
  - The repository profile loads.
  - `z(0) = 64.5`; min `z` over `[40, 90]` = 2.0 ± 0.3; max `atan(|dz|)` over `[0, 62]` = 68° ± 1°.
  - **Review Focus 1:** at every crossing, `|z(sh_a) − z(sh_b)| ≥ 6.0`.
  - Each malformed-profile case listed above throws, with the key name in `what()`.
- [ ] **Step 2:** Run with `-R trackgen`. Expected: FAIL.
- [ ] **Step 3: Implement.** Tune the initial helix knots until the clearance test passes, because it may not with the starting values.
- [ ] **Step 4:** Run. Expected: PASS.
- [ ] **Step 5: Commit** `feat(trackgen): load OSM plan, fit G2 plan curve, load elevation profile`.

### Task 8: Bake 3D heartline track (trackgen)

**Files:** Create `trackgen/include/trackgen/bake.hpp`, `trackgen/src/bake.cpp`, `tests/trackgen/test_bake.cpp`

**Interfaces:**
- Consumes: `PlanCurve`, `Elevation`, `Profile` (Task 7); `BakedTrack`, `Track`, `Zone`, `Marker` (Task 3).
- Produces: `BakedTrack bake_track(const PlanCurve&, const Profile&, std::function<double(double s)> bank_rad, double ds_max = 0.25);` and `double bake_sh_to_s(const PlanCurve&, const Elevation&, double sh);`.
- Algorithm:
  1. Set `H(sh) = (x(sh), y(sh), z(sh))` and `J = √(1 + z'²)`. Then `H' = H_sh/J` and `H'' = (H_sh,sh·J − H_sh·J_sh)/J³`, where `J_sh = z'z''/J`. All of these are analytic from the plan and elevation splines.
  2. Find `s(sh)` by integrating `J` with adaptive Simpson (tolerance 1e-9). Resample at uniform `ds = L/ceil(L/ds_max)` by inverting `s(sh)` with Newton's method.
  3. On a fine grid (`ds/5`), build a rotation-minimizing frame by the double-reflection method (Wang et al. 2008), seeded with `u0` = world-up projected perpendicular to `T`. Measure the closure twist `Θ` at `s = L` and add `−Θ·s/L` roll.
  4. Set `up = cos φ·u0 + sin φ·(T × u0)` with `φ = bank_rad(s)` plus the closure roll. Compute `up'` and `up''` with 5-point central differences on the fine grid, then downsample.
  5. Convert zones and markers from `sh` to `s`.

- [ ] **Step 1: Failing tests:**
  - **Analytic helix:** a plan circle of `r = 30` with linear `z` rising 8 m per revolution, built with a test-only `PlanCurve` factory `PlanCurve::circle(r)` and an `Elevation` from knots. Check:
    - `|H'| = 1` within 1e-9.
    - Curvature `|H''|` matches the helix analytic value `r/(r² + c²)` (with `c = 8/2π`) within 1e-6.
    - `|up| = 1` within 1e-6 and `up·H' = 0` within 1e-6.
    - Closure: `eval(0).up ≈ eval(L−ε).up` within 1e-6.
  - **Ride of Steel, bank 0:**
    - `L` is 1640 ± 50.
    - Zones are sorted, inside `[0, L)`, and the `Chain` zone ends before `s = L`.
    - `marker("lift_crest").s` < 1.0 or > L − 1.0.
- [ ] **Step 2:** Run. Expected: FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4:** Run. Expected: PASS.
- [ ] **Step 5: Commit** `feat(trackgen): bake arc-length heartline track with RMF frames`.

### Task 9: Physics-derived banking (trackgen)

**Files:** Create `trackgen/include/trackgen/banking.hpp`, `trackgen/src/banking.cpp`, `tests/trackgen/test_banking.cpp`

**Interfaces:**
- Consumes: `bake_track` (Task 8), `Simulator` (Tasks 4–6).
- Produces:
  ```cpp
  struct BankingOptions { double smooth_sigma_m = 8.0; double max_roll_rate_deg_per_m = 2.0;
                          double tol_deg = 0.5; int max_iters = 20; double start_sh = 1300.0; };
  struct BankingResult { std::vector<double> s, bank_rad; int iterations; double max_change_deg; };
  BankingResult solve_banking(const PlanCurve&, const Profile&, const BankingOptions&);
  ```
- Algorithm. Repeat until the max change is below `tol_deg`, or throw `std::runtime_error` after `max_iters`:
  1. Bake with the current bank. Start at 0, or from the bank overrides.
  2. Simulate one lap from the station, starting at `start_sh` and dispatching. Record `v(s)` and `a(s)` for the lead car.
  3. At each `s`, compute `f = H''v² + H'a + (0,0,g)` and project it perpendicular to `T`. With `u0` and `l0 = T × u0` (unbanked frame including the closure roll), the target bank is `φ* = atan2(f·l0, f·u0)`.
  4. **Review Focus 4:** where `f·u0 < 0.2·g`, the target is undefined. Mark those samples and fill them by linear interpolation from defined neighbours. Never use the `atan2` result there.
  5. Unwrap `φ*`, apply the bank overrides (which replace the solved bank inside their range, blended with a 10 m cosine ramp), smooth with a Gaussian of width `smooth_sigma_m`, then clamp the roll rate.
- [ ] **Step 1: Failing tests:**
  - **Constant-speed flat circle**, using a test-only profile with a flat plan circle `r = 40`, constant `z`, and a full-length `TireDrive` holding 20 m/s (`gain` 50): the solved bank is `atan(400/(40g))` within 0.5°, and the lateral `|g| < 0.02`.
  - **Crest with forced negative g:** a parabola crest steeper than free fall at the speed through it, so `f·u0 < 0`. The bank over the crest stays within ±5° of its neighbours, with no ~180° flip.
  - **Override:** a 180° twist override over 40 m is honoured within 1° at its midpoint.
  - The roll rate never exceeds `max_roll_rate_deg_per_m + 0.01`.
- [ ] **Step 2:** Run. Expected: FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4:** Run. Expected: PASS.
- [ ] **Step 5: Commit** `feat(trackgen): solve zero-lateral banking from simulated speeds`.

### Task 10: `trackbuild` CLI and build-time bake

**Files:** Create `tools/trackbuild/main.cpp`. Modify `CMakeLists.txt`, `tests/CMakeLists.txt`, `README.md`.

**Interfaces:**
- CLI: `trackbuild --osm <geojson> --profile <json> --out <file.trk> [--report]`. Exit code 0 on success. On a usage or validation error, print one line to stderr and exit with 2. `--report` prints the length, sample count, banking iterations, max bank (deg), and each zone and marker with its `s`.
- CMake: `add_custom_command(OUTPUT ${CMAKE_BINARY_DIR}/ride-of-steel.trk …)` depending on the profile, the geojson and the `trackbuild` target, plus the custom target `ride_of_steel_trk` (ALL). Tests that need the real track get `RIDE_TRK_PATH` via a compile definition and `add_dependencies`.

- [ ] **Step 1: Failing test** `tests/tools/test_trackbuild.cpp`: `parse_baked` on the file at `RIDE_TRK_PATH` succeeds; `L` is 1640 ± 50; there are exactly 5 zones and 9 markers.
- [ ] **Step 2:** Build and run. Expected: FAIL (no target).
- [ ] **Step 3: Implement.**
- [ ] **Step 4:** Run. Expected: PASS. `./build/native-release/tools/trackbuild/trackbuild --osm docs/research/osm-track.geojson --profile data/ride-of-steel/profile.json --out /tmp/r.trk --report` prints the report.
- [ ] **Step 5:** Add the "Build the track" commands to `README.md`. **Commit** `feat(tools): add trackbuild CLI and build-time track bake`.

### Task 11: `calibrate` CLI, scorecard, physics invariants in CI

**Files:** Create `tools/calibrate/main.cpp`, `tools/calibrate/scorecard.hpp`, `tools/calibrate/scorecard.cpp`, `tests/tools/test_scorecard.cpp`, `tests/tools/test_ride_invariants.cpp`.

**Interfaces:**
- Produces:
  ```cpp
  struct RideRun { bool completed; std::string failure;    // "STALL at s=…", "TIMEOUT", "EXCEPTION: …"
                   double chain_seconds, max_speed, length;
                   double max_vertical_g, min_vertical_g, max_sustained_lateral_g, max_g_step;
                   double energy_drift_conservative;                       // separate run, dissipation off
                   std::vector<std::pair<std::string,double>> marker_t_crest; };  // measured
  RideRun run_ride(const BakedTrack&, const TrainParams&, double max_sim_seconds = 600.0);
  struct Check { std::string id; bool hard; bool pass; std::string detail; };
  std::vector<Check> score(const RideRun&, const BakedTrack&, bool calibration_gates);
  ```
- `run_ride`: start with the lead car at the `Station` zone midpoint and dispatch. Step until `stopped_in_station()`.
  - Record the marker pass times as the moment the lead `s` crosses each marker, with `t_crest` relative to `lift_crest`.
  - **Stall** (Review Focus 2): `v ≤ 0` for more than 0.5 s while no `Chain`, `TireDrive` or `Station` zone is active. This sets `completed = false` with failure `"STALL at s=<s>"`.
  - The **sustained lateral** g is the max of `|lateral|` after a 0.5 s moving average.
  - `max_g_step` is the largest change in any g component between consecutive 1 ms steps.
  - The **conservative drift** run: on the same track with all dissipation off and `v0 = 5` at `lift_crest`, run 1 lap and return `|E_end − E_0| / E_0`.
- Checks map to the spec's section 8 criteria:
  - **C1, C7–C10 are always hard:** drift < 1e-3; vertical g ≤ 4.5 and ≥ −1.0; sustained lateral g ≤ 0.3; g step ≤ 0.5; and `completed`.
  - **C7 airtime is soft:** every `*_crest` marker except `lift_crest` has min vertical g < 0.3.
  - **C2–C5 are hard only when `calibration_gates` is set:** max speed 73 ± 2 mph; chain 43 ± 2 s; each marker within ±2 s of its target; `L` 1640 ± 50.
  - **C6 (OSM deviation)** is checked in the Task 7 tests, not here.
- CLI: `calibrate --trk <file> --profile <json> [--gates]` prints the table `id | hard | PASS/FAIL | detail` and then the marker timeline (measured vs. target vs. delta). It exits 1 if any hard check fails.
- `--gates` is off until Task 12 turns it on in CI.

- [ ] **Step 1: Failing tests:**
  - `test_scorecard.cpp`, on synthetic `RideRun` values:
    - each hard check fails at its boundary plus epsilon;
    - with `calibration_gates = false`, a bad timeline leaves every hard check passing;
    - with `true`, the same timeline fails.
  - **Review Focus 2:** run on a profile whose Hill 2 crest is raised to 70 m. Expect `completed == false` with a `failure` starting `"STALL"`, finishing in under 30 s of wall time.
  - `test_ride_invariants.cpp`: on the real track, every always-hard check (C1, C7–C10) passes.
- [ ] **Step 2:** Run. Expected: FAIL.
- [ ] **Step 3: Implement.** If the C7–C9 invariants fail on the initial profile, fix the **geometry** in `profile.json`: knot slopes and `z2`, helix rise, `smooth_sigma_m`. Never loosen a check.
- [ ] **Step 4:** Run. Expected: PASS. Add a CI step that runs `calibrate --trk build/native-release/ride-of-steel.trk --profile data/ride-of-steel/profile.json` without `--gates`, so the scorecard prints in the logs.
- [ ] **Step 5: Commit** `feat(tools): add calibrate CLI and ride physics invariants`.

### Task 12: Calibration pass

Requires Task 2's findings. Model: opus, high effort (judgement-heavy).

**Files:** Modify `data/ride-of-steel/profile.json` and `.github/workflows/ci.yml`. Create `docs/research/calibration-report.md`. Modify `CHANGELOG.md`.

- [ ] **Step 1:** Apply Task 2's answers to the profile: element positions, whether there's a right turn after the drop, helix heights, finale hill count, and the twisted-hill bank override.
- [ ] **Step 2:** Iterate with `calibrate`, following the spec's section 7 order: chain speed, then `mu_r`/`cda`, then hill and helix heights, with banking re-solved every bake.
  - The priority is **physics > video > map**. Plan changes go through PlanFit adjustments: add an optional `plan_overrides` array to the profile (`[{sh_begin, sh_end, offset_m_left}]`, applied as a smooth lateral offset before the fit), with a loader test.
  - Every override goes in the report.
  - The Task 7 deviation test reads the `plan_overrides` ranges and excludes them, so C6 holds everywhere else.
- [ ] **Step 3:** Write `docs/research/calibration-report.md` with:
  - the final parameter values and their ranges;
  - the scorecard output;
  - the marker timeline table;
  - every plan deviation > 5 m, with its size and reason;
  - every target that couldn't be met, with the conflict explained.

  Unmet targets are reported, not forced.
- [ ] **Step 4:** If C2–C5 pass, add `--gates` to the CI calibrate step and to `test_ride_invariants.cpp` (via a `calibration_gates = true` constant). If they don't pass, leave the gates off and list the blockers at the top of the report.
- [ ] **Step 5:** Run the full suite plus format, tidy and cppcheck locally. Update `CHANGELOG.md` under Unreleased. **Commit** `feat(data): calibrate Ride of Steel profile against POV timeline`. Push and confirm CI is green.

---

## Execution notes

- Task 2 runs in parallel with Tasks 3–9. It touches only `docs/research/`.
- Suggested model and effort per task:

  | Task | Model | Effort |
  |---|---|---|
  | 1, 10 | sonnet | medium |
  | 2 | sonnet | medium |
  | 3, 5, 6 | sonnet | medium |
  | 4, 7, 8, 9 | opus | high |
  | 11 | sonnet | medium |
  | 12 | opus | high |

- After Task 12, write **Plan B** (Emscripten build, C ABI over `Simulator`, Vite + TypeScript + Three.js frontend, POV camera, HUD, visual style), based on the finished `core/` API.
