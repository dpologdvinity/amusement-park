# Ride of Steel Simulator: Design

Date: 2026-12-01
Status: draft, awaiting owner approval

## 1. Intent

A roller coaster simulator you **ride**, not design. The first and only ride for v1 is a
faithful recreation of **Superman: Ride of Steel** (Six Flags America, Bowie MD, closed
2025-11-02), experienced from the front seat. The reference for "looks right" is the owner's
chosen POV video: Coaster Crusader, "Superman: Ride of Steel (4K Front Seat POV)",
<https://www.youtube.com/watch?v=pQ-EDDlw1R8>.

The point of the project is that **the motion comes from actual physics written in C/C++**.
The train's speed, airtime, and the forces the rider feels must come from integrating the
equations of motion on a 3D track. They must not be keyframed or scripted. The owner left
the frontend choice open.

Supporting research (committed, read before building):

- `docs/research/ride-stats.md`: published stats, train configuration, element order, and plan-view key points.
- `docs/research/osm-track.geojson`: the real track centreline from OpenStreetMap (96 points, closed loop, ordered in direction of travel from the lift crest, horizontal length 1,502 m, ODbL).
- `docs/research/pov-timeline.md`: element-by-element timeline of the POV video, plus visual style notes.

## 2. Goals

1. **Physically real motion.** The C++ core integrates train dynamics from gravity, track
   geometry, rolling friction, aerodynamic drag, the chain lift, drive tires, and brakes. Nothing
   else moves the train.
2. **Recognizably that ride.** The layout follows the real footprint (OSM) and the real element
   sequence. A front-seat ride should hit each element at about the same moment the video does.
3. **Feels right.** The camera is rigidly attached to the front car like the video's action
   cam, so it pitches and rolls with the track. Airtime crests, the steep first drop, and the
   long banked helices read as they do in the video.
4. **Verifiable realism.** Measurable targets (section 8) are checked by automated tests, not
   by eye.

## 3. Non-goals (v1)

- Track editor or user-designed tracks.
- Park surroundings: trees, swamp, buildings, other rides. A flat ground plane and sky only.
  **The architecture must leave room for scenery to be added later without a rewrite.**
- Other coasters.
- VR, multiplayer, mobile-specific UI.
- Sound (my call; good candidate for v2: chain clack, wind, brakes).

## 4. Anti-goals (failure even if it "works")

- Any motion that is animated or keyframed instead of simulated, including "fudge forces" or
  speed overrides added to hit the video timeline. Matching the timeline must come from track
  geometry and physical parameters, never from cheating the dynamics.
- Physics implemented in JavaScript/TypeScript. The frontend only renders state that the C++ core produces.
- Physically implausible forces, such as sustained > 5 g, lateral jerks, or rider g-spikes from
  geometry discontinuities. These are failures even if the ride looks right.

## 5. Constraints

- Physics/motion language: **C++** (owner requirement: C, C++, or assembly). My call: C++20, no
  third-party runtime dependencies in the core.
- Repo: `dpologdvinity/amusement-park` (private), default branch `master`, Conventional Commits.
- POV footage is copyrighted. It stays in gitignored `docs/research/raw/` and is never committed.
- OSM data is ODbL, so the derived track file must carry attribution.

## 6. Architecture (my calls unless marked)

```
            build time                                     run time (browser)
docs/research/osm-track.geojson ─┐
data/ride-of-steel/profile.json ─┼─► track builder (C++) ─► baked track ─► physics core (C++ → WASM)
  (elevation + feature zones)    ┘    (native CLI)            (binary/JSON)      │ state per step
                                                                                  ▼
                                                              frontend (TypeScript + Three.js)
                                                              renders track, train, camera, HUD
```

### 6.1 Components

| Component | Language | Responsibility |
|---|---|---|
| `core/` | C++20 library | Track representation, dynamics, rider-force computation. No I/O, no rendering. Builds natively and to WASM. |
| `tools/trackbuild` | C++ CLI (native) | Turns OSM plan + authored profile into a baked, smooth, banked track. |
| `tools/calibrate` | C++ CLI (native) | Runs a full ride headless and prints the element timeline, speeds, and g-forces against the targets in section 8. |
| `web/` | TypeScript, Vite, Three.js | Loads the WASM core and the baked track, steps the sim, and renders. |

Rationale: the core stays pure C++ with no I/O, so it can be tested natively, run headless for
calibration, and later used by a native frontend without changes. WASM (Emscripten) makes the
ride run in any browser with nothing to install. Emscripten isn't installed yet, so install
`emsdk` per `~/git/AGENTS/TOOLS.md` conventions.

### 6.2 Track model

- **Plan geometry:** project the OSM LineString to local east-north metres, with the origin at
  the lift crest. Fit a smooth curve with **continuous curvature (G2)**, because curvature jumps
  cause g-spikes. Raw OSM points are sparse: long straights have 2–3 nodes and the station
  hairpin's apparent ~5 m radius is unrealistic. The fit may deviate from OSM by up to ~5 m to
  stay smooth, and the hairpin radius is ≥ 12 m.
- **Elevation profile:** an authored file `data/ride-of-steel/profile.json` of control points
  `z(s_h)` keyed by horizontal arc length, interpolated C2-smooth. Fixed anchors: lift crest
  **63.4 m (208 ft)** above station grade (my call; RCDB-MD says 197 ft, while Wikipedia and RCDB-DL say 208 ft), drop
  depth **62.5 m (205 ft)** so the drop bottom rail sits about 0.9 m above station grade, and a
  maximum drop angle of **68°**. Hill heights aren't published. They are authored and then
  tuned (section 7) so the element timing matches the video.
- **Banking is computed by physics, not authored by eye.** This is how real coasters are
  designed: bank each point so that, at the design speed, the net force on the rider's
  heartline has no lateral component. The track builder runs the simulation, computes the
  zero-lateral bank angle from the resulting speed and curvature, smooths it to limit roll rate,
  and iterates until the bank converges. Manual overrides are allowed per zone, for example the
  twisted airtime hill.
- **Feature zones** along the track (also in `profile.json`): station tire drives, lift chain
  (with chain speed), final brake run, and transfer and holding brakes. The core consumes them
  as force elements.
- **Baked output:** sampled every ≤ 0.25 m of 3D arc length `s`. Each sample stores the
  position, the orientation frame (tangent, normal, binormal after banking), curvature, and the
  feature-zone flags. The core interpolates between samples.
- **Frame:** a rotation-minimizing frame along the centreline, rolled by the bank angle. This
  avoids the twist artifacts of a Frenet frame on straights.
- **Heartline geometry (my call, from builder review):** the authored and fitted curve is the
  **heartline**, the path of the riders' chests about `h` ≈ 1.1 m above the rails. Banking rolls
  the track around the heartline, as on real coasters. The rail centreline is derived as
  `rail(s) = H(s) − h·up(s)`. If the track rolled around the rail instead, every bank transition
  would throw the rider sideways by `h·φ''·ṡ²`, which is about 0.4–0.7 g for a 70° bank entry at
  30 m/s and would break criteria 8 and 9.

### 6.3 Dynamics: 1-DOF Lagrangian train

The train is 8 cars coupled along the track. Because the couplings keep the cars at fixed arc
length spacing, the whole train has **one degree of freedom**: the arc position `s` of the lead
car. Car *i* sits at `s - d_i`.

- `s` is arc length along the **heartline** `H(s)` (6.2). Each loaded car's centre of mass sits
  at an offset `δ` (≈ −0.4 m, i.e. slightly below the heartline; tunable) along the track up
  vector: `p_i(s) = H(s - d_i) + δ·up(s - d_i)`. Because of this offset, `|p_i'| ≠ 1`
  **everywhere the track curves or rolls**, not only in banked sections. On every hill and valley,
  `|p'| = |1 − δ·κ_up|`, where `κ_up` is the curvature component along `up`. So the generalized
  mass `M(s) = Σ m_i |p_i'(s)|²` varies with position. The front-row rider point is `H(s)` itself.
- The equation of motion comes from the Lagrangian with generalized forces:
  `M(s)·s̈ + ½·M'(s)·ṡ² = Σ m_i g·p_i'(s) + Q_friction + Q_drag + Q_drive`.
  - `Q_friction = -sign(ṡ) Σ μ_r |N_i|`, where `N_i` is the component of
    `m_i(p̈_i - g)` perpendicular to the tangent. This is the actual wheel load, so friction rises
    in valleys and helices and falls on airtime crests.
  - `Q_drag = -sign(ṡ) ½ ρ C_dA_eff ṡ²` (lead-car frontal area plus a trailing-car factor).
  - `Q_drive`: the lift chain and tire drives act as a velocity servo with a force cap and
    anti-rollback (the chain can only push forward, not hold the train back). Brakes apply a
    speed-dependent retarding force (eddy-current style) toward a target speed.
- **Implicit friction:** `N_i` depends on `p̈_i = p_i''ṡ² + p_i's̈`, which contains `s̈`, so the
  friction term makes the equation of motion implicit in `s̈`. Solve it at every RK4 stage
  evaluation, for example by fixed-point iteration seeded with the previous `s̈` until
  `|Δs̈| < 1e-9`. Add a test that the iteration converges at every sample of the baked track.
  *Implementation note (Task 4):* for point-mass cars the `p_i'·s̈` term of `p̈_i` lies along
  the tangent, so it cancels when `N_i` is projected. With this force model, `N_i` doesn't
  depend on `s̈`, and the iteration converges in at most two passes. The solver and its
  non-convergence guard stay in place for any later `s̈`-dependent term.
- **Integrator:** fixed-step RK4 at 1 kHz, deterministic. The renderer interpolates between
  steps. Required: with friction, drag, and drives off, total mechanical energy drifts by less
  than 0.1% over a full circuit.
- **Rider forces:** the felt g-vector at the front-row rider's heartline is `(p̈_r - g)/|g|`,
  expressed in the car frame as vertical, lateral, and longitudinal components. It is computed
  exactly from the track derivatives as `p̈_r = p_r''·ṡ² + p_r'·s̈`.
- **Parameters** (initial values, to be tuned within plausible physical ranges): car mass
  850 kg empty plus 4 × 75 kg riders, ρ = 1.2 kg/m³, μ_r ≈ 0.002–0.015, `C_dA` ≈ 1.0–2.0 m²,
  heartline `h` ≈ 1.1 m, car pitch ≈ 2.5 m. Each tuned value must stay inside its stated range;
  section 7 explains how.
  The μ_r range was widened on 2026-12-03 from an unsourced 0.002–0.006. Rolling resistance of
  polyurethane coaster wheels on steel is 0.010–0.017 of the load, according to US patent 6,598,919
  (<https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/6598919>). That source is
  medium confidence. The upper bound, 0.015, sits inside that band.

### 6.4 Frontend

- **Default view:** front row, left seat (matches the video), with the camera rigidly attached
  to the lead car frame at chest height. Horizontal FOV ≈ 110° with optional mild fisheye
  (post-process barrel distortion) to match the action-cam look. The blue car nose is visible
  in the lower ~25% of the frame.
- **Secondary view (my call):** an orbit camera that follows the train from outside, useful for
  seeing the whole layout and for debugging.
- **HUD (toggleable):** speed in mph and km/h, plus vertical, lateral, and longitudinal g, with
  a small plan-view minimap showing the train's position.
- **Controls:** dispatch, pause/resume, restart, switch camera. One train only in v1. The real
  ride ran two trains, but only one is needed for the POV experience.
- **Visual style (from POV notes):** main track has salmon-pink tubular rails on a triangular
  truss spine. The lift and station track is maroon ladder-style with a chain trough and a
  catwalk on the right. Supports are light-blue tubular columns, with lattice towers at the lift
  and big hills, on gray concrete piers in the low turns. Cars are blue with black seats, and the
  lead car's nose carries the Superman shield. Supports are generated procedurally from the
  baked track to ground level.
- **Scenery hook:** the scene graph has a separate `environment` layer, currently ground plane
  and sky only, so a later scenery pass can drop in terrain, trees, and buildings keyed to the
  OSM lat/lon origin.
- **Loop:** JS calls `core.step(n)` with a fixed dt from `requestAnimationFrame` using an
  accumulator, reads a flat state struct (s, ṡ, s̈, the frame of each car, and the rider g)
  through WASM memory, and interpolates for display.

## 7. Calibration process

Unknowns: hill heights, exact lift-start position, μ_r, `C_dA`, chain speed, and car mass.
They are fitted against the targets in section 8 with `tools/calibrate`:

1. Chain speed is set from the video: lift travel length divided by about 43 s on the chain.
2. `μ_r` and `C_dA` are tuned, within their ranges, against the timeline. The maximum train
   speed is reported against the published 73 mph but isn't gated. Rolling resistance and drag
   remove only about 2% of the drop energy before the bottom, and the train's centre of mass
   never drops the full 62.5 m. Together these leave the model at about 76 mph, so the 13% loss
   implied by 73 mph can't be reached physically from a 62.5 m drop.
3. Hill heights and helix elevations are tuned until the crest-relative element times match the
   video timeline.
4. Banking is recomputed after every geometry change (6.2), and the loop repeats until it is stable.

Calibration may change **geometry and physical parameters within their stated ranges only**.

**Priority when targets conflict (owner decision, 2026-12-01):**

1. **Physics always wins.** Criteria 1, 7, 8, 9 and 10, the parameter ranges, and the anti-goals are never traded away.
2. **The video wins over the map.** POV timing and look (criteria 2–4, plus the visual
   character of each element, e.g. "low among piers") take priority over the OSM footprint.
   Plan geometry may move more than 5 m from OSM where that's needed to match the video. Each
   such deviation is listed in the calibration report with its size and reason.
3. **The map is the default.** Where the video doesn't constrain the geometry, follow OSM (criterion 6).

If a target still can't be met, report the conflict rather than forcing it.

**CI gating (my call):** physics invariants (criteria 1, 7, 8, 9, 10) are hard gates from day
one. Criterion 9 is scored twice, as the g step with no force zone acting (`C9`, the geometry)
and the g step while a zone acts or engages (`C9-zones`); both gate with the same 0.5 g bound
(ruling FR-P5, 2026-12-03). Calibration targets (2–6) are a printed scorecard until the first
calibration pass is accepted, and become hard gates after that. Criterion 2 is the exception
(ruling T12-C2, 2026-12-03, worded by ruling FR-C2wording). It stays a reported, soft check until
better energy-loss data exists, because with the rolling-resistance and drag data we have, a
62.5 m drop can't physically lose the 13% of energy that 73 mph implies (section 7, step 2).

## 8. Success criteria (automated where marked ✓)

| # | Criterion | Target |
|---|---|---|
| 1 ✓ | Energy conservation, dissipation off | drift < 0.1% over one circuit |
| 2 ✓ | Maximum train speed `ṡ` over the circuit. This is the published "top speed"; it occurs when the train's centre of mass is lowest, in or just after the first valley. | 73 ± 2 mph (reported, not gated) |
| 3 ✓ | Lift duration on chain | 43 ± 2 s |
| 4 ✓ | Crest-relative element times vs `pov-timeline.md` `t_crest` (drop bottom 9.5, Hill 2 crest 16, turnaround 24.5–36.5, Hill 3 crest 42, finale 45.5–59.5, Hill 4 crest 62.3, Hill 5 crest 65.5, brakes 66.5; the Hill 4 and 5 times are from the 5 fps re-check) | each within ± 2 s |
| 5 ✓ | Total 3D track length | 1,640 ± 50 m |
| 6 ✓ | Plan-view deviation from OSM centreline | ≤ 5 m outside the station hairpin, except for deviations listed in the calibration report (section 7, priority 2) |
| 7 ✓ | Rider vertical g | ≤ 4.5 g peak, ≥ −1.0 g peak (airtime present on hill crests: < 0.3 g) |
| 8 ✓ | Rider lateral g on banked turns and helices | \|g_lat\| ≤ 0.3 g sustained |
| 9 ✓ | Geometry smoothness | no rider-g step > 0.5 g between consecutive 1 ms steps, with or without a force zone acting (`C9` and `C9-zones`, both gated) |
| 10 ✓ | Train completes the circuit and stops in the station | from dispatch, every run |
| 11 | Owner rides it next to the video | "that's the ride" |

## 9. Testing and tooling (my calls)

- CMake + Ninja. Unit tests use doctest (single header, vendored), run with `ctest`. Use TDD
  for the core math: frames, arc length, the EOM, and energy.
- Lint/format: clang-format, clang-tidy, cppcheck for C++; ESLint, Prettier, and `tsc --noEmit`
  for `web/`.
- CI (GitHub Actions on `master` and PRs): native build and tests, calibration criteria
  check, Emscripten build, and web build plus lint.
- Docs: README (quickstart: `npm run dev`), ARCHITECTURE.md (this structure), CONTRIBUTING.md.

## 10. Open research (first task of the build, before calibration)

The sources disagree on some details. Resolve them by frame-accurate (≥ 5 fps) review of the
POV video in `docs/research/raw/`, with a 30-minute wall-time cap. Record the answers in
`docs/research/pov-timeline.md`. **Source precedence:** OSM for plan shape, the video for
elevation, timing, and look, and Wikipedia/RCDB for element counts. When they conflict, the
video wins (section 7).

1. Does the track turn right during or just after the first-drop pull-out? OSM shows a
   ~70–90° right turn (r ≈ 55 m) at s ≈ 57–130 m; the first-pass POV notes call it straight.
2. Is the POV "turnaround" (≈ 133–145 s) the 540° right helix, and is the "finale"
   (≈ 154–168 s) the 500° left helix? Count revolutions using recurring landmarks.
3. How high above ground is the finale helix? Builder review found that covering the mapped
   r ≈ 25 m helix in ~14 s needs it about 25 m up, but the POV calls it low. Under the priority
   rule, the video's height and timing win, and the helix plan may change.
4. How many airtime crests are there after the finale? Wikipedia says 3, OSM has only ~87 m of
   plan there, and the POV shows a small hill and a hop. Which hill is the twisted one?

A partial sky-fraction trace (5 fps, 105–180 s) is useful for crest timing. Regenerate it by
measuring the share of sky-colored pixels in the upper 70% of each frame.

## 11. Left to the builder

- Choice of G2 curve fitting method (e.g. smoothing spline on curvature, clothoid splines).
- Baked-track file format (JSON vs compact binary).
- Train and track mesh construction details.
- Exact HUD layout and styling.
- Whether the WASM state exchange uses embind or a raw C ABI plus a shared buffer.

## 12. Sources

- Stats and layout: `docs/research/ride-stats.md` (RCDB 699, RCDB 541, Wikipedia).
- Track plan: OpenStreetMap ways 649261904, 649261903, 118396296, 649261905 (© OpenStreetMap contributors, ODbL).
- Motion reference: Coaster Crusader POV (see section 1). The Darien Lake Ride of Steel is a mirror-image twin and can serve as a secondary reference, with left and right swapped.
