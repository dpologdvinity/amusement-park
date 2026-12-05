# Calibration Report: Superman: Ride of Steel

This report covers the calibration of `data/ride-of-steel/profile.json` against two sources: the
POV timeline (`pov-timeline.md`, including its 5 fps re-check) and the published stats
(`ride-stats.md`). The work is Task 12 (issue #12), including fix round 1, which applies rulings
T12-mu and T12-C2. It follows the spec's section 7 order and priority: physics, then the video,
then the map. The current numbers include the station and brake changes from issue #37.

Reproduce it with:

```sh
cmake --preset native-release && cmake --build --preset native-release
build/native-release/tools/calibrate/calibrate --gates \
  --osm docs/research/osm-track.geojson --profile data/ride-of-steel/profile.json
```

`calibrate` builds the track from these two files in-process (ruling FR-calib), so the scored
track always matches the profile that supplies the train. The tables below are regenerated from
that run.

## Status: calibration gates on

Every check that gates passes:

- every always-hard physics check: C1, C7-max, C7-min, C8, C9, C9-zones (hard since ruling
  FR-P5) and C10;
- every calibration target that now gates: C3, all 10 timed C4 markers, and C5;
- C6, which is checked with the plan fit.

CI runs `calibrate --gates`, and `tests/tools/test_ride_invariants.cpp` sets
`calibration_gates = true`.

### C2 (top speed) is reported but not gated (rulings T12-C2 and FR-C2wording)

The model's top speed is **75.6 mph**, against the published 73 ± 2. A 62.5 m drop can't
physically get down to 73 mph:

- A frictionless drop from the 64.5 m heartline crest to the 2.0 m bottom gives 78.3 mph.
  Reaching 73 mph would mean losing about 13% of the drop energy by the bottom.
- Rolling resistance and drag take only about 2%, even at `mu_r` 0.015, the top of the sourced
  range. The maximum speed comes about 4 s after the drop starts, so there's little time for
  them to act.
- The train's length and centre-of-mass offset remove about 2 mph more. That leaves about
  75.5 mph.

The spec (sections 7 and 8) and the scorecard record C2 as a soft, reported check until better
energy-loss data exists. Its detail text gives this reason.

The published lift height doesn't change this. The agreed stat is the 62.5 m (205 ft) drop, and
the profile anchors it from the 64.5 m heartline crest to the 2.0 m drop bottom. RCDB lists the
Maryland lift at 197 ft (60.0 m) and other sources at 208 ft (63.4 m); that difference only moves
the station's rail level relative to the drop bottom (with a 197 ft lift the drop bottom would sit
about 2.5 m below the station, with 208 ft about 0.9 m above it). The drop, and so the top speed,
stays the same.

## Scorecard

`calibrate --gates` exits 0:

```text
id                   | hard | result | detail
C1                   | yes  | PASS   | conservative-lap energy drift 2.54e-06 (< 1e-3)
C2                   | no   | FAIL   | max speed 75.6 mph (73 +/- 2; not gated until better energy-loss data exists: a 62.5 m drop loses ~2% to rolling resistance and drag, not the ~13% 73 mph implies)
C3                   | yes  | PASS   | lead car on the chain 43.1 s (43 +/- 2)
C4-drop_bottom       | yes  | PASS   | t_crest 8.37 s, target 9.5 +/- 2 s
C4-hill2_crest       | yes  | PASS   | t_crest 16.84 s, target 16.0 +/- 2 s
C4-turnaround_begin  | yes  | PASS   | t_crest 23.34 s, target 24.5 +/- 2 s
C4-turnaround_end    | yes  | PASS   | t_crest 35.74 s, target 36.5 +/- 2 s
C4-hill3_crest       | yes  | PASS   | t_crest 41.43 s, target 42.0 +/- 2 s
C4-finale_begin      | yes  | PASS   | t_crest 46.90 s, target 45.5 +/- 2 s
C4-finale_end        | yes  | PASS   | t_crest 58.42 s, target 59.5 +/- 2 s
C4-hill4_crest       | yes  | PASS   | t_crest 61.02 s, target 62.3 +/- 2 s
C4-hill5_crest       | yes  | PASS   | t_crest 65.24 s, target 65.5 +/- 2 s
C4-brakes_begin      | yes  | PASS   | t_crest 66.34 s, target 66.5 +/- 2 s
C5                   | yes  | PASS   | track length 1626.9 m (1640 +/- 50)
C7-max               | yes  | PASS   | max vertical 3.947 g (<= 4.5)
C7-min               | yes  | PASS   | min vertical 0.058 g (>= -1.0)
C7-airtime           | no   | FAIL   | min vertical near crests: hill2_crest 0.06 g, hill3_crest 0.18 g, hill4_crest 0.74 g, hill5_crest 0.21 g (< 0.3)
C8                   | yes  | PASS   | max 0.5 s mean |lateral| 0.195 g (<= 0.3)
C9                   | yes  | PASS   | max g step, no zone acting 0.0087 g (<= 0.5)
C9-zones             | yes  | PASS   | max g step, zone acting 0.2811 g (<= 0.5)
C10                  | yes  | PASS   | stopped in the station
```

Without `--gates`, the rows are the same except that C3–C5 are soft.

## Marker timeline

Times are seconds after the lift crest (`t_crest`).

- **Target** is the spec's criterion 4 value, which `calibrate` uses.
- **5 fps** is the frame-accurate re-check in `pov-timeline.md`, shown for reference.
- `hill4_crest` and `hill5_crest` are new markers from that re-check.

| Marker | `sh` (m) | Measured | Target | Delta | 5 fps |
|---|---|---|---|---|---|
| lift_crest | 0 | 0.00 | 0.0 | 0.00 | 0.0 |
| drop_bottom | 65.3 | 8.37 | 9.5 | −1.13 | 9.3 (steep part ends) |
| hill2_crest | 244.3 | 16.84 | 16.0 | +0.84 | 17.1 |
| turnaround_begin | 350 | 23.34 | 24.5 | −1.16 | 23.7 |
| turnaround_end | 677.7 | 35.74 | 36.5 | −0.76 | 36.9 |
| hill3_crest | 794.3 | 41.43 | 42.0 | −0.57 | 42.7 |
| finale_begin | 890.7 | 46.90 | 45.5 | +1.40 | 47.3 |
| finale_end | 1134.7 | 58.42 | 59.5 | −1.08 | 58.7 |
| hill4_crest | 1169.3 | 61.02 | 62.3 | −1.28 | 62.3 |
| hill5_crest | 1224.2 | 65.24 | 65.5 | −0.26 | 65.5 |
| brakes_begin | 1244 | 66.34 | 66.5 | −0.16 | 66.5 |

Every marker is at least 0.6 s inside its ±2 s band. The tightest is `finale_begin`, at +1.40 s.

Where the markers sit:

- crest markers on the profile's local maxima;
- `drop_bottom` on its minimum;
- `brakes_begin` at the start of the first brake zone.

## Final parameters

| Parameter | Value | Allowed range | Notes |
|---|---|---|---|
| `mu_r` | 0.0125 | [0.002, 0.015] | Interior. Inside the sourced 0.010–0.017 band for polyurethane coaster wheels on steel (US patent 6,598,919; medium confidence). Ruling T12-mu widened the range from 0.006. |
| `cda` | 1.5 m² | [1.0, 2.0] | Interior (the spec's initial value). |
| `car_mass_empty` | 850 kg | [700, 1000] | Interior (the spec's initial value). Riders add 4 × 75 kg per car. |
| Chain `target_speed` | 3.4 m/s | — | See below. |
| Brake zones | `sh` 1244–1262 (to 4 m/s) and 1263–1280 (to 1.5 m/s), 82 and 72 kN | — | After the hop. Brake 1 is on the descent: it drops about 5.4 m, from 6.9 m to 1.5 m. Brake 2 eases from 1.4 m onto the level 1.1 m station grade by `sh` 1270. The video shows the train "falling straight to the brake zone". |

The chain setpoint: 136.6 m of lift travel over 43 s averages 3.18 m/s. The chain's
proportional law droops about 0.2 m/s under the lift's load, so a setpoint of 3.4 m/s measures
43.1 s on the chain.

All other train fields keep their defaults: 8 cars, 4 riders of 75 kg, 2.5 m pitch, and a
−0.4 m centre-of-mass offset.

## Geometry

Heights are heartline heights above the station rail level.

| Element | `sh` (m) | Height | Video evidence |
|---|---|---|---|
| Lift crest | 0 | 64.5 m (anchor) | A longer, rounded rollover than the interim profile had. The 68° section starts about 5 s after the crest. In the video the drop starts at 3.7 s and is fully steep at 4.5 s. |
| First drop | 0–65 | 68° max; bottom 2.0 m (anchors) | The pull-out runs through OSM's right turn. |
| Hill 2 | 244 | 55.3 m | "Tall hill", strong airtime (0.06 g at the crest). |
| Turnaround (540° right helix) | 340–660 | 2.9 → 16.0 m | "Long sweeping right turn close to the ground". It clears its own crossing by 8.1 m. |
| Hill 3 | 794 | 32.9 m | "Big hill" beside the lift, with airtime (0.18 g). |
| Finale (500° left helix) | 880–1112 | 3.2 → 14.5 m | Low among the piers. It clears its own crossing by 6.5 m. |
| Hill 4 (twisted hill) | 1169 | 23.7 m | Crest on the S-bend's inflection. |
| Dip, then hop (hill 5) | 1214, 1224 | 10.6 m, then 11.3 m | A small hop, then down to the brakes. |
| Brake run | 1244–1280 | 6.9 → 1.1 m | Brake 1 (1244–1262) descends about 5.4 m to 1.5 m; brake 2 (1263–1280) eases onto the station level by 1270. |
| Station | 1281.5–1317.5 | 1.1 m (level) | The platform ends before the hairpin. |

Task 2's answers, as applied:

- the pull-out turns right;
- the turnaround is the 540° right helix and the finale is the 500° left helix, both at their
  OSM radii;
- the finale is low;
- two crests follow the finale: hill 4, the twisted hill, and hill 5, a small hop.

**Twisted hill: no bank override.** On hill 4, the solver's own bank swings across the crest from
the S-bend's right turn into its left turn, and the descent curves left (Task 2, Q4). The
controller accepted that swing as the twist. An override that held a left bank
on the approach would fight the OSM right turn there; Task 2 read that approach as left-banked.

`profile.hpp` documents the bank-override convention:

- positive means rolled left;
- angles are measured from the bake's rotation-minimizing frame `u0`, which can drift up to about
  26° from upright in curves.

## Plan deviations from OSM (> 5 m)

The brake approach and station hairpin use a left offset of up to 9 m over raw OSM arc
1110–1400 m. The long blend keeps the turn wide enough for the 12 m minimum radius and
lets the rails roll gradually to level before the brakes. The baked track strays more than
5 m from the mapped line between approximately raw OSM arc 1149 and 1361 m, peaking at
9.7 m around 1188 m. The override adds about 20.4 m of horizontal arc, so the lift elevation
knots and chain zone are shifted forward by that amount. Chain travel and the 3.4 m/s setpoint stay the same.

During Plan A, two candidate uses of the override were rejected:

- **Enlarging the finale helix** (the remedy from Task 2, Q3). The helix's east side is 10 m from
  the first drop's bottom. A radial offset of 6 m or more brings the heartline within about 3 m of
  the drop at similar heights.
- **Flattening the S-bend.** Lateral offsets of 6–18 m on the coarse OSM nodes made the fit add
  reversals, and an 18 m offset failed the fit.

## Station and brake run

The brake run keeps its descending entry from the POV. Its rails and the level platform
are level across the track. The authored bank angles compensate for roll in the baked
rotation-minimizing frame. Across the brake run and platform, the track stays within
0.23 m of a straight chord in plan and cross-track roll stays below 0.06°.

The loaded train weighs 9,200 kg. Each brake applies its force cap in proportion to the
number of cars inside its zone. At brake entry, part of the train is still descending.
The first cap rises to 82 kN so the train slows sooner after engaging the brakes. The second cap
is 72 kN. The station cap drops to 9 kN to limit the combined force while trailing cars are
still in the second brake. The setpoints of 4 and 1.5 m/s are the speeds where the respective
brakes release. The actual exit speeds depend on how long each car spends in the zones.
The station tires then drive the train toward its boarding position and taper the target
speed as it closes in. All eight car centers are on the platform when the train stops.

| Lead-car measurement | Plan A | Issue #37 |
|---|---|---|
| First brake entry | 19.3 m/s | 19.3 m/s |
| First brake exit | 18.5 m/s | 17.1 m/s |
| Second brake exit | 12.8 m/s | 7.3 m/s |
| Station entry | 12.2 m/s | 5.9 m/s |
| Brake entry to station entry | 2.23 s | 2.68 s |
| Brake entry to confirmed stop | 6.99 s | 16.35 s |
| Peak deceleration through the stop | 7.83 m/s² | 7.81 m/s² |

The POV shows strong slowing about two seconds after brake entry and the transfer phase at
about three seconds. The footage does not give measured brake force or speed. These values
describe the simulated train.

## Targets not met, and conflicts

| Target | Result | Conflict |
|---|---|---|
| C2 top speed 73 ± 2 mph | 75.6 mph (reported only) | Physical; see the Status section above. |
| C7-airtime (soft) on hill 4 | 0.74 g | The S-bend's radii (21–26 m) cap the speed through it (C8). Hill 4 is set to the height that slows the train enough through the S-bend at this friction. |
| C7-airtime (soft) on hill 3 | Met in fix round 2: 0.18 g (was 0.34 g) | At 0.34 g the conflict looked like timing against airtime. C4 holds hill 3 near 31–33 m, and the train crests at about 13 m/s. An airtime crest at that speed needs curvature near (1 − 0.3)·g / v² ≈ 0.04 1/m, but the 44 m vertical curve only gave about 0.03. Shortening the curve to 30 m costs little: the crest rises 1.5 m to 32.9 m, `finale_begin` moves 0.22 s later (+1.40 s, still 0.6 s inside the band), and C7-min and C8 are unchanged. So it was a tuning gap, not a physics conflict. |
| Hill 2 at about 49 m (fan estimate) | 55.3 m | Hill 2 at 49.8 m puts `turnaround_begin`, `turnaround_end` and `hill3_crest` 2.2–3.0 s early, so C4 fails. Even at high friction, the model reaches the turnaround too quickly with a lower hill 2. |
| Finale height 5–10 m (Task 2, Q3) | 3.2 m at entry, 9.9 m at the crossing, 14.5 m at the exit | The helix must clear its own crossing by 6 m, so a 3.2 m entry needs at least 9.2 m one turn later. |
| Hill 5 gains 3–5 m | About 0.7 m above the dip | A taller hop on the short straight before the brakes hits C7-min and the timing. |
| Drop onset at 3.7 s, fully steep at 4.5 s | Fully steep at about 5 s | A sharper crest makes every later marker early. |

## Fix round 1 (rulings T12-mu and T12-C2): before and after

| | First pass | Fix round 1 |
|---|---|---|
| `mu_r` / `cda` / empty car | 0.006 / 2.0 m² / 700 kg (all at range limits) | 0.0125 / 1.5 m² / 850 kg (all interior) |
| Hill 2 | 58.3 m | 55.3 m |
| Hill 3 | 40.0 m | 31.4 m (32.9 m after fix round 2) |
| Finale | 3.9 → about 20 m | 3.2 → 14.5 m |
| Hill 4 | 34.8 m | 23.7 m |
| Top speed (C2) | 76.1 mph (failing gate) | 75.6 mph (reported, not gated) |
| Tightest marker | 1.87 s off | 1.50 s off (1.40 s after fix round 2) |
| Max sustained lateral (C8) | 0.267 g | 0.180 g |
| Min vertical (C7) | −0.48 g | +0.06 g |
| Gates | off | on |
