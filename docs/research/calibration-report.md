# Calibration Report: Superman: Ride of Steel

This is the first calibration pass (Task 12, issue #12) of `data/ride-of-steel/profile.json`
against the POV timeline (`pov-timeline.md`, including the 5 fps re-check) and the published stats
(`ride-stats.md`). It follows the spec's section 7 order and priority: physics, then the video,
then the map.

Reproduce the numbers with:

```sh
cmake --preset native-release && cmake --build --preset native-release
build/native-release/tools/calibrate/calibrate \
  --trk build/native-release/ride-of-steel.trk --profile data/ride-of-steel/profile.json
```

## Blockers (calibration gates stay off)

The calibration targets C2–C5 do **not** all pass, so `--gates` is not enabled in CI and
`calibration_gates` stays `false` in `tests/tools/test_ride_invariants.cpp`.

1. **C2 top speed: 76.1 mph against 73 ± 2 mph.** This is the only failing target. Under the
   fixed anchors and the parameter ranges it can't go lower:
   - The anchors fix the heartline at 64.5 m on the lift crest and 2.0 m at the drop bottom. A
     frictionless drop from 64.5 m to 2.0 m gives 78.3 mph.
   - The train's length (17.5 m) and its centre-of-mass offset take off about 2 mph.
   - The maximum speed comes about 4 s after the drop starts, so dissipation barely touches it.
     It moves only 0.3 mph between the default resistance (`mu_r` 0.004, `cda` 1.5) and the most
     dissipative values in range (`mu_r` 0.006, `cda` 2.0, 700 kg car).
   - A longer, shallower pull-out with the bottom pushed to the 90 m edge of the drop-bottom
     window got 75.7 mph at best, and it broke C8 in the pull-out's right turn.
   - Reaching 75.0 mph needs about 2 m more head loss before the bottom. Losing all 7 mph down
     to 73 needs about 5 m.

   **Owner decision needed:** RCDB lists the Maryland lift as 197 ft (60.0 m), not 208 ft. With a
   60.0 m lift crest (61.1 m heartline) a frictionless drop to 2.0 m gives 76.2 mph. Less the
   same ~2.2 mph the model loses on today's drop, that is about 74 mph, inside 73 ± 2. The anchor is fixed by the global
   constraints, so changing it needs the owner's sign-off.

Everything else passes: every always-hard physics check (C1, C7–C10), C3, C4 (all 10 timed
markers), C5 and C6.

## Scorecard

Without `--gates` (exit 0; the always-hard checks all pass):

```text
id                   | hard | result | detail
C1                   | yes  | PASS   | conservative-lap energy drift 2.19e-06 (< 1e-3)
C2                   | no   | FAIL   | max speed 76.1 mph (73 +/- 2)
C3                   | no   | PASS   | lead car on the chain 43.0 s (43 +/- 2)
C4-drop_bottom       | no   | PASS   | t_crest 8.33 s, target 9.5 +/- 2 s
C4-hill2_crest       | no   | PASS   | t_crest 16.91 s, target 16.0 +/- 2 s
C4-turnaround_begin  | no   | PASS   | t_crest 23.75 s, target 24.5 +/- 2 s
C4-turnaround_end    | no   | PASS   | t_crest 35.44 s, target 36.5 +/- 2 s
C4-hill3_crest       | no   | PASS   | t_crest 41.01 s, target 42.0 +/- 2 s
C4-finale_begin      | no   | PASS   | t_crest 46.74 s, target 45.5 +/- 2 s
C4-finale_end        | no   | PASS   | t_crest 57.63 s, target 59.5 +/- 2 s
C4-hill4_crest       | no   | PASS   | t_crest 60.44 s, target 62.3 +/- 2 s
C4-hill5_crest       | no   | PASS   | t_crest 65.19 s, target 65.5 +/- 2 s
C4-brakes_begin      | no   | PASS   | t_crest 66.22 s, target 66.5 +/- 2 s
C5                   | no   | PASS   | track length 1621.1 m (1640 +/- 50)
C7-max               | yes  | PASS   | max vertical 3.989 g (<= 4.5)
C7-min               | yes  | PASS   | min vertical -0.484 g (>= -1.0)
C7-airtime           | no   | FAIL   | min vertical near crests: hill2_crest 0.08 g, hill3_crest 0.28 g, hill4_crest 0.72 g, hill5_crest -0.48 g (< 0.3)
C8                   | yes  | PASS   | max 0.5 s mean |lateral| 0.267 g (<= 0.3)
C9                   | yes  | PASS   | max g step, no zone acting 0.0106 g (<= 0.5)
C9-zones             | no   | PASS   | max g step, zone acting 0.2529 g (<= 0.5)
C10                  | yes  | PASS   | stopped in the station
```

With `--gates` (exit 1): the same rows, with C2–C5 marked hard. C2 is the only hard failure.

C6 (plan deviation from OSM) is tested with the plan fit (`trackgen_tests`). It passes: the
profile has no `plan_overrides`, so the plan is the Task 7 fit, within 5 m of OSM everywhere
outside the station hairpin.

## Marker timeline

Times are seconds after the lift crest (`t_crest`). "Target" is the spec's criterion 4 value,
used by `calibrate`. "5 fps" is the frame-accurate re-check in `pov-timeline.md`, shown for
reference. `hill4_crest` and `hill5_crest` are new markers from that re-check.

| Marker | `sh` (m) | Measured | Target | Delta | 5 fps |
|---|---|---|---|---|---|
| lift_crest | 0 | 0.00 | 0.0 | 0.00 | 0.0 |
| drop_bottom | 65.3 | 8.33 | 9.5 | −1.17 | 9.3 (steep part ends) |
| hill2_crest | 244.8 | 16.91 | 16.0 | +0.91 | 17.1 |
| turnaround_begin | 350 | 23.75 | 24.5 | −0.75 | 23.7 |
| turnaround_end | 677.7 | 35.44 | 36.5 | −1.06 | 36.9 |
| hill3_crest | 793.1 | 41.01 | 42.0 | −0.99 | 42.7 |
| finale_begin | 890.7 | 46.74 | 45.5 | +1.24 | 47.3 |
| finale_end | 1134.7 | 57.63 | 59.5 | −1.87 | 58.7 |
| hill4_crest | 1169.2 | 60.44 | 62.3 | −1.86 | 62.3 |
| hill5_crest | 1224.2 | 65.19 | 65.5 | −0.31 | 65.5 |
| brakes_begin | 1244 | 66.22 | 66.5 | −0.28 | 66.5 |

The crest markers sit on the profile's local maxima, and `drop_bottom` sits on its minimum.
`brakes_begin` is the start of the first brake zone.

## Final parameters

| Parameter | Value | Allowed range | Notes |
|---|---|---|---|
| `mu_r` | 0.006 | [0.002, 0.006] | Upper bound: the timeline needs all the dissipation the range allows. |
| `cda` | 2.0 m² | [1.0, 2.0] | Upper bound, for the same reason. |
| `car_mass_empty` | 700 kg | [700, 1000] | Lower bound: a lighter train feels drag more (the riders add 4 × 75 kg per car). |
| Chain `target_speed` | 3.4 m/s | — | Lift travel 136.6 m / 43 s = 3.18 m/s average. The chain's proportional law droops about 0.2 m/s under the lift's load, so the setpoint is 3.4 and the measured chain time is 43.0 s. |
| Brake zones | `sh` 1244–1262 (to 4 m/s) and 1263–1280 (to 1.5 m/s), 60 kN | — | On level track after the hop, as the video shows ("falling straight to the brake zone"). The interim −0.67 grade through brake 1 is gone. |

Every other train field keeps its default (8 cars, 4 riders of 75 kg, 2.5 m pitch, −0.4 m
centre-of-mass offset).

## Geometry

Elevation (heartline above station rail level):

| Element | `sh` (m) | Height | Video evidence |
|---|---|---|---|
| Lift crest | 0 | 64.5 m (anchor) | Rounded crest. The rollover is longer than the interim one, so the lead car reaches the 68° section about 5.0 s after the crest (video: drop starts at 3.7 s, fully steep at 4.5 s). |
| First drop | 0–65 | 68° max, bottom at 2.0 m (anchors) | The pull-out runs through OSM's right turn. |
| Hill 2 | 245 | 58.3 m | "Tall hill", strong airtime. The crest is at 0.08 g. |
| Turnaround (540° right helix) | 340–660 | 2.9 → 16.0 m | "Long sweeping right turn close to the ground". It clears its own crossing by 8.1 m. |
| Hill 3 | 793 | 40.0 m | "Big hill" beside the lift, with airtime (0.28 g). |
| Finale (500° left helix) | 880–1110 | 3.9 → about 20 m | Low among piers. It clears its own crossing by 10.5 m. |
| Hill 4 (twisted hill) | 1169 | 34.8 m | Crest on the S-bend's inflection. The bank swings from the right turn into the left turn over the crest, and the descent curves left (Task 2, Q4). |
| Dip, hop (hill 5) | 1214, 1224 | 16.0 m, 16.9 m | Small hop on the straight, then down to the brakes. |
| Brake run, station | 1244–1320 | 1.1 m (level) | |

Task 2's answers, applied:

- **Right turn after the drop:** yes. The OSM turn stays, and the banking solver banks the
  pull-out right.
- **Helices:** the turnaround is the 540° right helix and the finale is the 500° left helix,
  both kept at their OSM radii.
- **Finale height:** low. It was an interim 38 m plateau.
- **Finale hill count:** two crests after the finale. Hill 4 is the twisted hill and hill 5 is
  the small hop. Wikipedia's third crest isn't modelled, since the video couldn't confirm it.
- **Twisted hill:** hill 4.

No bank override is authored. On the S-bend crest, the solver's own bank swing, with the low
normal force there, gives the twist and keeps C8 at 0.27 g. An override that held a left bank
on the approach (Task 2's "approach left-banked") would fight the OSM right turn there and break
C8. Overrides are measured from the bake's rotation-minimizing frame (documented in
`profile.hpp`).

## Plan deviations from OSM (> 5 m)

**None.** `plan_overrides` is empty. The `plan_overrides` mechanism was added for this task, and
two uses were tried and rejected:

- **Enlarging the finale helix:** Task 2's Q3 suggests a larger radius to fit 11–14 s at low
  height. The helix's east side is 10 m from the first drop's bottom (x ≈ 5 m, z ≈ 2–4 m), its
  south-west side is next to the return straight, and its north side is next to the S-bend. A
  uniform radial offset of the 6 m or more that would matter runs the heartline within about
  3 m of the drop at similar heights. Timing was met instead with hill heights and helix rises.
- **Flattening the S-bend after the finale:** the video shows no right bank between the finale
  exit and hill 4. Lateral offsets of 6–18 m on the coarse OSM nodes there made the fit add
  extra reversals (more curvature, not less), and an 18 m offset failed the fit's
  deviation bound. The S-bend instead sets a physics floor on hill 4's height (see below).

The only plan deviation over 5 m is the existing station-hairpin exemption (the radius is capped
at 12 m), unchanged from Task 7.

## Targets not met, and conflicts

| Target | Result | Conflict |
|---|---|---|
| C2 top speed 73 ± 2 mph | 76.1 mph | The fixed anchors and the parameter ranges set a floor of about 75.7 mph (see Blockers). |
| C7-airtime (soft) on hill 4 | 0.72 g | The S-bend's tight radii (21–26 m) cap the speed through it (C8). Hill 4 has to be about 35 m tall to slow the train to about 9 m/s there, and at that speed an airtime crest would need a radius under 8 m. Lowering hill 4's crest to about 27 m or less breaks C8 (0.48–0.67 g). Physics wins. |
| Hill 4 "low" (look) | 34.8 m | Same S-bend conflict. It still passes under the lift (about 50 m there). |
| Finale height 5–10 m (Task 2, Q3) | 3.9 m at entry, 14.7 m at the crossing, about 20 m at the exit | The helix must clear its own crossing by 6 m (it clears it by 10.5 m). The last 140° rises further to slow the train into the S-bend and to put `finale_end` and `hill4_crest` inside 2 s. |
| Hill 2 height | 58.3 m | Unpublished. A fan estimate of about 160 ft (49 m) is unverified. The height buys the 7 s gap between the hill 2 crest and the turnaround. At 55.9 m, seven of the later markers (from `turnaround_begin` on, except `finale_begin`) fall 2.2–4.5 s early. A taller-than-reported hill 2 is the cost of the timeline, given that the model train loses less energy than the real one. |
| Hill 5 height gain 3–5 m | about 1 m above the dip | The hop runs at about 17 m/s. A taller hop over the short straight before the brakes drives C7-min toward −1 g. |
| Drop onset 3.7 s, fully steep 4.5 s | Fully steep at about 5.0 s | A sharper crest gets the drop moving sooner, but every later marker then runs early. The spec's `drop_bottom` target is still met. |

The common thread: the video's timeline is consistent with a train that dissipates more energy
than `mu_r ≤ 0.006` and `cda ≤ 2.0 m²` allow. The top speed and every leg of the interim profile
came out fast. Within the ranges, the calibration buys the missing time with height (hills 2, 3
and 4 and the finale's rise) wherever the video doesn't pin the height down.
