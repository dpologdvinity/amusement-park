# Superman: Ride of Steel (Six Flags America) — Stats & Layout

Reference data for recreating the ride. Retrieved 2026-12-01. Each fact cites its source.
Where sources disagree, both values are shown along with the one we recommend using.

## Status

| Fact | Value | Source |
|---|---|---|
| Park | Six Flags America, Upper Marlboro / Bowie, MD | [RCDB 699][rcdb] |
| Opened | 2000-05-13 | [Wikipedia][wiki] |
| Closed | 2025-11-02. The park closed permanently, as announced by Six Flags on 2025-05-01. RCDB lists the ride as SBNO. | [Wikipedia][wiki], [RCDB][rcdb] |
| Twin | **Mirror image** of Ride of Steel at Six Flags Darien Lake (NY, opened 1999-05-15, still operating). Darien Lake POVs and data apply with left and right swapped. | [Wikipedia][wiki], [RCDB 541][rcdb-dl] |
| Make / model | Intamin Mega Coaster ("Superman" model), designed by Ing.-Büro Stengel | [RCDB][rcdb] |

Six Flags New England's "Superman" is a different layout, so don't use it as a reference.

## Key numbers

| Stat | RCDB (MD) | Wikipedia (shared MD/DL) | Use |
|---|---|---|---|
| Lift height | 197 ft (60.0 m) | 208 ft (63.4 m) | **208 ft** for the lift crest above station. RCDB 208 ft is the Darien Lake figure. Medium confidence. |
| Drop | 205 ft (62.5 m) | 205 ft | **205 ft**. Agreed by both. The drop is ≥ the height, so the drop bottom sits at or below station grade (a terrain dip or trench). |
| Max drop angle | 68° | 68° | 68° |
| Top speed | 73 mph (32.6 m/s) | 73 mph | 73 mph. The Roller Coaster Wiki says 74 mph. |
| Track length | 5,350 ft (1,631 m) | 5,400 ft (1,646 m) | ~1,640 m |
| Duration | 2:10 | 2:02 | ~2:00–2:10 station to station. The Roller Coaster Wiki says 2:30, which probably includes dispatch and brakes. |
| Inversions | 0 | 0 | 0 |
| Lift | Chain lift | Chain lift | Chain. **Lift speed is not published.** Typical chain lifts run 2.5–4 m/s. |
| Max g | not published | not published | Unknown. Hypers of this class typically reach about 3.5–4.5 g at valleys and helices (general knowledge, not ride-specific). |
| Capacity | — | 1,100 riders/h | — |

Sanity check: a frictionless drop of 62.5 m gives √(2·9.81·62.5) = 35.0 m/s (78 mph). The published 73 mph (32.6 m/s) is a ~7% speed loss, which means about 1 − (32.6/35.0)² ≈ 13% of the drop energy was lost to friction, drag, and the train never dropping as a whole the full 62.5 m. That is plausible.

## Train

| Fact | Value | Source / confidence |
|---|---|---|
| Trains | 2 | [RCDB][rcdb] |
| Cars per train | 8 | [RCDB][rcdb] |
| Seating | 2 rows × 2 across per car = 4 riders/car, 32/train | [RCDB][rcdb] |
| Car mass | **Not published.** Estimate 700–1,000 kg empty per car (typical of Intamin hypers). Loaded train is roughly 8–11 t at 75 kg/rider. | Estimate, low confidence |
| Wheels | Polyurethane road, side-friction and up-stop wheels (standard Intamin tubular track) | General knowledge, medium |
| Restraints | Individual T-bar lap bars. Darien Lake changed its restraints after a 2011 fatality. | General knowledge, medium |

## Layout (element order)

This is the Wikipedia ride description (MD version, mirrored from Darien Lake), matched against the OSM centreline. Arc length `s` is **horizontal** distance along the OSM polyline from the lift crest, in the direction of travel. Heading is a compass bearing (0 = N, 90 = E). A rising heading means a right turn.

| # | Element | OSM s (horiz. m) | Plan geometry from OSM | Notes |
|---|---|---|---|---|
| 1 | Station → "winding 180° turn" | ~1,320–1,337 | Tight 180° hairpin at the north end (~38.91052, −76.77717) | OSM nodes here are sparse. The radius looks like ~5 m, which is too tight for an 8-car train. **Treat as unreliable; use ≥ 10–15 m.** |
| 2 | Chain lift to the 208 ft crest | 1,337 → 1,502 (= 0) | Single straight, 165 m horizontal, heading 170° (SSE) | 63 m rise over ≤ 165 m horizontal gives a lift angle of ≥ 21°. The lift may start partway along this straight. |
| 3 | First drop: 205 ft at 68° | 0 → ~66 | Continues S (170–187°) | Bottom ≈ 38.90844, −76.77673 |
| 4 | Sharp right turn | ~66 → 130 | Heading 187° → 255° | "sharp turn and first airtime hill" |
| 5 | First (largest) airtime hill | 130 → 350 | Long straight W, heading 260°, ~220 m | Height not published. Darien Lake fan sources say ~160 ft, not verified. |
| 6 | **540° helix (right-hand)** | 350 → 677 | Two overlapping circles, r ≈ 30 m, centred ≈ 38.90809, −76.77985 | OSM heading turns through ~549° clockwise, which matches the published 540° |
| 7 | Smaller airtime hill | 677 → 890 | Long straight E, heading 92–94°, ~210 m | Return run parallel to and south of the outbound straight |
| 8 | **500° helix (left-hand)** | 890 → 1,133 | r ≈ 25 m, centred ≈ 38.90847, −76.77714 | OSM heading turns through ~490° counter-clockwise, which matches the published 500° |
| 9 | Three more airtime hills (one of the five is twisted) | 1,133 → ~1,200 | S-bend then N | Wikipedia doesn't say which hill is twisted |
| 10 | Brake run → station | ~1,200 → 1,320 | Straight N, heading ~350°, ~120 m | Station centre estimated at ≈ 38.90993, −76.77714 |

Wikipedia totals: 5 airtime hills (4 standard, 1 twisted) and 2 helices (540°, 500°). Neither source mentions tunnels.

## Overhead footprint (OSM)

- **Data:** [`osm-track.geojson`](osm-track.geojson). It holds 4 OSM ways (649261904, 649261903, 118396296, 649261905) and one combined closed LineString of **96 points** in direction of travel, starting at the lift crest (node 1331610209 at 38.9090284, −76.7767887). © OpenStreetMap contributors, ODbL.
- **Horizontal length:** 1,502 m. That is shorter than the published 1,631–1,646 m 3D length, as expected: the drop, lift and hills add about 130–145 m of vertical travel.
- **Footprint:** about 303 m E–W × 305 m N–S. The station and lift sit on the east edge, the outbound and return straights run E–W through the middle, and the 540° helix is at the far west end.
- **Key points (lat, lon):** lift crest 38.909028, −76.776789. Drop bottom ≈ 38.908436, −76.776725. West helix centre ≈ 38.908085, −76.779848. East helix centre ≈ 38.908471, −76.777135. North hairpin ≈ 38.910520, −76.777170.
- **Gaps:** OSM has **no elevation, bank, or layer detail** beyond plan view. The long straights are drawn with only 2–3 nodes, so the airtime hills are invisible in plan and their heights must come from the POV video. Direction of travel was inferred from the Wikipedia element order (lift → drop → 540° → 500°) and matches the helix angles.

## Open uncertainties

1. Lift height: 197 ft (RCDB MD) vs 208 ft (Wikipedia, RCDB DL).
2. Airtime hill heights and the bank angles of the turns and helices are unpublished. Derive them from the POV video timing and physics.
3. Car and train mass, wheel friction, and drag are unpublished. Tune them so the drop gives ~73 mph and the circuit takes ~2:00–2:10.
4. Where the lift starts along the 165 m straight, and the true radius of the station hairpin.
5. Which airtime hill is twisted. The station-side area after the 500° helix is coarsely mapped.

[rcdb]: https://rcdb.com/699.htm
[rcdb-dl]: https://rcdb.com/541.htm
[wiki]: https://en.wikipedia.org/wiki/Superman_%E2%80%93_Ride_of_Steel
