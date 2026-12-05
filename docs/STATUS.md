# Project status

The hand-off note for any agent (Claude Code, Codex) or contributor picking up this repo. It covers
where things stand, which decisions were made and why, and what comes next. Update it when a plan
finishes or a big decision is made.

_Last updated: 2026-12-05 (issue #37 station and brake run)._

## Where things stand

| Plan | Scope | State |
|------|-------|-------|
| A — `docs/plans/2026-12-01-physics-core.md` | C++20 physics core, track generation, `trackbuild`/`calibrate` tools | Done (issues #1–#12) |
| B — `docs/plans/2026-12-04-web-ride.md` | WASM C ABI, Three.js front-seat POV ride, HUD/minimap, e2e test, `web` CI job | Done (issues #28–#35, PR #36) |
| C — surroundings (terrain, trees, the park) | Not designed yet | Next, after the owner's ride-vs-video check |

The binding spec is `docs/specs/2026-12-01-ride-of-steel-simulator-design.md`. When sources
conflict, real physics beats the POV video, and the video beats map data. The physics always lives
in C++ (`core/`); the web app only renders snapshots and never integrates motion.

**Calibration** (`docs/research/calibration-report.md`): every hard gate passes. Still open:
- C2 top speed: 75.6 mph vs the 73 mph target. Soft: physical losses can't reach 73.
- Hill 4 has no airtime.
- Hill 2 is 55 m vs a fan estimate of about 49 m.

## Open work

- **#37** — the station and brake run pass the new geometry and braking regression checks.
  Remaining work is per-frame allocations, the Three.js vendor chunk, and the minor follow-ups.
- **#25** — refactor: Plan A follow-ups deferred from the final review.
- **Owner only:** ride it next to the POV video (spec criterion C11); optionally a GitHub Pages
  deploy. These are logged in `docs/agents/STEPS-FOR-OWNER.md`, a local, git-excluded file.

Issues carry labels for the model, effort, skills and MCPs suited to them. An issue is blocked by
the one listed before it in its plan.

## Decision log

Decisions made while executing Plan B and its review. Format: decision — why — cost if wrong.

1. **One branch for all of Plan B**, reviewed per task locally and merged once — per-task PRs cost
   hours in CodeRabbit rate limits and missed CI runs during Plan A — a coarser history on master.
2. **Snapshot layout:** `[9]` is `at_rest_in_station`, `[12]` is `ride_complete`, and cars start
   at `[13]` (stride 9) — the plan's dispatch gate could never open at the start without them — an
   ABI change, which the tests would catch.
3. **Two expected test values corrected** (0.0095 s, 77.55°) — they were arithmetic slips in the
   plan — none.
4. **About ten mechanical plan fixes** where the plan didn't match the existing code — none beyond
   minor rework.
5. **Support columns stop 1.2 m above the lower track's heartline**, so they clear riders' heads
   (head about 0.7 m above the chest plus 0.5 m margin) — columns slightly shorter than needed,
   which is cosmetic.
6. **`planSupports` takes `trackLength` and the style ranges**; ladder-style columns reach the tie
   level — one signature change.
7. **`disposeObject()` in `web/src/scene/dispose.ts`** frees GPU memory on restart and HMR — none.
8. **The integration task also took on** fisheye aspect correction, `OrbitFollow.reset()` and the
   composer's colour space — it wired them anyway — none.
9. **The browser e2e test only checks that the train leaves the station**, at 640×360, because
   swiftshader renders at under 1 fps. `npm run screenshot` captures the README image separately —
   less end-to-end coverage.
10. **One fix wave for the final review:** step errors go to the error screen; context-loss
    handling; HUD accessibility; device-pixel ratio capped at 2; Playwright retries once in CI; a
    single pinned emsdk in CI — none.
11. **Station roll, perf and bundle polish deferred to #37** rather than blocking the merge — none.
12. **Ride completion no longer depends on `lap`.** The train must leave the Station zone and
    re-enter it after a lap (see `Simulator` in `core/src/sim.cpp`), so a station spanning
    s = 0 works. A "distance travelled ≥ L" rule was rejected because it never fires when the
    train stops in the station before its dispatch point. Calibrate output was byte-identical
    afterwards — end-of-ride timing on unusual station layouts only.
13. **Composer render target:** half float only when `EXT_color_buffer_float` or
    `EXT_color_buffer_half_float` exists, otherwise 8-bit. MSAA samples are clamped to what
    RGBA16F supports (`web/src/renderTarget.ts`) — this path is unit-tested only, not in a real
    browser.

14. **Widen the station hairpin with a 9 m plan override and level the rails through the brake
    approach and station** — the fit can preserve the minimum turn radius without starting the
    hairpin inside the platform or exceed the roll-rate limit — the new layout differs from
    the map by as much as about 9.7 m along the approach.
15. **Use 82 kN and 72 kN brake caps with a 9 kN station cap** — the loaded train slows before
    reaching the platform, and peak deceleration stays near 0.8 g — adjust after the owner
    compares the stop with the POV if the timing feels off.
16. **Drive the train to its boarding position before holding it** — stopping at the station
    entrance leaves trailing cars off the platform — pulling in takes longer and adds about
    9 s between brake entry and the confirmed stop.

Plan A's decisions are recorded in its plan, the calibration report and the CHANGELOG.

## Next steps

1. Finish #37 in order, web performance then the minor follow-ups, followed by #25.
2. The owner rides it next to the video and files any differences as issues (C11).
3. Plan C (surroundings): brainstorm, then write a spec in `docs/specs/` and a plan in
   `docs/plans/`, then file issues labelled like Plans A and B.
