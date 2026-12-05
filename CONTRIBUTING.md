# Contributing

Requires CMake ≥ 3.25, Ninja, a C++20 compiler (clang or gcc), clang-format 18, clang-tidy 18 and
cppcheck.

## Build and test

```sh
cmake --preset native-debug          # or native-release
cmake --build --preset native-debug
ctest --preset native-debug --output-on-failure
```

Two more presets match the CI legs (use the same name for configure, build and test):

- `native-asan`: clang debug build with AddressSanitizer and UndefinedBehaviorSanitizer.
- `native-coverage`: gcc debug build with `--coverage`. Afterwards run
  `gcovr -r . --filter core/ build/native-coverage --txt-summary`.

The test presets run ctest with 4 parallel jobs (the CI runners have 4 vCPUs); pass `-j N` to
override.

## WebAssembly build

`wasm/coaster_api.h` is a plain-C ABI over the physics core (one global ride; the snapshot layout
is documented in the header). It is built natively for the tests (`tests/api`, ctest names start
with `api:`) and compiled to WebAssembly with Emscripten:

```sh
scripts/build-wasm.sh    # writes web/src/wasm/generated/coaster.mjs and coaster.wasm (gitignored)
```

The script installs the emsdk version pinned in `wasm/EMSDK_VERSION` under `~/.cache/emsdk` if it
is missing (set `EMSDK_DIR` to use another location; emsdk itself is cloned at the git tag named by
that version, and CI caches that directory keyed on the file), configures `emcmake cmake --preset wasm`
and builds. The wasm configure builds only `coaster_core` and the ABI (trackgen, tools and tests
are skipped when `EMSCRIPTEN` is set), and every wasm compile and link uses `-fwasm-exceptions`.
To bump Emscripten, change `wasm/EMSDK_VERSION` and rerun the script.

## Web app

The browser app lives in `web/` (Node 24, npm). Set it up in this order:

```sh
cmake --preset native-release
cmake --build --preset native-release --target trackbuild calibrate
cd web
npm ci
npm run build:wasm    # needs emsdk (installed on first use, see above)
npm run build:track   # bakes public/ride-of-steel.trk with the native trackbuild
npm run dev
```

Before pushing, run `npm run lint`, `npm run typecheck`, `npm test` and `npm run build` in `web/`;
CI runs the same, then the end-to-end test. `npm run e2e` serves the production build with
`vite preview` and drives it with Playwright (install the browser once with
`npx playwright install --with-deps chromium`). Chromium renders WebGL in software
(SwiftShader), under 1 frame per second at large sizes, so the test uses a 640x360 viewport and
checks boot, dispatch and the camera key rather than riding the whole circuit. The full ride is
covered by the Node integration test (`tests/ride.integration.test.ts`).

`npm run screenshot` rebuilds and rewrites `docs/images/ride-pov.png` (1280x720, from the top of
the lift). It opens the page with `?warp=78`, an unsupported debug option (see the README) that dispatches the train
and fast-forwards the simulation 78 s using the sim's own `reset`/`dispatch`/`step`
(`web/src/warp.ts`); it never alters the physics.

Warnings are errors (`-Wall -Wextra -Wpedantic -Werror -Wconversion -Wshadow`).

After changing the profile, the OSM export, the track builder or the physics, check the
calibration the way CI does (it builds the track from the same two files, so no stale `.trk` is
involved):

```sh
build/native-release/tools/calibrate/calibrate \
  --osm docs/research/osm-track.geojson --profile data/ride-of-steel/profile.json --gates
```

Exit code 0 means every hard check passes, 1 that one failed, 2 a usage, I/O, validation or
track-build error.

## Format and lint

```sh
find core trackgen tools tests \( -name '*.cpp' -o -name '*.hpp' \) | xargs scripts/llvm-tool.sh clang-format -i  # fix formatting
scripts/lint.sh          # check everything
scripts/lint.sh cpp      # clang-format, cppcheck, clang-tidy (re-configures native-release each run)
scripts/lint.sh meta     # actionlint, zizmor (.github), shellcheck, codespell (every tracked file)
```

`scripts/lint.sh <step> [file...]` runs one step (`format`, `cppcheck`, `tidy`, `actionlint`,
`zizmor`, `shell`, `spell`); see the header of the script.

CI and the pre-commit hooks both call this script (`.github/workflows/ci.yml`,
`.pre-commit-config.yaml`), so it is the single source of lint configuration and a clean local run
means a clean CI lint.
That holds only if your LLVM tools match CI, which installs LLVM 18. `scripts/llvm-tool.sh` picks
`clang-format-18`, `clang-tidy-18` and `run-clang-tidy-18` when present and refuses to run a tool
whose major version differs (newer clang-format reformats code differently and newer clang-tidy
adds checks). On Ubuntu 24.04, `apt install clang-format-18 clang-tidy-18` provides them. To
knowingly use another version, set `LINT_LLVM_VERSION=<major>`; expect results to differ from CI.
`pre-commit install` runs the fast steps on each commit. Don't suppress diagnostics; fix the
cause.

## Workflow

- Write a failing test first, then the code.
- The default branch is `master`. It's protected, and nobody (admins included) can push to it
  directly. Work on a branch and open a pull request. A PR merges once the CI checks
  (`build (native-release)`, `build (native-asan)`, `build (native-coverage)`, `lint`) pass and
  the branch is up to date with `master`.
- [CodeRabbit](https://coderabbit.ai) reviews every non-draft PR (settings in
  `.coderabbit.yaml`). Address real findings in one round, then merge on green CI.
- Use [Conventional Commits](https://www.conventionalcommits.org/): `feat:`, `fix:`, `refactor:`,
  `test:`, `chore:`, `docs:`. Keep commits small and atomic.
- Every source file starts with a header docstring. Never commit absolute home paths or secrets.
- `core/` must stay free of I/O (see [ARCHITECTURE.md](ARCHITECTURE.md)).
