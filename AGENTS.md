# AGENTS.md

Instructions for coding agents (Codex, Claude Code and others) working in this repo. Read these
first:

1. **`docs/STATUS.md`** covers where the project stands, the decision log, open issues and the
   next steps.
2. **`docs/specs/2026-12-01-ride-of-steel-simulator-design.md`** is the binding spec. Physics
   beats the POV video, and the video beats map data.
3. **`docs/plans/`** holds the plans the issues came from. An issue is blocked by the one before it.
4. **`CONTRIBUTING.md`** has the build, test, lint, WASM and web commands, and
   **`ARCHITECTURE.md`** explains how the pieces fit.

## Rules for this repo

- Realistic physics first. Motion is computed only in the C++ core (`core/`); TypeScript renders
  snapshots and never integrates motion.
- `master` is protected: work on a branch, open a PR and squash-merge on green CI. The required
  checks are `build (native-release)`, `build (native-asan)`, `build (native-coverage)`, `lint`
  and `web`.
- The `native-asan` leg builds with clang `-Wsign-conversion`, which gcc misses. Build that preset
  locally before pushing C++.
- CodeRabbit auto-review is off. Comment `@coderabbitai review` on the PR, and do one review round
  per PR. If GitHub skips CI on a new PR, wait about 3 minutes and check
  `gh run list --branch <branch>` before closing and reopening the PR.
- Conventional Commits. No lint suppressions; fix root causes. Use TDD for behaviour changes.
- Never commit the POV footage in `docs/research/raw/` (it is gitignored).
- Tasks only the owner can do go in `docs/agents/STEPS-FOR-OWNER.md` (local, git-excluded).
