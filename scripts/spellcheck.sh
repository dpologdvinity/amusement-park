#!/usr/bin/env bash
# Spell-check the project's text files. Shared by scripts/lint.sh and the pre-commit hook so both
# cover the same targets. Word-list tweaks live in .codespellrc.
# Usage: scripts/spellcheck.sh [file...]   (no files: every tracked file)
set -euo pipefail
cd "$(dirname "$0")/.."

# Vendored code and raw research data are not ours to spell-check. codespell ignores its own
# `skip` setting for files named on the command line, so the filter lives here.
skipped='^(third_party|docs/research)/'

if [ "$#" -gt 0 ]; then
    printf '%s\0' "$@"
else
    git ls-files -z
fi | { grep -zvE "$skipped" || true; } | xargs -0 -r codespell
