#!/usr/bin/env bash
# Run every linter the project uses. Same checks as CI, plus workflow and spelling checks.
# Usage: scripts/lint.sh   (needs a configured build/native-release for clang-tidy)
set -euo pipefail
cd "$(dirname "$0")/.."

dirs() { for d in "$@"; do [ -d "$d" ] && echo "$d"; done; }
has_cpp() { [ -n "$(find "$1" -name '*.cpp' -print -quit)" ]; }

echo "== clang-format"
mapfile -t all < <(dirs core trackgen tools tests)
find "${all[@]}" \( -name '*.cpp' -o -name '*.hpp' \) -print0 | xargs -0 clang-format --dry-run --Werror

src=()
for d in core trackgen tools; do [ -d "$d" ] && has_cpp "$d" && src+=("$d"); done
if [ "${#src[@]}" -gt 0 ]; then
    echo "== cppcheck"
    cppcheck --enable=warning,performance --error-exitcode=1 --quiet "${src[@]}"
    echo "== clang-tidy"
    [ -f build/native-release/compile_commands.json ] || cmake --preset native-release >/dev/null
    run-clang-tidy -quiet -p build/native-release \
        "^$PWD/($(IFS='|'; echo "${src[*]}"))/"
fi

echo "== actionlint"
actionlint
echo "== zizmor"
zizmor --quiet .github/workflows
echo "== shellcheck"
shellcheck scripts/*.sh
echo "== codespell"
codespell README.md ARCHITECTURE.md CONTRIBUTING.md core tests scripts .github docs/specs docs/plans
echo "lint: all clean"
