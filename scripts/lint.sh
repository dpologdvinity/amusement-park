#!/usr/bin/env bash
# Run every linter the project uses. CI calls this same script, so local and CI checks match.
# Usage: scripts/lint.sh [cpp] [meta]   (no argument runs both)
#   cpp   clang-format, cppcheck, clang-tidy (configures build/native-release if needed)
#   meta  actionlint, zizmor, shellcheck, codespell
set -euo pipefail
cd "$(dirname "$0")/.."

dirs() { for d in "$@"; do [ -d "$d" ] && echo "$d"; done; }
has_cpp() { [ -n "$(find "$1" -name '*.cpp' -print -quit)" ]; }

lint_cpp() {
    echo "== clang-format"
    mapfile -t all < <(dirs core trackgen tools tests)
    find "${all[@]}" \( -name '*.cpp' -o -name '*.hpp' \) -print0 | xargs -0 clang-format --dry-run --Werror

    # cppcheck and clang-tidy only analyse translation units, so directories without a .cpp
    # file yet are skipped.
    local src=()
    for d in core trackgen tools; do [ -d "$d" ] && has_cpp "$d" && src+=("$d"); done
    if [ "${#src[@]}" -gt 0 ]; then
        echo "== cppcheck"
        cppcheck --enable=warning,performance --error-exitcode=1 --quiet "${src[@]}"
        echo "== clang-tidy"
        [ -f build/native-release/compile_commands.json ] || cmake --preset native-release >/dev/null
        run-clang-tidy -quiet -p build/native-release \
            "^$PWD/($(IFS='|'; echo "${src[*]}"))/"
    fi
}

lint_meta() {
    echo "== actionlint"
    actionlint
    echo "== zizmor"
    zizmor --quiet .github/workflows
    echo "== shellcheck"
    shellcheck scripts/*.sh
    echo "== codespell"
    codespell README.md ARCHITECTURE.md CONTRIBUTING.md CHANGELOG.md core tests scripts .github \
        docs/specs docs/plans
}

sections=("$@")
[ "${#sections[@]}" -gt 0 ] || sections=(cpp meta)
for section in "${sections[@]}"; do
    case "$section" in
        cpp) lint_cpp ;;
        meta) lint_meta ;;
        *) echo "lint.sh: unknown section '$section' (expected cpp or meta)" >&2; exit 2 ;;
    esac
done
echo "lint: all clean"
