#!/usr/bin/env bash
# Run every linter the project uses. CI calls this same script, so local and CI checks match.
# Usage: scripts/lint.sh [cpp] [meta]   (no argument runs both)
#   cpp   clang-format, cppcheck, clang-tidy (re-configures build/native-release each run)
#   meta  actionlint, zizmor, shellcheck, codespell
# LLVM tools run at the version CI installs (18); see scripts/llvm-tool.sh and LINT_LLVM_VERSION.
set -euo pipefail
cd "$(dirname "$0")/.."

dirs() { for d in "$@"; do [ -d "$d" ] && echo "$d"; done; }
has_cpp() { [ -n "$(find "$1" -name '*.cpp' -print -quit)" ]; }

lint_cpp() {
    echo "== clang-format"
    mapfile -t all < <(dirs core trackgen tools tests)
    find "${all[@]}" \( -name '*.cpp' -o -name '*.hpp' \) -print0 |
        xargs -0 scripts/llvm-tool.sh clang-format --dry-run --Werror

    # cppcheck and clang-tidy only analyse translation units, so directories without a .cpp
    # file yet are skipped.
    local src=() inc=()
    for d in core trackgen tools; do [ -d "$d" ] && has_cpp "$d" && src+=("$d"); done
    for d in core/include trackgen/include tools/include; do [ -d "$d" ] && inc+=("-I$d"); done
    if [ "${#src[@]}" -gt 0 ]; then
        echo "== cppcheck"
        cppcheck --enable=warning,performance --error-exitcode=1 --quiet "${inc[@]}" "${src[@]}"
        echo "== clang-tidy"
        # Re-configure every time so newly added .cpp files reach the compile database.
        cmake --preset native-release >/dev/null
        scripts/llvm-tool.sh run-clang-tidy -quiet -p build/native-release \
            "^$PWD/($(IFS='|'; echo "${src[*]}"))/"
    fi
}

lint_meta() {
    echo "== actionlint"
    actionlint
    echo "== zizmor"
    zizmor --quiet .github
    echo "== shellcheck"
    shellcheck scripts/*.sh
    echo "== codespell"
    scripts/spellcheck.sh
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
