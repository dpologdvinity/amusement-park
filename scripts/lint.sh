#!/usr/bin/env bash
# Run every linter the project uses. This is the single source of lint configuration: CI and the
# pre-commit hooks both call it, so local and CI checks can't drift.
# Usage: scripts/lint.sh [group...]        (no argument runs every group)
#        scripts/lint.sh <step> [file...]  (one step; with files, only those files are checked)
#   groups: cpp   = format, cppcheck, tidy
#           meta  = actionlint, zizmor, shell, spell
#           web   = eslint, prettier and tsc over web/ (skipped until `npm ci` has run there)
#   steps:  format      clang-format, dry run (.cpp/.hpp/.h under core, trackgen, tools, wasm, tests)
#           cppcheck    static analysis (whole project only; needs every translation unit)
#           tidy        clang-tidy (whole project only; re-configures build/native-release)
#           actionlint  GitHub workflow syntax
#           zizmor      GitHub workflow and Dependabot security audit (.github/*.yml)
#           shell       shellcheck over scripts/*.sh and tests/scripts/*.sh
#           web         `npm run lint && npm run typecheck` in web/ (needs web/node_modules)
#           spell       codespell over every tracked file except third_party/ and docs/research/
# LLVM tools run at the version CI installs (18); see scripts/llvm-tool.sh and LINT_LLVM_VERSION.
# The pre-commit hooks run only the fast steps (format, actionlint, zizmor, shell, spell).
set -euo pipefail
cd "$(dirname "$0")/.."

dirs() { for d in "$@"; do [ -d "$d" ] && echo "$d"; done; }
has_cpp() { [ -n "$(find "$1" -name '*.cpp' -print -quit)" ]; }

# Files named on the command line (pre-commit passes the staged ones); empty means whole project.
FILES=()

# Source directories that contain at least one .cpp file. cppcheck and clang-tidy only analyse
# translation units, so directories without one yet are skipped.
cpp_dirs() {
    for d in core trackgen tools wasm; do [ -d "$d" ] && has_cpp "$d" && echo "$d"; done
    return 0
}

step_format() {
    echo "== clang-format"
    if [ "${#FILES[@]}" -gt 0 ]; then
        printf '%s\0' "${FILES[@]}" | { grep -zE '\.(cpp|hpp|h)$' || true; }
    else
        mapfile -t all < <(dirs core trackgen tools wasm tests)
        find "${all[@]}" \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' \) -print0
    fi | xargs -0 -r scripts/llvm-tool.sh clang-format --dry-run --Werror
}

step_cppcheck() {
    local src inc=()
    mapfile -t src < <(cpp_dirs)
    [ "${#src[@]}" -gt 0 ] || return 0
    for d in core/include trackgen/include tools/include wasm; do [ -d "$d" ] && inc+=("-I$d"); done
    echo "== cppcheck"
    cppcheck --enable=warning,performance --error-exitcode=1 --quiet "${inc[@]}" "${src[@]}"
}

step_tidy() {
    local src
    mapfile -t src < <(cpp_dirs)
    [ "${#src[@]}" -gt 0 ] || return 0
    echo "== clang-tidy"
    # Re-configure every time so newly added .cpp files reach the compile database.
    cmake --preset native-release >/dev/null
    scripts/llvm-tool.sh run-clang-tidy -quiet -p build/native-release \
        "^$PWD/($(IFS='|'; echo "${src[*]}"))/"
}

step_actionlint() {
    echo "== actionlint"
    actionlint "${FILES[@]}"
}

step_zizmor() {
    echo "== zizmor"
    # With no files, audit all of .github so dependabot.yml is covered too.
    zizmor --quiet "${FILES[@]:-.github}"
}

step_shell() {
    echo "== shellcheck"
    if [ "${#FILES[@]}" -gt 0 ]; then shellcheck "${FILES[@]}"; else shellcheck scripts/*.sh tests/scripts/*.sh; fi
}

step_spell() {
    echo "== codespell"
    # Vendored code and raw research data are not ours to spell-check. codespell ignores its own
    # `skip` setting for files named on the command line, so the filter lives here.
    local skipped='^(third_party|docs/research)/|^web/package-lock\.json$'
    if [ "${#FILES[@]}" -gt 0 ]; then
        printf '%s\0' "${FILES[@]}"
    else
        git ls-files -z
    fi | { grep -zvE "$skipped" || true; } | xargs -0 -r codespell --
}

# ESLint, Prettier and the TypeScript checker; only when the web dependencies are installed, so
# the C++-only checkouts and the `lint` CI job (which has no Node toolchain step) still pass.
step_web() {
    if [ ! -d web/node_modules ]; then
        echo "== web (skipped: run 'npm ci' in web/ first)"
        return 0
    fi
    echo "== web (eslint, prettier, tsc)"
    (cd web && npm run lint && npm run typecheck)
}

group_cpp() { step_format; step_cppcheck; step_tidy; }
group_meta() { step_actionlint; step_zizmor; step_shell; step_spell; }
group_web() { step_web; }

case "${1:-}" in
    format | cppcheck | tidy | actionlint | zizmor | shell | spell | web)
        step="$1"
        shift
        FILES=("$@")
        "step_$step"
        exit 0
        ;;
esac

groups=("$@")
[ "${#groups[@]}" -gt 0 ] || groups=(cpp meta web)
for group in "${groups[@]}"; do
    case "$group" in
        cpp) group_cpp ;;
        meta) group_meta ;;
        web) group_web ;;
        *) echo "lint.sh: unknown group or step '$group' (see the usage at the top)" >&2; exit 2 ;;
    esac
done
echo "lint: all clean"
