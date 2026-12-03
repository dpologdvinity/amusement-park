#!/usr/bin/env bash
# Run an LLVM tool (clang-format, clang-tidy, run-clang-tidy) at the version CI uses, so a clean
# local run means a clean CI run. Prefers the versioned binary (e.g. clang-format-18) and refuses
# to run a tool whose major version differs. Set LINT_LLVM_VERSION=<major> to override.
# Usage: scripts/llvm-tool.sh <tool> [args...]
set -euo pipefail

tool="${1:?usage: llvm-tool.sh <tool> [args...]}"
shift
want="${LINT_LLVM_VERSION:-18}"

if command -v "$tool-$want" >/dev/null 2>&1; then
    bin="$tool-$want"
elif command -v "$tool" >/dev/null 2>&1; then
    bin="$tool"
else
    echo "llvm-tool.sh: $tool not found (install $tool-$want)" >&2
    exit 127
fi

# run-clang-tidy is a wrapper script and has no reliable --version; check clang-tidy itself.
probe="$bin"
case "$tool" in
    run-clang-tidy) probe="$(command -v "clang-tidy-$want" || command -v clang-tidy || true)" ;;
esac
have="$("$probe" --version 2>/dev/null | grep -oE 'version [0-9]+' | head -n1 | cut -d' ' -f2 || true)"
if [ "$have" != "$want" ]; then
    echo "llvm-tool.sh: $tool resolves to LLVM ${have:-unknown}, but CI uses LLVM $want." >&2
    echo "  Install $tool-$want, or set LINT_LLVM_VERSION=${have:-<major>} to accept the drift." >&2
    exit 1
fi

# run-clang-tidy otherwise looks up a plain `clang-tidy` on PATH, which may be another version.
[ "$tool" = run-clang-tidy ] && set -- -clang-tidy-binary "$probe" "$@"
exec "$bin" "$@"
