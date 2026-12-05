#!/usr/bin/env bash
# Test for scripts/build-wasm.sh: a failing `emsdk construct_env` must stop the script with a clear
# message before any build starts (the script once evaluated the output blindly, which masked it).
# Uses a fake emsdk whose construct_env fails; no network or real toolchain is needed.
# Usage: tests/scripts/test_build_wasm.sh <repo-root>
set -euo pipefail

root="$(cd "${1:?usage: test_build_wasm.sh <repo-root>}" && pwd)"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

mkdir -p "$work/emsdk"
cat > "$work/emsdk/emsdk" <<'FAKE'
#!/usr/bin/env bash
# Fake emsdk: install and activate succeed, construct_env fails.
[ "$1" = "construct_env" ] && { echo "fake construct_env failure" >&2; exit 1; }
exit 0
FAKE
chmod +x "$work/emsdk/emsdk"

# A fake emcmake that records being called: the script must never get that far.
mkdir -p "$work/bin"
printf '#!/usr/bin/env bash\ntouch "%s/emcmake-called"\n' "$work" > "$work/bin/emcmake"
chmod +x "$work/bin/emcmake"

status=0
output="$(PATH="$work/bin:$PATH" EMSDK_DIR="$work/emsdk" "$root/scripts/build-wasm.sh" 2>&1)" || status=$?

if [ "$status" -eq 0 ]; then
    echo "FAIL: build-wasm.sh succeeded although construct_env failed" >&2
    exit 1
fi
if [ -e "$work/emcmake-called" ]; then
    echo "FAIL: the build started after construct_env failed" >&2
    exit 1
fi
case "$output" in
    *"emsdk construct_env failed"*) ;;
    *)
        echo "FAIL: no clear message about construct_env; output was: $output" >&2
        exit 1
        ;;
esac
echo "ok: a failing construct_env stops build-wasm.sh with a clear message"
