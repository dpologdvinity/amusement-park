#!/usr/bin/env bash
# Test for scripts/build-wasm.sh: (1) a failing `emsdk construct_env` must stop the script with a
# clear message before any build starts (the script once evaluated the output blindly, which masked it).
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

# An EMSDK_DIR that holds an older emsdk checkout must be moved to the pinned tag before install
# (otherwise `install` fails: the old release manifest does not list the new version). The fake
# emsdk records the tag it was run at; the "remote" is a local repository with an old and the
# pinned tag.
version="$(tr -d '[:space:]' < "$root/wasm/EMSDK_VERSION")"
git_quiet() { git -c user.name=test -c user.email=test@example.com -c init.defaultBranch=master "$@"; }
origin="$work/origin"
mkdir -p "$origin"
cat > "$origin/emsdk" <<'FAKE'
#!/usr/bin/env bash
# Fake emsdk: records the tag of its own checkout on install; construct_env fails to end the script.
[ "$1" = "install" ] && git -C "$(dirname "$0")" describe --tags --exact-match > "$EMSDK_RECORD"
[ "$1" = "construct_env" ] && exit 1
exit 0
FAKE
chmod +x "$origin/emsdk"
git_quiet -C "$origin" init --quiet
git_quiet -C "$origin" add emsdk
git_quiet -C "$origin" commit --quiet -m old
git_quiet -C "$origin" tag 0.0.1
echo "# pinned" >> "$origin/emsdk"
git_quiet -C "$origin" commit --quiet -am pinned
git_quiet -C "$origin" tag "$version"
git_quiet clone --quiet --depth 1 --branch 0.0.1 "file://$origin" "$work/stale-emsdk" 2> /dev/null

record="$work/installed-at"
PATH="$work/bin:$PATH" EMSDK_DIR="$work/stale-emsdk" EMSDK_RECORD="$record" \
    "$root/scripts/build-wasm.sh" > /dev/null 2>&1 || true
if [ "$(cat "$record" 2> /dev/null || true)" != "$version" ]; then
    echo "FAIL: an older emsdk checkout was installed from, not moved to tag $version" >&2
    exit 1
fi
echo "ok: an older emsdk checkout is moved to the pinned tag before install"
