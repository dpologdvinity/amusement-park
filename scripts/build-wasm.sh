#!/usr/bin/env bash
# Build the C ABI to WebAssembly with Emscripten and copy it to web/src/wasm/generated/.
# Installs and activates the emsdk version pinned in wasm/EMSDK_VERSION under ~/.cache/emsdk
# (override with EMSDK_DIR) if it is missing; emsdk itself is cloned at the git tag of that same
# version, so one file pins both the SDK scripts and the toolchain. CI caches EMSDK_DIR.
# Usage: scripts/build-wasm.sh
set -euo pipefail
cd "$(dirname "$0")/.."

version="$(tr -d '[:space:]' < wasm/EMSDK_VERSION)"
emsdk_dir="${EMSDK_DIR:-$HOME/.cache/emsdk}"

if [ ! -x "$emsdk_dir/emsdk" ]; then
    # emsdk tags its releases with the Emscripten version number (e.g. 7.0.3).
    git clone --depth 1 --branch "$version" https://github.com/emscripten-core/emsdk.git "$emsdk_dir"
fi
# Install is idempotent; activate writes the config that emsdk_env.sh reads.
"$emsdk_dir/emsdk" install "$version"
"$emsdk_dir/emsdk" activate "$version"
# construct_env prints the PATH and EMSDK variable exports for the active SDK; evaluating it
# avoids sourcing emsdk_env.sh. Capture it first: `eval "$(...)"` would hide a failing command.
if ! env_exports="$(EMSDK_QUIET=1 "$emsdk_dir/emsdk" construct_env)"; then
    echo "build-wasm: emsdk construct_env failed (is $version installed and activated?)" >&2
    exit 1
fi
eval "$env_exports"

emcmake cmake --preset wasm
cmake --build --preset wasm

out=web/src/wasm/generated
mkdir -p "$out"
cp build/wasm/wasm/coaster.mjs build/wasm/wasm/coaster.wasm wasm/coaster.d.mts "$out/"
ls -l "$out"
