#!/usr/bin/env bash
# Build the C ABI to WebAssembly with Emscripten and copy it to web/src/wasm/generated/.
# Installs and activates the emsdk version pinned in wasm/EMSDK_VERSION under ~/.cache/emsdk
# (override with EMSDK_DIR) if it is missing. Usage: scripts/build-wasm.sh
set -euo pipefail
cd "$(dirname "$0")/.."

version="$(tr -d '[:space:]' < wasm/EMSDK_VERSION)"
emsdk_dir="${EMSDK_DIR:-$HOME/.cache/emsdk}"

if [ ! -x "$emsdk_dir/emsdk" ]; then
    git clone --depth 1 https://github.com/emscripten-core/emsdk.git "$emsdk_dir"
fi
# Install is idempotent; activate writes the config that emsdk_env.sh reads.
"$emsdk_dir/emsdk" install "$version"
"$emsdk_dir/emsdk" activate "$version"
# construct_env prints the PATH and EMSDK variable exports for the active SDK; evaluating it
# avoids sourcing emsdk_env.sh.
eval "$(EMSDK_QUIET=1 "$emsdk_dir/emsdk" construct_env)"

emcmake cmake --preset wasm
cmake --build --preset wasm

out=web/src/wasm/generated
mkdir -p "$out"
cp build/wasm/wasm/coaster.mjs build/wasm/wasm/coaster.wasm wasm/coaster.d.mts "$out/"
ls -l "$out"
