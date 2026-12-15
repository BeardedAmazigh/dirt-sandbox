#!/usr/bin/env bash
# Proves the Rust slab kernel (whole map and tiles) and coordinator compute the same as the
# TypeScript ones, bit for bit, then times them. Usage: engine/check/run.sh [grains] [steps] [ghost share] [path to dirt_core.wasm]
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$here/../.."
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/kernels.ts" --format esm -o "$out/kernels.mjs" >/dev/null
cp "$here/compare.mjs" "$here/coord.mjs" "$out/"
wasm="${4:-$root/src/sim/wasm/dirt_core.wasm}"
node "$out/compare.mjs" "${1:-3000}" "${2:-300}" "${3:-0.1}" "$wasm"
node "$out/coord.mjs" "$wasm"
rm -rf "$out"
