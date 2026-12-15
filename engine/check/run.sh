#!/usr/bin/env bash
# Proves the Rust slab kernel computes the same grains as the TypeScript one, bit for bit, then
# times both. Usage: engine/check/run.sh [grains] [steps] [ghost share] [path to dirt_core.wasm]
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$here/../.."
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/kernels.ts" --format esm -o "$out/kernels.mjs" >/dev/null
cp "$here/compare.mjs" "$out/compare.mjs"
node "$out/compare.mjs" "${1:-3000}" "${2:-300}" "${3:-0.1}" "${4:-$root/src/sim/wasm/dirt_core.wasm}"
rm -rf "$out"
