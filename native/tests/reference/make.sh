#!/usr/bin/env bash
# Regenerates the native tests' reference data from the browser game's own code (needs npm ci at the root).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$here/../../.."
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_slump_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"
# The water reference runs the browser's WebGL2 water in headless Chromium (needs Playwright's Chromium).
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_water_reference.ts" --format iife --platform browser -o "$out/water.js" >/dev/null
node "$here/run_water_reference.mjs" "$out/water.js" "$here/../data"
rm -rf "$out"
# The terrain reference builds the browser's real map and Terrain in node (about 5 s).
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_terrain_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"
# The map generation reference builds the browser's real map in node and probes every mapgen function.
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_mapgen_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"
# The collider reference runs the browser's Terrain and Rapier world on the real map with bodies and edits.
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_colliders_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"
# The grains reference runs the browser's GranularSim (synchronous backend: coordinator plus 4 slabs) on the real map.
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_grains_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"
