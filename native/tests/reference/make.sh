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
# It also writes the solver's input stream, which the browser's own GPU solver (src/gpu/grainsGpu.ts) is then fed
# in headless Chromium (WebGPU on its software adapter): grains_stream.f32 and grains_gpu_ref.f32.
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_grains_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && GRAINS_STREAM="$out" node "$out/make.mjs" "$here/../data")
"$root/node_modules/.bin/rolldown" "$here/grains_gpu_page.ts" --format iife --platform browser -o "$out/page.js" >/dev/null
node "$here/run_grains_gpu_reference.mjs" "$out/page.js" "$out" "$here/../data"
rm -rf "$out"
# The starting water: the browser's WaterSim constructor (river and lake) over the real map, in node.
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_water_init_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"
# The game loop: the browser's Terrain, Rapier world, GranularSim (synchronous soil threads) and starting water,
# run in the browser's own order (src/main.ts) on a river bank of the real map, in node.
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_world_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"
# The ground's per-vertex colours: the browser's Terrain.colorFor over the real map, in six windows before and
# after a script of edits and over the whole map at a stride, in node.
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_ground_colour_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"
# The trees the browser's Forest constructor places on the real map, and the two model packs as its
# loadModelPack leaves them, in node.
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_forest_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"

# The boulders, big rocks and far terrain (scenery.ts): rocks_ref.bin.
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_rocks_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"

# Math.pow (js_pow.hpp): pow_ref.bin.
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_pow_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"
# Math.exp, expm1, tanh, tan (js_exp.hpp): math_ref.bin.
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_math_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"

# The machine rigs (src/*Model.ts): machines_ref.bin.
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_machines_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"
# The driving reference runs the browser's Car and DumpTruck on the real map (about 10 s): driving_ref.f64.
out="$(mktemp -d)"
"$root/node_modules/.bin/rolldown" "$here/make_driving_reference.ts" --format esm --platform node -o "$out/make.mjs" >/dev/null
(cd "$root" && node "$out/make.mjs" "$here/../data")
rm -rf "$out"
