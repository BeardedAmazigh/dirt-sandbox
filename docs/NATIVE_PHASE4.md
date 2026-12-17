# Native engine, Phase 4: simulation migration

Phase 4 of the plan in `NATIVE_ENGINE_AUDIT.md` §12: the simulation moves to the native stack, piece by
piece, each piece checked against the browser game, which stays unchanged on `main` as the reference.
Rendering, machines, audio and UI are Phase 6.

Each step has its own branch, made from the one before it:

| Step | Branch | Content |
|---|---|---|
| 4.1 | `native/phase4-mapgen` | Map generation |
| 4.2 | (next) | Terrain wired to Rapier: collider tiles from the native terrain, through the FFI |
| 4.3 | | Soil grains: the GPU path and `dirt_core`'s CPU path |
| 4.4 | | One simulation loop in the app: fixed steps, terrain edits, slumping, water, grains |

Status levels as in Phase 3: **builds**, **correct** (CI, against the browser), **faster** (only
real-hardware benchmarks can say).

## 4.1 Map generation

`native/src/terrain/mapgen.{hpp,cpp}` is a line-for-line port of `src/mapgen.ts`, `src/noise.ts` and
the map part of the `Terrain` constructor. That covers:

- the landform (meadow, hills, massif, mountain ring, heath dunes, lake basin);
- the river (its centre line, levels that never rise downstream, and channel profile);
- the quarry bench;
- the road (spline, grade, bridge) and its distance grid;
- the yard and farm pads, and the fields;
- soil depth, outcrops and sand;
- the functions scenery uses: `fertile`, `developed`, `oldForestAt`, and `riverPath` for the water mesh.

`mapgen::build_map()` returns the 11 terrain fields, ready for `terrain::TerrainT` (3.3).

### Exactness

The port keeps the browser's arithmetic. It computes in doubles with the same order of operations and
no fused multiply-adds, and rounds to float wherever the browser stores into a `Float32Array`.
JavaScript's `Math.round`, `Math.hypot`, `Math.max` and `Math.min` (signed zeros included) and the
`|0` conversions in `hash2` are reproduced.

Trigonometry needed care:

- V8 (node 22) computes `Math.sin`, `Math.cos` and `Math.atan2` with fdlibm. glibc's `std::sin` and
  `std::cos` differ from it on about 3% of inputs, and MSVC's differ again.
- `native/src/terrain/js_trig.hpp` is therefore a port of fdlibm 5.3 (Sun's permissive licence, notice
  kept). It gives identical bits on Windows and Linux.
- Newer Chrome builds can use a different `sin`/`cos`. A browser on those can then differ from node by
  an ulp in a few vertices. The reference here is node's V8.

### Tests (`tests/mapgen_tests.cpp`, `tests/reference/make_mapgen_reference.ts`)

The generator builds the browser's real map in node and records:

- every field of the whole 2049 × 2049 map, as FNV-1a hashes in 65 bands of 32 rows, plus a sample of
  raw values every 97th vertex to show where any difference lies;
- 181,285 values from the mapgen functions: 6,000 points on the map, 1,500 out to ±900 m for the
  distant scenery, and points around the road; plus the whole road path, the river path and the pad
  heights;
- `sin`, `cos` and `atan2` on 2 million inputs each, aimed at fdlibm's branch edges, hashed bit by bit.

Result (Linux, local): **every band of every field identical**, built on 1 thread and on 4. All
probe values and all trig results match.

The test was checked by breaking the port on purpose:

- caught: a river depth changed by 1e-10 (368 probe values and 8 field bands); fdlibm's cosine
  polynomial branch moved; atan's range split moved;
- not caught, because the change makes no difference: the road rut threshold (ruts only occur where
  pavedK is already 255); the order of a multiplication by 2; fdlibm's `qx` constant and its
  second-pass reduction, which only decide how exactly a value is computed.

### Speed (Linux VM, 4 threads; indicative only)

| | Time |
|---|---|
| browser (node, 1 thread) | 3.5 s for the map |
| native, 1 thread | 1.7 s |
| native, 4 threads | 0.5 s (rows shared out; the result is bit-identical) |
