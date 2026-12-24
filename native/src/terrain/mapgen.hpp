// The world's shape: a line-for-line port of src/mapgen.ts and src/noise.ts (pure functions of x, z in
// metres), and the map build of the browser's Terrain constructor. Bit-exact with the browser (doubles,
// JavaScript's Math semantics, Float32Array rounding where the browser stores floats); see
// tests/mapgen_tests.cpp.
#pragma once

#include <cstdint>
#include <vector>

#include "terrain/terrain_store.hpp"

namespace core { class Jobs; }

namespace mapgen {

constexpr double MAP_HALF = 256, ROAD_HALF = 3.2;

// noise.ts
double value_noise(double x, double y);
double fbm(double x, double y, int octaves = 4);

struct RiverInfo { double sd, half_w, level; };
struct LakeInfo { double level, d; };
struct RoadInfo { double d, y; };  // y is meaningful only where d < 1e8
struct Pad { double cx, cz, hx, hz, y; enum Kind { Yard, Farm, Hangar } kind; };
struct Field { double x0, z0, x1, z1; enum Crop { Corn, Wheat } crop; };
struct RoadPoint { double x, z, y, dx, dz, s; };
struct RiverPoint { double x, z, level, half_w, dx, dz; };

/// The map's derived tables (river levels, lake level, road grid, pad heights), built once on first
/// use as in the browser. Call init() before using the functions from several threads.
void init();

/// The game's map: the lake, its shore and the land round it lifted so the lake stands above the river, a
/// rim holding it in until a canal is cut (docs/NATIVE_MISSION.md). Off by default: the browser's map, bit
/// for bit, which every parity test uses. Call before anything uses the map; throws after.
void use_highland(bool on);
bool highland();
/// The highland's shape (for tools/tests only, before first use): lift (m), full lift out to lakeD `full`,
/// none past `end`; rim height above the level, from lakeD `rim0` to `rim1`, `wall` more away from the river.
void tune_highland(double lift, double full, double end, double rim, double rim0, double rim1, double wall);

RiverInfo river_at(double x, double z);
double water_at(double x, double z);
std::vector<RiverPoint> river_path(double x0, double x1, double step);
LakeInfo lake_at(double x, double z);
double heath_at(double x, double z);
double old_forest_at(double x, double z);
double outcrop(double x, double z);
double land_at(double x, double z);
double finish_surface(double x, double z, double land);
double surface_at(double x, double z);
double soil_noise(double x, double z);
double soil_depth_at(double x, double z, double surf, double slope, double outc, double noise);
bool fertile(double x, double z, double surf, double slope);
const std::vector<RoadPoint>& road_path();
RoadInfo road_at(double x, double z);
const Pad* pad_at(double x, double z, double margin = 0);
const Field* field_at(double x, double z, double margin = 0);
bool developed(double x, double z, double margin = 0);
const std::vector<Pad>& pads();
const std::vector<Field>& fields();

/// The game's hangar site (the highland map only): a level pad in the start meadow, the building along its -z side, its
/// doors facing +z over an asphalt apron. Every machine starts before a door of its own, facing out; the walking
/// excavator's bay is two wide. Bays count from the -x end: from the apron, left to right.
struct HangarSite {
    static constexpr double CX = 59.5, CZ = 24, HX = 65.5, HZ = 30;   // the pad
    static constexpr double BAY = 7, BAYS = 18, X0 = CX - BAYS / 2 * BAY;  // so many bays wide, from X0
    static constexpr double BACK = -5, DOORS = 15;                 // the building's back and front walls (z)
    static constexpr double EAVES = 10.5, RIDGE = 13;               // m above the pad
    static constexpr int SPOTS = 17, WIDE = 12;                    // the wide bay is spot WIDE (counting from 0)
    static constexpr double width(int spot) { return spot == WIDE ? 2 * BAY : BAY; }
    static constexpr double x(int spot) { return X0 + BAY * (spot + 0.5) + (spot == WIDE ? BAY / 2 : spot > WIDE ? BAY : 0); }
};
/// The waterfall that feeds the lake (the highland map only): out of the mountain's wall, down to a stream over the rock
/// terrace, and off its edge into a cove of the lake. Water's surface along its middle, from the top.
struct FallPoint { double x, y, z, half_w; };
const std::vector<FallPoint>& waterfall();
/// Codes of Fields::paved: 1 road, 2 yard, 3 farmyard, 4 corn, 5 wheat, and the hangar's asphalt.
constexpr uint8_t PAVED_ASPHALT = 6;
/// Ground that does not take prints or ruts (made ground, but for the fields).
constexpr bool hard_paved(uint8_t code) { return (code >= 1 && code <= 3) || code == PAVED_ASPHALT; }

/// The Terrain constructor's map: every field as the browser fills it before any play. Rows are
/// shared out over `jobs` when given (the functions are pure, so the result is the same).
/// On the game's map (highland) hard rock stands bare on part of the cliffs, steep slopes and ridges, and goes on under the
/// earth beside it, ever deeper: no machine digs it, the rock breaker breaks it. `bed` keeps where the browser's thin soil
/// ends (on bare rock, its surface).
terrain::Fields build_map(core::Jobs* jobs = nullptr);

}  // namespace mapgen
