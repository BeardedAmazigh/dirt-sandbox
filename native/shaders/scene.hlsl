// The game's 3D view (Phase 6.1): the browser's scene drawn straight from the simulation's GPU buffers.
//   sky:    a full-screen triangle at the far plane, the browser's sky shader (scenery.ts createSky).
//   ground: the browser's 64-cell chunks at four levels of detail, by vertex pulling: heights from the
//           ground mirror (rock + soil + loose), colours from the packed per-vertex colours (the browser's
//           colorFor, bit for bit before packing), normals and skirts as Terrain.fillChunk.
//   water:  the GPU water's depths, as a surface over the ground (a stand-in until watershade, Phase 6.2).
//   grains: the grains in play, as small flat-shaded octahedra in the browser's dirt tints (dirt.ts).
// Lighting is three.js's for a MeshStandardMaterial's diffuse part: a hemisphere light and the sun, each
// times albedo / pi, then three.js's linear fog (scenery.ts). Colours stay linear and unclamped here; the
// composite pass grades and encodes them (composite.hlsl). A second target takes what each pixel shows
// (sky 0, ground 1, water 2, grain 3, tree 4, rock 5) for the smoke checks.
#include "common.hlsli"

#define RS "CBV(b0), RootConstants(num32BitConstants=4, b1), SRV(t0), SRV(t1), SRV(t2), SRV(t3), SRV(t4), SRV(t5), SRV(t6), SRV(t8), SRV(t9), SRV(t10), SRV(t11), SRV(t12), " \
           "DescriptorTable(SRV(t7), visibility=SHADER_VISIBILITY_PIXEL), SRV(t13), " \
           "StaticSampler(s0, filter=FILTER_COMPARISON_MIN_MAG_LINEAR_MIP_POINT, addressU=TEXTURE_ADDRESS_BORDER, " \
           "addressV=TEXTURE_ADDRESS_BORDER, borderColor=STATIC_BORDER_COLOR_OPAQUE_WHITE, comparisonFunc=COMPARISON_LESS_EQUAL, " \
           "visibility=SHADER_VISIBILITY_PIXEL)"

cbuffer Frame : register(b0) {
    row_major float4x4 view_proj;
    float3 eye;            float time;
    float3 cam_right;      float tan_half;
    float3 cam_up;         float aspect;
    float3 cam_forward;    float cell;
    float3 sun_dir;        float half_extent;   // towards the sun
    float3 sky_top;        float fog_near;
    float3 sky_horizon;    float fog_far;
    float3 fog_colour;     float hemi_intensity;
    float3 hemi_sky;       float sun_intensity;
    float3 hemi_ground;    uint verts;
    float3 sun_colour;     float grain_r;
    uint chunks;           uint n_grains;       float contour_on;   float contour_step;
    row_major float4x4 light_view_proj;  // the sun's shadow camera (scenery.ts: 45 m either side, 1 .. 220 m)
    float shadow_on;       float shadow_texel;  float asphalt_on;    float pad2;  // asphalt_on: the game's map (its hangar's apron)
};
cbuffer Draw : register(b1) {
    uint first;  // this draw's first entry in the chunk list
    uint lod_step;   // vertex step of its level of detail (1, 2, 4, 8)
    uint lod_cells;  // cells a side of its chunks (64 / lod_step)
    uint kind;
};
StructuredBuffer<float> rock : register(t0);
StructuredBuffer<float> soil : register(t1);
StructuredBuffer<float> loose : register(t2);
StructuredBuffer<uint2> colours : register(t3);
StructuredBuffer<float2> water : register(t4);   // per fine water cell: wet, depth
StructuredBuffer<uint> chunk_list : register(t5);
StructuredBuffer<float4> grains : register(t6);   // x, y, z, unused
Texture2D<float> shadow_map : register(t7);
StructuredBuffer<float4> water_flux : register(t8);  // per fine water cell: outflow +x, -x, +z, -z (m3/s)
StructuredBuffer<float> water_bed : register(t9);    // per fine water cell: the bed under the water (m)
struct ModelVertex { float3 p; float3 c; float3 n; };
StructuredBuffer<ModelVertex> model_vertices : register(t10);  // the model packs' unshared triangles
// The instances of this draw's models: a tree is two (position, yaw; tint, scale), a rock five (the three
// rows of its matrix, translation in w; tint and kind; a height range).
StructuredBuffer<float4> instances : register(t11);
StructuredBuffer<uint> tree_list : register(t12);              // this draw's instances, from `first`
struct FarVertex { float3 p; float3 c; float3 n; float rocky; };
StructuredBuffer<FarVertex> far_vertices : register(t13);      // the land beyond the map (createFarTerrain)
SamplerComparisonState shadow_cmp : register(s0);

static const float PI = 3.14159265358979;

struct Targets {
    float4 colour : SV_Target0;
    uint what : SV_Target1;
    // The browser's outline pass (render.ts): the surface normal (* 0.5 + 0.5) and a flag, 0.5 for the
    // ground (LAYER_TERRAIN), 1 for outlined objects (LAYER_OUTLINE), 0 where neither is drawn.
    float4 normal : SV_Target2;
};
float4 outline_normal(float3 n, float flag) { return float4(normalize(n) * 0.5 + 0.5, flag); }

float height(uint ix, uint iz) {
    uint i = iz * verts + ix;
    return rock[i] + soil[i] + loose[i];
}

float h21(float2 p) { return frac(sin(dot(p, float2(127.1, 311.7))) * 43758.5453); }
float vn(float2 p) {
    float2 i = floor(p), f = frac(p);
    f = f * f * (3.0 - 2.0 * f);
    return lerp(lerp(h21(i), h21(i + float2(1, 0)), f.x), lerp(h21(i + float2(0, 1)), h21(i + float2(1, 1)), f.x), f.y);
}

// ---- The native view's own look (docs/NATIVE_PHASE7.md 7.7): the browser's scene, in more natural light.
// The palette: orange earth towards brown, bright green towards the olive of meadows; everything else as it is.
float3 natural(float3 c) {
    float l = dot(c, float3(0.2126, 0.7152, 0.0722));
    float earth = saturate((c.r - c.g) / max(c.r, 1e-4) * 1.6 - 0.35);
    c = lerp(c, l * float3(1.62, 0.92, 0.5), earth * 0.7);
    float green = saturate((c.g - max(c.r, c.b)) / max(c.g, 1e-4) * 1.5);
    return lerp(c, l * float3(0.86, 1.08, 0.42), green * 0.5);
}
// Meadows are not one green: broad lighter and darker sweeps, and drier patches.
float3 meadow(float3 c, float2 xz) {
    float green = saturate((c.g - max(c.r, c.b)) / max(c.g, 1e-4) * 2.0);
    float a = vn(xz * 0.03 + 3.7) * 0.65 + vn(xz * 0.085) * 0.35, b = vn(xz * 0.055 + 41.0) * 0.6 + vn(xz * 0.21 + 9.0) * 0.4;
    float3 m = c * lerp(0.74, 1.2, a);
    m = lerp(m, m * float3(1.42, 1.06, 0.72), smoothstep(0.45, 0.8, b) * 0.6);
    return lerp(c, m, green);
}
// The clouds' shadows drifting over the land.
float cloud_shade(float2 xz) {
    float2 p = xz * 0.0065 + time * float2(0.011, 0.005);
    return 1 - 0.42 * smoothstep(0.52, 0.74, vn(p) * 0.68 + vn(p * 2.3 + 5.1) * 0.32);
}
// The sky a surface mirrors (paint, steel, wet ground): the sky's own colours above, the land below, blurred by the
// surface's roughness; Karis' fit of the environment BRDF.
float3 sky_mirrored(float3 n, float3 world, float3 f0, float roughness) {
    float3 v = normalize(eye - world), r = reflect(-v, n);
    float3 up = lerp(sky_horizon, sky_top, pow(saturate(r.y), 0.45)), land = hemi_ground * 0.45;
    float3 env = lerp(land, up, smoothstep(-0.25 - roughness * 0.3, 0.15 + roughness * 0.3, r.y));
    float4 k = roughness * float4(-1, -0.0275, -0.572, 0.022) + float4(1, 0.0425, 1.04, -0.04);
    float a = min(k.x * k.x, exp2(-9.28 * saturate(dot(n, v)))) * k.x + k.y;
    float2 ab = float2(-1.04, 1.04) * a + k.zw;
    return env * (f0 * ab.x + ab.y);
}

// The sun's shadow at a point (1 lit, 0 in shadow): three.js's DirectionalLightShadow with bias -0.0004 and
// normal bias 0.04 (scenery.ts), filtered over 3 x 3 bilinear comparisons (PCFSoftShadowMap). Outside the
// shadow camera's box, lit.
float sun_map(float3 world, float3 normal) {
    if (shadow_on < 0.5) return 1;
    float4 p = mul(float4(world + normal * 0.04, 1), light_view_proj);
    float2 uv = p.xy * float2(0.5, -0.5) + 0.5;
    float z = p.z - 0.0004;
    if (any(uv < 0) || any(uv > 1) || z > 1) return 1;
    float s = 0;
    for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x) s += shadow_map.SampleCmpLevelZero(shadow_cmp, uv + float2(x, y) * shadow_texel, z);
    // The box's edge fades out rather than showing as a line on the ground.
    float2 e = smoothstep(0.88, 1.0, abs(p.xy));
    return lerp(s / 9, 1, max(e.x, e.y));
}
float sun_shadow(float3 world, float3 normal) { return sun_map(world, normal) * cloud_shade(world.xz); }

// three.js: irradiance from the hemisphere and the sun, times the Lambert BRDF (albedo / pi).
float3 lit(float3 albedo, float3 n, float shadow) {
    float3 hemi = lerp(hemi_ground, hemi_sky, 0.5 * n.y + 0.5) * hemi_intensity;
    float3 sun = sun_colour * sun_intensity * saturate(dot(n, sun_dir)) * shadow;
    return albedo / PI * (hemi + sun);
}
// three.js Fog: linear in view depth, with a smoothstep.
float3 fogged(float3 c, float3 world) {
    float3 ray = world - eye;
    float depth = dot(ray, cam_forward);
    // The haze is lit by the sun: warmer towards it.
    float s = pow(saturate(dot(normalize(ray), sun_dir)), 5.0);
    return lerp(c, lerp(fog_colour, float3(1.02, 0.83, 0.6), s * 0.5), smoothstep(fog_near, fog_far, depth));
}

// ---------------------------------------------------------------- sky
struct SkyOut {
    float4 pos : SV_Position;
    float2 ndc : NDC;
};

[RootSignature(RS)]
SkyOut sky_vs(uint id : SV_VertexID) {
    float2 uv = float2((id << 1) & 2, id & 2);
    SkyOut o;
    o.ndc = uv * float2(2, -2) + float2(-1, 1);
    o.pos = float4(o.ndc, 0, 1);  // depth 0: the far plane (reversed depth)
    return o;
}

float fbm(float2 p) {
    float s = 0.0, a = 0.5;
    for (int i = 0; i < 5; i++) {
        s += vn(p) * a;
        p = p * 2.03 + 17.1;
        a *= 0.5;
    }
    return s;
}

[RootSignature(RS)]
Targets sky_ps(SkyOut i) {
    float3 d = normalize(cam_forward + i.ndc.x * tan_half * aspect * cam_right + i.ndc.y * tan_half * cam_up);
    float y = d.y, t = pow(saturate(y), 0.45);
    float sd = max(dot(d, sun_dir), 0.0);
    const float3 warm = float3(1.0, 0.85, 0.64);
    float3 col = lerp(sky_horizon, sky_top, t);
    col = lerp(col, col * 0.55 + warm * 0.5, pow(sd, 5.0) * 0.4 * (1.0 - t * 0.5));
    col += warm * (pow(sd, 40.0) * 0.22 + pow(sd, 350.0) * 0.7);
    col += float3(1.0, 0.97, 0.9) * smoothstep(0.9993, 0.9996, sd) * 3.0;
    if (y < 0.0) col = lerp(sky_horizon, sky_horizon * 0.9, saturate(-y * 4.0));
    if (y > 0.0) {
        float fadeH = smoothstep(0.0, 0.2, y);
        float2 pc = d.xz / (y + 0.06) * 0.45 + float2(time * 0.006, time * 0.002);
        float ci = smoothstep(0.56, 0.86, fbm(pc * float2(0.5, 2.6) + 3.3)) * 0.3 * smoothstep(0.08, 0.35, y);
        col = lerp(col, float3(1.0, 0.99, 0.97), ci);
        float2 p = d.xz / (y + 0.1) * 1.3 + float2(time * 0.01, time * 0.004);
        float2 w = float2(fbm(p * 0.55 + 1.7), fbm(p * 0.55 + 9.2));
        float n = fbm(p * 0.9 + w * 1.1);
        float dens = smoothstep(0.52, 0.68, n);
        if (dens > 0.0) {
            float ns = fbm((p + sun_dir.xz * 0.22) * 0.9 + w * 1.1);
            float shade = saturate((ns - n) * 5.0 + 0.45);
            float core = smoothstep(0.6, 0.85, n);
            float3 cloud = lerp(float3(1.0, 0.985, 0.95), float3(0.6, 0.66, 0.76), saturate(shade * 0.7 + core * 0.25));
            cloud += warm * pow(sd, 6.0) * (1.0 - core) * 0.5;
            cloud = lerp(sky_horizon * 1.03, cloud, fadeH);
            col = lerp(col, cloud, dens * 0.96 * lerp(0.6, 1.0, fadeH));
        }
    }
    Targets o;
    o.colour = float4(col, 1);
    o.what = 0;
    o.normal = 0;
    return o;
}

// ---------------------------------------------------------------- ground
// The chunk vertex `id` of this draw's level of detail: grid vertex (k, j), or a skirt hanging below one.
void chunk_vertex(uint id, uint instance, out uint ix, out uint iz, out bool skirt) {
    uint row = lod_cells + 1, gv = row * row;
    uint k, j;
    skirt = id >= gv;
    if (!skirt) {
        k = id % row;
        j = id / row;
    } else {
        uint s = id - gv, side = s / row, t = s % row;
        // skirtGrid
        if (side == 0) { k = t; j = 0; }
        else if (side == 1) { k = lod_cells; j = t; }
        else if (side == 2) { k = t; j = lod_cells; }
        else { k = 0; j = t; }
    }
    uint c = chunk_list[first + instance];
    ix = (c % chunks) * 64 + k * lod_step;
    iz = (c / chunks) * 64 + j * lod_step;
}

struct GroundOut {
    float4 pos : SV_Position;
    float3 world : WORLD;
    float3 normal : NORMAL;
    float3 colour : COLOR;
    float3 rocky_loose_bare : SURFACE;
};

[RootSignature(RS)]
GroundOut ground_vs(uint id : SV_VertexID, uint instance : SV_InstanceID) {
    uint ix, iz;
    bool skirt;
    chunk_vertex(id, instance, ix, iz, skirt);
    uint n = verts - 1;
    float h = height(ix, iz);
    // fillChunk's normal: central differences over the level of detail's step.
    float hl = height(ix >= lod_step ? ix - lod_step : 0, iz), hr = height(min(n, ix + lod_step), iz);
    float hd = height(ix, iz >= lod_step ? iz - lod_step : 0), hu = height(ix, min(n, iz + lod_step));
    GroundOut o;
    o.normal = normalize(float3(hl - hr, 2 * lod_step * cell, hd - hu));
    o.world = float3(ix * cell - half_extent, h - (skirt ? 0.6 + lod_step * 0.9 : 0), iz * cell - half_extent);
    o.pos = mul(float4(o.world, 1), view_proj);
    uint2 p = colours[iz * verts + ix];
    o.colour = float3(f16tof32(p.x), f16tof32(p.x >> 16), f16tof32(p.y));
    o.rocky_loose_bare = float3(p.y >> 31, ((p.y >> 16) & 255) / 255.0, ((p.y >> 24) & 127) / 127.0);
    return o;
}

// The browser's ground material (terrain.ts groundMaterial): a MeshStandardMaterial (roughness 0.95) on
// the vertex colours, with procedural detail drawn per pixel in world space. Ported line for line.
static const float3 ROCK = float3(0.40198, 0.36131, 0.29614);
static const float3 ROCK_DARK = float3(0.19807, 0.17465, 0.14413);
static const float3 ROCK_WARM = float3(0.39157, 0.28744, 0.19462);
static const float3 ROCK_HIGH = float3(0.59720, 0.57112, 0.50888);
static const float3 DIRT_A = float3(0.31399, 0.09084, 0.03190);
static const float3 GRASS_A = float3(0.07819, 0.19462, 0.02956);

// Coverage of a line every `stepm` metres of height, about `px` pixels wide, anti-aliased (contourLine).
float contour_line(float h, float stepm, float px) {
    float f = h / stepm, w = fwidth(f);
    float d = abs(frac(f + 0.5) - 0.5) / max(w, 1e-5);
    return (1.0 - smoothstep(px * 0.5, px * 0.5 + 1.0, d)) * (1.0 - smoothstep(0.15, 0.4, w));
}
// lumps of soil: rounded crumbs on a jittered grid. x: height (0 in the gaps, up to 1), y: id; g: slope of the dome
float3 lumps(float2 p, float fill, out float2 g) {
    float2 i = floor(p), f = p - i;
    float best = 0.0, id = 0.0; g = float2(0, 0);
    for (int y = -1; y <= 1; y++) for (int x = -1; x <= 1; x++) {
        float2 c = float2(float(x), float(y));
        float2 k = i + c;
        float a = h21(k), b = h21(k + 17.3), e = h21(k + 5.1);
        if (e > fill) continue;
        float2 r = f - c - 0.2 - float2(a, b) * 0.6;
        float ang = a * 6.28, cs = cos(ang), sn = sin(ang);
        r = float2(cs * r.x - sn * r.y, sn * r.x + cs * r.y) * float2(1.0, 1.0 + b * 0.6);
        float R = 0.3 + 0.42 * h21(k + 9.7);
        // a rounded, slightly angular outline
        float d = (length(r) * 0.45 + max(abs(r.x), abs(dot(abs(r), float2(0.5, 0.866)))) * 0.62) / R;
        d *= 0.86 + 0.28 * vn(p * 3.1);
        if (d >= 1.0) continue;
        float h = (1.0 - d * d) * (0.5 + 0.5 * R / 0.72);
        if (h > best) { best = h; id = e / fill; float2 q = r * float2(1.0, 1.0 + b * 0.6); g = float2(cs * q.x + sn * q.y, -sn * q.x + cs * q.y) / (R * R); }
    }
    return float3(best, id, 0.0);
}
// The earth's look (the game's own: smooth clay with crumbs in it, dark topsoil in torn patches, clods where it is loose). q: metres over the surface; sun2: the sun's direction in q's axes (over its height); foot: metres a pixel covers.
// Returns the albedo; bump: the slope of the relief in q; open: how lit by the sun (its own small shadows).
float3 earth(float2 q, float2 sun2, float foot, float loose, float edge, float wall, out float2 bump, out float open) {
    float3 CLAY = float3(0.4, 0.158, 0.082), CLAY2 = float3(0.3, 0.108, 0.056), HUMUS = float3(0.105, 0.048, 0.027), CLOD = float3(0.46, 0.2, 0.108);
    float broad = vn(q * 0.35 + 3.1), mid = vn(q * 1.1 + 7.0), fine = vn(q * 3.7 + 1.3), grit = vn(q * 14.0);
    float3 col = lerp(CLAY2, CLAY, smoothstep(0.2, 0.8, broad * 0.6 + mid * 0.4)) * (0.9 + 0.2 * fine);
    col *= 0.94 + 0.12 * grit;
    // dark topsoil in torn patches and crumbs of it scattered over the clay
    float region = vn(q * 0.16 + 21.0) * 0.7 + vn(q * 0.5 + 4.0) * 0.3;
    float torn = (mid - 0.5) * 0.5 + (fine - 0.5) * 0.42 + (grit - 0.5) * 0.16;
    float dark = max(region + torn * 0.8 - 0.67 - wall * 0.08 - loose * 0.2, edge + torn - 0.35);
    float humus = smoothstep(-0.015, 0.025, dark);
    col = lerp(col, HUMUS * (0.8 + 0.5 * mid), humus);
    open = 1.0; bump = float2(0, 0);
    bump += float2(vn(q * 1.1 + float2(7.05, 7.0)) - mid, vn(q * 1.1 + float2(7.0, 7.05)) - mid) * 2.2;  // soft undulations
    // two sizes of lumps: crumbs everywhere (dense in topsoil and loose soil), clods where it is loose
    for (int k = 0; k < 2; k++) {
        float s = k == 0 ? lerp(4.6, 3.4, loose) : 9.5;
        float keep = 1.0 - smoothstep(0.25, 0.7, foot * s);
        if (keep <= 0.0) continue;
        float fill = k == 0 ? max(lerp(0.07, 0.95, loose), humus * 0.5) : lerp(max(0.1, loose * 0.8), 0.92, humus);
        float2 g, g2; float2 p = q * s + (k == 0 ? 0.0 : 31.7);
        float3 l = lumps(p, fill, g);
        float on = smoothstep(0.0, 0.18, l.x) * keep;
        float3 tone = lerp(col, humus > 0.5 ? HUMUS * 1.35 : lerp(CLAY, CLOD, loose), 0.6) * (0.8 + 0.4 * l.y);
        if (l.y > 0.93) tone = lerp(tone, humus > 0.5 ? CLAY2 * 0.6 : HUMUS * 1.8, 0.75);
        col = lerp(col, tone, on);
        bump += g * on * (k == 0 ? 0.42 : 0.34);
        // the shadow of the lump towards the sun, and the gap round each
        float3 o = lumps(p + sun2 * 0.3, fill, g2);
        open *= 1.0 - 0.6 * keep * smoothstep(0.05, 0.3, o.x - l.x - 0.22);
        col *= 1.0 - 0.3 * keep * fill * (1.0 - smoothstep(0.0, 0.22, l.x));
    }
    return col;
}

// The hangar's apron (mapgen::HangarSite: the same numbers): asphalt with its bay lines, a hatched strip, a crossing and a
// lane line, worn and cracked, with puddles. `wet`: how much a puddle covers here; the relief's slope in bump.
static const float AP_X0 = -3.5, AP_BAY = 7.0, AP_DOORS = 15.0, AP_WIDE = 13.0;
float band(float d, float half_w, float soft) { return 1.0 - smoothstep(half_w - soft, half_w + soft, abs(d)); }
float3 asphalt(float2 p, float foot, out float wet, out float2 bump) {
    float soft = max(0.012, foot * 0.7), near = 1.0 - smoothstep(0.012, 0.05, foot);
    float broad = vn(p * 0.22 + 5.0), mid = vn(p * 0.9 + 2.0), stones = vn(p * 42.0);
    float3 col = float3(0.046, 0.049, 0.053) * (0.78 + 0.34 * broad + 0.18 * mid) * (1.0 + (stones - 0.5) * 0.7 * near);
    // Patches laid later, seams between the machine's lanes, cracks.
    float2 cell = floor(p / float2(9.0, 6.5));
    if (h21(cell + 3.3) > 0.8) {
        float2 f = frac(p / float2(9.0, 6.5));
        float inside = step(0.2, f.x) * step(f.x, 0.62) * step(0.25, f.y) * step(f.y, 0.7);
        col *= 1.0 - 0.28 * inside;
    }
    col *= 1.0 - 0.35 * band(frac(p.y / 4.0) * 4.0 - 2.0 + (vn(p * 1.5) - 0.5) * 0.05, 0.02, soft) * (1.0 - smoothstep(0.03, 0.08, foot));
    float crack = abs(vn(p * 0.55 + 40.0) + (vn(p * 2.7) - 0.5) * 0.16 - 0.5);
    col *= 1.0 - 0.6 * (1.0 - smoothstep(0.002, 0.006 + foot * 0.05, crack)) * smoothstep(0.45, 0.6, mid) * near;
    // The paint: white along each bay, yellow hatching before the doors, a crossing, a dashed lane.
    float bx = (p.x - AP_X0) / AP_BAY, line_at = round(bx), dx = (bx - line_at) * AP_BAY, z = p.y - AP_DOORS;
    float white = band(dx, 0.075, soft) * step(-0.5, line_at) * step(line_at, 18.5) * step(0.5, abs(line_at - AP_WIDE)) * band(z - 13.5, 10.5, soft);
    float inside = band(p.x - (AP_X0 + 9.0 * AP_BAY), 63.0, soft);
    white = max(white, band(z - 24.0, 0.075, soft) * inside);
    float cross_x = band(p.x - 59.5, 1.7, soft), cross_z = band(z - 32.0, 5.6, soft);
    white = max(white, cross_x * cross_z * band(frac(z / 1.1) - 0.5, 0.27, soft / 1.1));
    white = max(white, band(z - 32.0, 0.075, soft) * step(0.45, frac(p.x / 5.0)) * inside * step(3.2, abs(p.x - 59.5)));
    float strip = band(z - 1.95, 0.75, soft) * inside;
    float hatch = band(frac((p.x + p.y) / 1.3) - 0.5, 0.2, soft / 0.92);
    float yellow = max(strip * hatch, max(band(z - 1.2, 0.06, soft), band(z - 2.7, 0.06, soft)) * inside);
    float worn = 0.9 - 0.75 * smoothstep(0.5, 0.75, vn(p * 1.7 + 9.0) * 0.6 + vn(p * 9.0) * 0.4) - 0.2 * near * smoothstep(0.55, 0.8, stones);
    col = lerp(col, float3(0.6, 0.6, 0.57), white * worn);
    col = lerp(col, float3(0.62, 0.36, 0.03), yellow * worn);
    // Oil under the machines, earth brought in on the tyres.
    col *= 1.0 - 0.35 * smoothstep(0.7, 0.84, vn(p * 0.8 + 60.0)) * band(z - 11.0, 7.0, 2.0);
    col = lerp(col, float3(0.12, 0.085, 0.06), 0.25 * smoothstep(0.62, 0.9, vn(p * float2(0.25, 0.12) + 70.0) * 0.7 + mid * 0.3));
    wet = smoothstep(0.68, 0.78, broad * 0.75 + mid * 0.25) * 0.85;
    bump = float2(vn(p * 42.0 + float2(0.35, 0)) - stones, vn(p * 42.0 + float2(0, 0.35)) - stones) * 0.35 * near * (1.0 - wet);
    return col;
}
// The water's wet value (0..1) at a point, bilinear over the fine cells (the browser's uWet texture).
float wet_at(float2 xz) {
    uint n = verts - 1;
    float2 g = (xz + half_extent) / cell - 0.5;
    if (any(g < 0) || any(g >= float(n - 1))) return 0;
    int2 c = int2(floor(g));
    float2 f = g - c;
    float a = water[c.y * n + c.x].x, b = water[c.y * n + c.x + 1].x;
    float d = water[(c.y + 1) * n + c.x].x, e = water[(c.y + 1) * n + c.x + 1].x;
    return lerp(lerp(a, b, f.x), lerp(d, e, f.x), f.y);
}
// three.js MeshStandardMaterial, direct light: Lambert plus GGX (Smith-correlated visibility, Schlick
// Fresnel from 0.04); the hemisphere adds diffuse only (no environment map, so no indirect specular).
float3 lit_standard(float3 albedo, float3 n, float roughness, float3 world, float shadow) {
    float3 v = normalize(eye - world);
    float3 l = sun_dir, h = normalize(l + v);
    float nl = saturate(dot(n, l)), nv = saturate(abs(dot(n, v)) + 1e-5), nh = saturate(dot(n, h)), vh = saturate(dot(v, h));
    float a = max(roughness, 0.0525);
    a *= a;
    float a2 = a * a;
    float dd = nh * nh * (a2 - 1) + 1;
    float D = a2 / (PI * dd * dd);
    float gv = nl * sqrt(a2 + (1 - a2) * nv * nv), gl = nv * sqrt(a2 + (1 - a2) * nl * nl);
    float Vis = 0.5 / max(gv + gl, 1e-6);
    float fres = exp2((-5.55473 * vh - 6.98316) * vh);
    float3 F = 0.04 * (1 - fres) + fres;
    float3 hemi = lerp(hemi_ground, hemi_sky, 0.5 * n.y + 0.5) * hemi_intensity;
    float3 sun = sun_colour * sun_intensity * nl * shadow;
    return albedo / PI * (hemi + sun) + F * (Vis * D) * sun;
}

[RootSignature(RS)]
Targets ground_ps(GroundOut i) {
    float3 colour = i.colour;
    float vRocky = i.rocky_loose_bare.x, vLoose = i.rocky_loose_bare.y, vBare = i.rocky_loose_bare.z;
    // The game's map marks its asphalt as the bare rock is marked: on the hangar's pad (mapgen::HangarSite), where no rock is.
    const bool paved = asphalt_on > 0.5 && kind != 3 && abs(i.world.x - 59.5) < 67.0 && abs(i.world.z - 24.0) < 31.5;
    if (paved) vRocky = 0;
    float3 wp = i.world;
    float dn = vn(wp.xz * 2.7) * 0.6 + vn(wp.xz * 9.0) * 0.4;
    float3 n = normalize(i.normal);
    float steep = 1.0 - smoothstep(0.35, 0.8, n.y);
    float2 face = float2(dot(wp.xz, normalize(float2(-n.z, n.x) + 1e-4)), wp.y);
    // Earth: crumbly clods where the turf is gone, with a torn, dark-rimmed edge against the turf.
    float rawDirt = vBare;
    float brk = (vn(wp.xz * 1.7) - 0.5) * 0.5 + (vn(wp.xz * 6.5) - 0.5) * 0.25;
    float gDirt = smoothstep(0.47, 0.53, rawDirt + brk * min(1.0, rawDirt * 4.0) * min(1.0, (1.0 - rawDirt) * 4.0)) * (1.0 - smoothstep(0.5, 0.9, vRocky));
    float3 gBump = 0;
    float gOpen = 1;  // how lit the earth's own small relief lets the sun reach it
    float foot = max(length(ddx(wp)), length(ddy(wp)));  // metres a pixel covers
    float aWet = 0;
    colour = lerp(colour, GRASS_A * (0.85 + dn * 0.3), rawDirt * (1.0 - gDirt) * 0.85);
    if (gDirt < 1.0) colour = meadow(natural(colour * (0.9 + dn * 0.2)), wp.xz);  // turf: soft mottling
    if (gDirt > 0.0) {
        float wall = step(0.55, steep);
        float2 tW = normalize(float2(-n.z, n.x) + 1e-4);
        float2 q = lerp(wp.xz, face, wall), sun2 = lerp(sun_dir.xz, float2(dot(sun_dir.xz, tW), sun_dir.y), wall);
        float2 b2;
        // The turf's edge: a rim of topsoil just inside it.
        float3 ec = earth(q, normalize(sun2), min(foot, 1.0), vLoose, 0.75 * (1.0 - smoothstep(0.5, 0.95, rawDirt)), wall, b2, gOpen);
        // The map's own tint of the ground here (its sand, its gravel) shows through a little.
        float lum = dot(i.colour, float3(0.2126, 0.7152, 0.0722));
        ec *= lerp(1.0, clamp(lum / 0.13, 0.7, 1.35), 0.6);
        colour = lerp(colour, ec, gDirt);
        gOpen = lerp(1.0, gOpen, gDirt);
        b2 *= 0.55 * gDirt;
        gBump = wall > 0.5 ? float3(tW.x * b2.x, b2.y, tW.y * b2.x) : float3(b2.x, 0.0, b2.y);
    }
    if (paved && i.rocky_loose_bare.x > 0.001) {
        float2 b2;
        float3 ac = asphalt(wp.xz, foot, aWet, b2);
        float on = smoothstep(0.42, 0.55, i.rocky_loose_bare.x + (dn - 0.5) * 0.2) * (1.0 - gDirt);
        colour = lerp(colour, ac, on);
        aWet *= on;
        gBump = lerp(gBump, float3(b2.x, 0, b2.y), on);
    }
    // Rock, in world space: beds, joints, gullies, cracks, warm and dark patches, lichen; a broken edge.
    float edgeN = (vn(float2(face.x * 0.18, face.y * 0.25) + wp.xz * 0.05) - 0.5) * 0.7 + (vn(wp.xz * 1.3 + face.y) - 0.5) * 0.25;
    float rk = smoothstep(0.42, 0.58, vRocky + edgeN * (0.6 + steep * 0.4));
    float beds = vn(float2(face.x * 0.05, face.y * 0.55)) * 0.6 + vn(float2(face.x * 0.2, face.y * 1.6)) * 0.4;
    float joints = smoothstep(0.78, 0.92, vn(float2(face.x * 0.45, face.y * 0.08)));
    float gully = vn(float2(face.x * 0.09, face.y * 0.025));
    float cracks = smoothstep(0.83, 0.95, vn(float2(face.x * 1.3, face.y * 0.35)));
    float3 rc = lerp(ROCK, ROCK_WARM, smoothstep(0.5, 0.8, vn(face * float2(0.025, 0.05))) * 0.8);
    rc = lerp(rc, ROCK_DARK, smoothstep(0.55, 0.85, vn(face * float2(0.06, 0.03) + 31.0)) * 0.6);
    rc = lerp(rc, ROCK_HIGH, smoothstep(30.0, 60.0, wp.y) * 0.6);
    float rtone = 0.74 + beds * 0.34 - joints * 0.24 - cracks * 0.2 + (gully - 0.5) * 0.28;
    rc *= lerp(0.96 + beds * 0.08, rtone, steep);
    float lichen = smoothstep(0.62, 0.88, vn(wp.xz * 0.7 + face.y * 0.3)) * (0.35 + 0.65 * (1.0 - steep));
    rc = lerp(rc, float3(0.16, 0.19, 0.1), lichen * 0.4);
    if (asphalt_on > 0.5 && rk > 0.0) {
        // The game's rock stands in blocks: each face flat, one tone a face, edges worn pale, deep joints dark; nearer the
        // ground a warmer, earthy foot, moss on the ledges. Far away its smooth normal takes over (no shimmer).
        float3 facet = normalize(cross(ddy(wp), ddx(wp)));
        if (dot(facet, n) < 0) facet = -facet;
        float near_ = 1.0 - smoothstep(0.12, 0.5, foot);
        n = normalize(lerp(n, facet, rk * 0.8 * near_));
        float tone = vn(facet.xz * 5.0 + floor(wp.xz * 0.35) * 0.37);
        rc *= 1.12 * (0.86 + 0.26 * tone);
        rc = lerp(rc, rc * float3(1.12, 0.98, 0.82), smoothstep(0.35, 0.8, vn(wp.xz * 0.11 + 4.0)) * 0.7);
        float ledge = smoothstep(0.72, 0.92, n.y);
        rc = lerp(rc, float3(0.15, 0.2, 0.075), ledge * smoothstep(0.4, 0.62, vn(wp.xz * 0.8 + 9.0)) * 0.75);
    }
    colour = lerp(colour, rc * (0.93 + dn * 0.1), rk);
    // Ground the free water ran over: darker and glossier, drying from the edges in.
    float gWet = max(smoothstep(0.05, 0.6, wet_at(wp.xz) + (dn - 0.5) * 0.25), aWet * 0.9);
    colour *= 1.0 - gWet * 0.38;
    if (contour_on > 0.5) {
        // Topographic contours: thin lines every step, an index line every five, ink-brown (pale on bare earth).
        float minor = contour_line(wp.y, contour_step, 1.1);
        float major = contour_line(wp.y, contour_step * 5.0, 2.2);
        float fade = 1.0 - smoothstep(220.0, 380.0, length(wp - eye));
        float ink = max(minor * 0.55, major * 0.85) * fade;
        float bareK = asphalt_on > 0.5 ? saturate(max(max(gDirt, vBare), rk)) : saturate(max(gDirt, vBare)) * (1.0 - vRocky);
        float3 inkC = lerp(float3(0.16, 0.1, 0.06), float3(0.86, 0.75, 0.56), bareK);
        // On the game's map they stop at the turf's edge: bare earth keeps its own look (the browser's map draws them pale).
        colour = lerp(colour, inkC, ink * (1.0 - bareK * (asphalt_on > 0.5 ? 1.0 : 0.4)));
    }
    float roughness = lerp(0.95, 0.42, gWet * 0.8);
    float shadow = sun_shadow(wp, normalize(i.normal)) * gOpen;
    n = normalize(n + gBump);
    // Earth in the shade turns purplish.
    colour *= lerp(float3(1, 1, 1), lerp(float3(0.95, 0.82, 1.25), float3(1, 1, 1), saturate(shadow * saturate(dot(n, sun_dir)) * 2.0)), gDirt);
    float3 seen = lit_standard(colour, n, roughness, wp, shadow);
    if (gWet > 0.01) seen += sky_mirrored(n, wp, 0.04, roughness) * gWet * 0.8;
    Targets o;
    o.colour = float4(fogged(seen, wp), 1);
    o.what = 1;
    // kind 3: the far terrain, in neither of the outline pass's layers (render.ts).
    o.normal = kind == 3 ? 0 : outline_normal(i.normal, 0.5);
    return o;
}

// The land beyond the map (scenery.ts createFarTerrain): one indexed mesh, drawn with the ground's material,
// its rockiness as given and no loose or bare earth (its `rocky` attribute has one component).
[RootSignature(RS)]
GroundOut far_vs(uint id : SV_VertexID) {
    FarVertex v = far_vertices[id];
    GroundOut o;
    o.world = v.p;
    o.normal = v.n;
    o.colour = v.c;
    o.rocky_loose_bare = float3(v.rocky, 0, 0);
    o.pos = mul(float4(v.p, 1), view_proj);
    return o;
}

// ---------------------------------------------------------------- water
// The free water (waterGpu.ts GpuWaterSurface, with watershade.ts): a vertex at each fine cell's centre, at
// the water's level (a dry corner takes the level beside it, so the surface runs flat into the bank); the
// flow through the cell and its foam, for the pixel shader's small waves, sheen, sky and sun glint.
static const float W_MIN_DEPTH = 0.004;
static const float3 W_COLOUR = float3(0.018, 0.215, 0.245);          // #2f7f84 in the browser; a little clearer
static const float3 W_SKY_TOP = float3(0.04971, 0.17465, 0.52712);   // watershade.ts uSkyTop #3f74c0
static const float3 W_SKY_HOR = float3(0.45641, 0.62396, 0.73791);   // uSkyHorizon #b4cfdf

struct WaterOut {
    float4 pos : SV_Position;
    float3 world : WORLD;
    float4 wa : WATER;    // wet here (0 / 1), depth, flow x, flow z (m/s)
    float foam : FOAM;
    float skirt : SKIRT;  // 1 on skirt vertices: water needs no skirts, and on a see-through surface they show
};

float w_dep(int2 c) { return water[uint(c.y) * (verts - 1) + uint(c.x)].y; }
float w_bed(int2 c) { return water_bed[uint(c.y) * (verts - 1) + uint(c.x)]; }
float w_lvl(int2 c) { return w_bed(c) + w_dep(c); }
float4 w_flux(int2 c) { return water_flux[uint(c.y) * (verts - 1) + uint(c.x)]; }

[RootSignature(RS)]
WaterOut water_vs(uint id : SV_VertexID, uint instance : SV_InstanceID) {
    uint ix, iz;
    bool skirt;
    chunk_vertex(id, instance, ix, iz, skirt);
    const int FS = int(verts - 1);
    int2 c = min(int2(ix, iz), int2(FS - 1, FS - 1));
    float d = w_dep(c), bd = w_bed(c);
    bool wetHere = d > W_MIN_DEPTH;
    float y;
    if (wetHere) y = bd + d;
    else {
        y = -1e9;
        if (c.x > 0 && w_dep(c - int2(1, 0)) > W_MIN_DEPTH) y = max(y, w_lvl(c - int2(1, 0)));
        if (c.x < FS - 1 && w_dep(c + int2(1, 0)) > W_MIN_DEPTH) y = max(y, w_lvl(c + int2(1, 0)));
        if (c.y > 0 && w_dep(c - int2(0, 1)) > W_MIN_DEPTH) y = max(y, w_lvl(c - int2(0, 1)));
        if (c.y < FS - 1 && w_dep(c + int2(0, 1)) > W_MIN_DEPTH) y = max(y, w_lvl(c + int2(0, 1)));
        y = y < -1e8 ? bd - 0.05 : min(y, bd + 0.3) - 0.01;
    }
    WaterOut o;
    o.world = float3((float(c.x) + 0.5) * cell - half_extent, y - 0.015, (float(c.y) + 0.5) * cell - half_extent);
    // Flow: what comes in through each side and goes out through the other.
    float dd = max(d, 0.02) * cell;
    float4 f = w_flux(c);
    float inL = c.x > 0 ? w_flux(c - int2(1, 0)).x - f.y : 0.0;
    float inR = c.x < FS - 1 ? f.x - w_flux(c + int2(1, 0)).y : 0.0;
    float inD = c.y > 0 ? w_flux(c - int2(0, 1)).z - f.w : 0.0;
    float inU = c.y < FS - 1 ? f.z - w_flux(c + int2(0, 1)).w : 0.0;
    float2 v = float2(inL + inR, inD + inU) * 0.5 / dd;
    float sp = length(v);
    if (sp > 3.0) { v *= 3.0 / sp; sp = 3.0; }
    // Foam: fast water, and water tumbling down from a higher cell.
    float fall = 0.0;
    if (wetHere) {
        float hs = bd + d;
        if (c.x > 0) fall = max(fall, (w_bed(c - int2(1, 0)) - hs) * w_flux(c - int2(1, 0)).x);
        if (c.x < FS - 1) fall = max(fall, (w_bed(c + int2(1, 0)) - hs) * w_flux(c + int2(1, 0)).y);
        if (c.y > 0) fall = max(fall, (w_bed(c - int2(0, 1)) - hs) * w_flux(c - int2(0, 1)).z);
        if (c.y < FS - 1) fall = max(fall, (w_bed(c + int2(0, 1)) - hs) * w_flux(c + int2(0, 1)).w);
        float lip = 0.0;
        if (c.x < FS - 1) lip = max(lip, (hs - w_lvl(c + int2(1, 0)) - 0.2) * f.x);
        if (c.x > 0) lip = max(lip, (hs - w_lvl(c - int2(1, 0)) - 0.2) * f.y);
        if (c.y < FS - 1) lip = max(lip, (hs - w_lvl(c + int2(0, 1)) - 0.2) * f.z);
        if (c.y > 0) lip = max(lip, (hs - w_lvl(c - int2(0, 1)) - 0.2) * f.w);
        fall = max(fall, lip * 0.6) * 2.0;
    }
    o.wa = float4(wetHere ? 1.0 : 0.0, d, v);
    o.foam = min(1.0, max(0.0, (sp - 2.5) * 0.8) + fall * 25.0);
    o.skirt = skirt ? 1 : 0;
    o.pos = mul(float4(o.world, 1), view_proj);
    return o;
}

// watershade.ts
float w_flowing(float2 v) { return smoothstep(0.05, 0.45, length(v)); }
float w_height(float2 p, float2 v) {
    float t = time;
    float calm = (vn(p * float2(1.6, 2.2) + t * float2(0.21, 0.1)) + 0.7 * vn(p * float2(2.8, 2.0) - t * float2(0.12, -0.25))) * 0.6;
    float k = w_flowing(v);
    if (k <= 0.0) return calm;
    float sp = length(v);
    float2 dir = v / sp, perp = float2(-dir.y, dir.x);
    float2 q = float2(dot(p, dir), dot(p, perp));
    float ph = t * 0.5, f0 = frac(ph), f1 = frac(ph + 0.5), adv = min(sp, 3.0) * 2.0;
    float2 q0 = float2(q.x - adv * f0, q.y), q1 = float2(q.x - adv * f1 + 4.7, q.y + 2.3);
    float a0 = vn(q0 * float2(1.0, 2.6)) + 0.6 * vn(q0 * float2(2.3, 3.4) + 3.1);
    float a1 = vn(q1 * float2(1.0, 2.6)) + 0.6 * vn(q1 * float2(2.3, 3.4) + 3.1);
    return lerp(calm, lerp(a0, a1, 1.0 - abs(1.0 - 2.0 * f0)), k);
}

[RootSignature(RS)]
Targets water_ps(WaterOut i) {
    if (i.wa.x < 0.5 || i.skirt > 0) discard;
    float3 wp = i.world;
    float depth = i.wa.y;
    float2 vel = i.wa.zw;
    // The colour (waterGpu.ts): shallow water greener, deep water darker, foam at the edges and where it runs fast.
    float3 albedo = lerp(float3(0.2, 0.42, 0.36), W_COLOUR, smoothstep(0.05, 0.9, depth));
    albedo *= lerp(1.0, 0.75, smoothstep(0.9, 3.0, depth));
    float br = vn(wp.xz * 2.4 + float2(time * 0.7, -time * 0.4));
    float edge = smoothstep(0.06, 0.0, depth - (br - 0.5) * 0.05);
    float foam = smoothstep(0.42, 0.68, saturate(i.foam + edge * 0.6) + (br - 0.5) * 0.35);
    albedo = lerp(albedo, float3(0.9, 0.96, 0.96), foam * 0.85);
    float alpha = lerp(lerp(0.42, 0.86, smoothstep(0.0, 1.0, depth)), 0.95, foam);
    // The small waves bend the normal; calm water is glassy, running water duller, foam matt.
    float e = 0.05, amp = lerp(0.025, 0.05, w_flowing(vel)) * (1.0 - foam * 0.7);
    float h0 = w_height(wp.xz, vel), hx = w_height(wp.xz + float2(e, 0.0), vel), hz = w_height(wp.xz + float2(0.0, e), vel);
    float3 n = normalize(float3(-(hx - h0) / e * amp, 1.0, -(hz - h0) / e * amp));
    float roughness = lerp(lerp(0.07, 0.3, w_flowing(vel)), 0.9, foam);
    float3 col = lit_standard(albedo, n, roughness, wp, sun_shadow(wp, float3(0, 1, 0)));
    // The sky in the water at grazing angles, and the sun's glitter on the ripples.
    float3 V = normalize(eye - wp);
    float ndv = saturate(dot(n, V));
    float fr = 0.03 + 0.97 * pow(1.0 - ndv, 4.0);
    float3 r = reflect(-V, n);
    float3 sky = lerp(W_SKY_HOR, W_SKY_TOP, smoothstep(0.05, 0.55, r.y));
    float amt = fr * (1.0 - foam) * 0.62;
    col = lerp(col, sky, amt);
    float glint = pow(max(dot(normalize(r), sun_dir), 0.0), 600.0) * step(0.45, vn(wp.xz * 7.0 + time * 0.8));
    col += float3(1.0, 0.93, 0.8) * glint * 2.5 * (1.0 - foam);
    alpha = lerp(alpha, 1.0, amt * 0.7 + glint);
    Targets o;
    o.colour = float4(fogged(col, wp), saturate(alpha));
    o.what = 2;
    o.normal = 0;  // not written: the water pipeline masks this target
    return o;
}

// The waterfall (scenery/waterfall.hpp; far_vs carries its vertices): c = across -1..1, metres along, steepness (+2 the foam
// where it lands: c.x from its middle to its rim; +4 the veil of spray before it); rocky = its speed, or the disc's radius.
[RootSignature(RS)]
Targets fall_ps(GroundOut i) {
    float3 wp = i.world;
    float u = i.colour.x, s = i.colour.y, what = i.colour.z, speed = i.rocky_loose_bare.x;
    float3 albedo = float3(0.9, 0.96, 0.96), n = normalize(i.normal);
    float alpha, rough = 0.6;
    if (what > 3.5) {  // the veil: thin wandering wisps, thickest near the bottom of the drop
        float a = vn(float2(u * 3.0 + 7.0, s * 0.5 - time * 3.2)) * 0.6 + vn(float2(u * 7.0, s * 1.1 - time * 4.6)) * 0.4;
        alpha = smoothstep(0.5, 0.85, a) * 0.32 * (1.0 - u * u);
    } else if (what > 1.5) {  // foam: rings running outwards, breaking up
        float a = vn(wp.xz * 1.6 + time * float2(0.35, -0.2)) * 0.6 + vn(wp.xz * 4.5 - time * float2(0.6, 0.3)) * 0.4;
        float ring = 0.5 + 0.5 * sin((s - time * 1.1) * 4.2 + a * 5.0);
        float k = 1.0 - u;
        alpha = saturate(smoothstep(0.75, 0.2, u) * smoothstep(0.25, 0.6, a + k * 0.55) + ring * k * k * 0.5 * a) * 0.92 * smoothstep(1.0, 0.8, u);
        rough = 0.9;
    } else {
        float st = saturate(what), across = u * 2.4;
        // Strands drawn out along the fall, two sets at their own speeds; the stream shows its bed and only flecks of foam.
        float t1 = vn(float2(across * 2.6, s * lerp(1.3, 0.28, st) - time * speed * lerp(1.0, 0.34, st)));
        float t2 = vn(float2(across * 6.5 + 3.0, s * lerp(2.1, 0.55, st) - time * speed * lerp(1.3, 0.62, st)));
        float strand = t1 * 0.6 + t2 * 0.4;
        float white = lerp(smoothstep(0.66, 0.84, strand), 0.35 + 0.65 * smoothstep(0.28, 0.62, strand), st);
        albedo = lerp(lerp(float3(0.1, 0.33, 0.33), float3(0.2, 0.5, 0.52), st), float3(0.9, 0.96, 0.97), white);
        // Torn edges.
        float rim = 1.0 - smoothstep(0.62, 0.98, abs(u) + (vn(float2(s * 0.9 - time * speed * 0.3, u * 2.0)) - 0.5) * 0.5);
        alpha = rim * lerp(lerp(0.72, 0.95, white), lerp(0.8, 1.0, white), st);
        rough = lerp(0.15, 0.55, st);
        n = normalize(n + float3(t2 - 0.5, 0, t1 - 0.5) * lerp(0.25, 0.6, st));
    }
    if (alpha < 0.01) discard;
    if (dot(n, eye - wp) < 0) n = -n;
    float3 col = lit_standard(albedo, n, rough, wp, sun_shadow(wp, n));
    if (what < 1.0) col += sky_mirrored(n, wp, 0.04, 0.3) * (1.0 - saturate(what)) * 0.7;
    Targets o;
    o.colour = float4(fogged(col, wp), saturate(alpha));
    o.what = 2;
    o.normal = 0;
    return o;
}

// ---------------------------------------------------------------- grains
static const float3 OCTA[6] = {float3(1, 0, 0), float3(-1, 0, 0), float3(0, 1, 0), float3(0, -1, 0), float3(0, 0, 1), float3(0, 0, -1)};
static const uint OCTA_TRIS[24] = {2, 4, 0, 2, 1, 4, 2, 5, 1, 2, 0, 5, 3, 0, 4, 3, 4, 1, 3, 1, 5, 3, 5, 0};
static const float3 TINTS[5] = {float3(0.2542, 0.0685, 0.0252), float3(0.1559, 0.0423, 0.0160), float3(0.3325, 0.0953, 0.0331),
                                float3(0.0762, 0.0222, 0.0091), float3(0.4342, 0.1441, 0.0482)};  // dirt.ts DIRT_TINTS, linear

struct GrainOut {
    float4 pos : SV_Position;
    float3 world : WORLD;
    nointerpolation float3 tint : COLOR;
};

[RootSignature(RS)]
GrainOut grains_vs(uint id : SV_VertexID, uint instance : SV_InstanceID) {
    float4 g = grains[instance];
    // A little turn per grain so the facets do not all line up.
    float a = frac(instance * 0.618034) * 6.2831853;
    float3 c = OCTA[OCTA_TRIS[id]] * grain_r * 1.15;
    c = float3(c.x * cos(a) - c.z * sin(a), c.y, c.x * sin(a) + c.z * cos(a));
    GrainOut o;
    o.world = g.xyz + c;
    o.pos = mul(float4(o.world, 1), view_proj);
    o.tint = natural(TINTS[instance % 5]);
    return o;
}

[RootSignature(RS)]
Targets grains_ps(GrainOut i) {
    float3 n = normalize(cross(ddy(i.world), ddx(i.world)));
    if (dot(n, eye - i.world) < 0) n = -n;
    Targets o;
    o.colour = float4(fogged(lit(i.tint, n, sun_shadow(i.world, n)), i.world), 1);
    o.what = 3;
    o.normal = outline_normal(n, 0.5);  // not in the browser's outline pass: the ground behind shows there
    return o;
}

// ---------------------------------------------------------------- trees
// trees.ts: the model pack's trees, one instanced draw per species, variant and tier; vertex colour times
// the tree's tint, MeshStandardMaterial (roughness 0.85, flat shading), outlined.
struct TreeOut {
    float4 pos : SV_Position;
    float3 world : WORLD;
    float3 normal : NORMAL;
    float3 colour : COLOR;
    nointerpolation float kind : KIND;  // rocks_vs: 0 rock, 1 a fallen tree's piece, 2 end grain, 3 a chip
    nointerpolation float fade : FADE;  // rocks_vs: 0 whole .. 1 gone (a fallen tree on its way out)
};

[RootSignature(RS)]
TreeOut trees_vs(uint id : SV_VertexID, uint instance : SV_InstanceID) {
    // The mesh's first vertex comes in lod_step (SV_VertexID does not count the draw's start vertex everywhere).
    ModelVertex v = model_vertices[lod_step + id];
    uint k = tree_list[first + instance] * 2;
    float4 a = instances[k], b = instances[k + 1];  // position, yaw; tint, scale
    // Quaternion.setFromAxisAngle(up, yaw): x' = x cos + z sin, z' = -x sin + z cos.
    float c = cos(a.w), sn = sin(a.w);
    float3 p = v.p * b.w;
    TreeOut o;
    o.world = a.xyz + float3(p.x * c + p.z * sn, p.y, -p.x * sn + p.z * c);
    o.normal = float3(v.n.x * c + v.n.z * sn, v.n.y, -v.n.x * sn + v.n.z * c);
    o.colour = v.c * b.rgb;
    o.kind = 0;
    o.fade = 0;
    o.pos = mul(float4(o.world, 1), view_proj);
    return o;
}

[RootSignature(RS)]
Targets trees_ps(TreeOut i) {
    float3 n = normalize(i.normal);
    // kind: 1 receives the sun's shadow (tiers 0 to 2), 0 does not (the coarsest tier).
    float shadow = kind ? sun_shadow(i.world, n) : 1;
    Targets o;
    if (!kind) shadow = cloud_shade(i.world.xz);
    float3 albedo = natural(i.colour);
    float3 seen = lit_standard(albedo, n, 0.85, i.world, shadow);
    // Leaves let some of the sun through: a crown is not black on the side away from it.
    float leaf = saturate((albedo.g - albedo.r) / max(albedo.g, 1e-4) * 3);
    seen += albedo * float3(1.15, 1.2, 0.5) / PI * sun_colour * sun_intensity * saturate(dot(-n, sun_dir) * 0.7 + 0.2) * 0.3 * leaf * shadow;
    o.colour = float4(fogged(seen, i.world), 1);
    o.what = 4;
    o.normal = outline_normal(n, 1);
    return o;
}

// ---------------------------------------------------------------- rocks
// scenery.ts Boulders and Rocks: the rock pack's shapes, instanced with a full matrix (position, rotation,
// size); vertex colour times the instance's colour, MeshStandardMaterial (roughness 0.9, flat shading),
// casting and receiving shadows, outlined. An instance is five float4: the three rows of its matrix
// (translation in w), colour and kind, then a height range of the model (clipModel) for kind 1.
// The same draws carry the forest's pieces (trees.ts addPiece: the faces of a tree's near model whose centre
// lies in [y0, y1), roughness 0.85), the torn end grain at their breaks (woodcut.ts breakFace: the vertex colour
// holds the end-grain texture's coordinates; roughness 0.92) and the wood chips (Chips: roughness 0.9).
[RootSignature(RS)]
TreeOut rocks_vs(uint id : SV_VertexID, uint instance : SV_InstanceID) {
    ModelVertex v = model_vertices[lod_step + id];  // the mesh's first vertex in lod_step, as for the trees
    uint k = tree_list[first + instance] * 5;
    float4 r0 = instances[k], r1 = instances[k + 1], r2 = instances[k + 2], ck = instances[k + 3], clip = instances[k + 4];
    TreeOut o;
    if (ck.w == 1) {
        uint t = lod_step + id / 3 * 3;
        float cy = (model_vertices[t].p.y + model_vertices[t + 1].p.y + model_vertices[t + 2].p.y) / 3;
        if (cy < clip.x || cy >= clip.y) {  // not this piece's face: all three corners outside the picture
            o = (TreeOut)0;
            o.pos = float4(2, 2, 2, 1);
            return o;
        }
    }
    float4 p = float4(v.p, 1);
    o.world = float3(dot(r0, p), dot(r1, p), dot(r2, p));
    o.normal = float3(dot(r0.xyz, v.n), dot(r1.xyz, v.n), dot(r2.xyz, v.n));  // uniform scale: normalised later
    o.colour = ck.w == 2 ? v.c : v.c * ck.rgb;
    o.kind = ck.w;
    o.fade = clip.z;
    o.pos = mul(float4(o.world, 1), view_proj);
    return o;
}

float3 srgb_linear(float3 c) { return select(c < 0.04045, c * 0.0773993808, pow(c * 0.9478672986 + 0.0521327014, 2.4)); }
float3 hex3(uint h) { return srgb_linear(float3((h >> 16) & 255, (h >> 8) & 255, h & 255) / 255.0); }

// woodcut.ts ringTexture, worked out where it is read: bark, sapwood (a radial gradient) with 16 growth rings,
// the pale cambium line, the pith; in the canvas's 256 px, its y down (three.js flips the texture).
float3 end_grain(float2 uv) {
    const float S = 256, R = 128;
    float2 q = float2(uv.x, 1 - uv.y) * S, c = float2(S / 2, S / 2);
    float3 col = hex3(0x3a2a1e);  // bark
    float d = length(q - c);
    if (d < R * 0.88) {
        float t = saturate(length(q - (c + float2(4, -3))) / (R * 0.88));
        float3 a = hex3(0xa4703f), b = hex3(0xb98a55), m = hex3(0xd6b583), e = hex3(0xe2c796);
        col = t < 0.42 ? lerp(a, b, t / 0.42) : t < 0.5 ? lerp(b, m, (t - 0.42) / 0.08) : lerp(m, e, (t - 0.5) / 0.5);
    }
    // A ring of radius r round the pith, a little off centre: (cx + 6 - 6 r / R, cy - 4 + 4 r / R).
    for (int k = 1; k <= 17; ++k) {
        float r = k == 17 ? R * 0.885 : R * 0.86 * pow(float(k) / 16, 0.9), kk = k == 17 ? 0 : k * 1.7;
        float2 o = c + float2(6 - 6 * r / R, -4 + 4 * r / R), w = q - o;
        float an = atan2(w.y, w.x);
        float rr = r * (1 + 0.025 * sin(an * 3 + kk) + 0.015 * sin(an * 7 + kk * 2.3));
        float width = k == 17 ? 2.5 : (k % 4 == 0 ? 2.2 : 1.2);
        float cover = saturate(width * 0.5 + 0.5 - abs(length(w) - rr));
        float4 ink = k == 17 ? float4(240, 226, 190, 0.9 * 255) : k < 7 ? float4(92, 58, 30, 0.45 * 255) : float4(132, 92, 52, 0.4 * 255);
        col = lerp(col, srgb_linear(ink.rgb / 255), cover * ink.a / 255);
    }
    if (length(q - (c + float2(5, -4))) < 3) col = hex3(0x5a3a22);  // pith
    return col;
}

[RootSignature(RS)]
Targets rocks_ps(TreeOut i) {
    float3 n = normalize(i.normal);
    float3 albedo = i.colour;
    float rough = 0.9;
    if (i.kind == 2) {
        albedo = end_grain(i.colour.xy);
        rough = 0.92;
        if (dot(n, eye - i.world) < 0) n = -n;  // DoubleSide
    } else if (i.kind == 1) rough = 0.85;
    Targets o;
    o.colour = float4(fogged(lit_standard(albedo, n, rough, i.world, sun_shadow(i.world, n)), i.world), 1 - i.fade);
    o.what = i.kind == 0 ? 5 : 4;
    o.normal = outline_normal(n, 1);
    return o;
}

// ---------------------------------------------------------------- machines
// The machines' rigs (src/*Model.ts as ported in machines/): each shown mesh once per placement, its own
// matrix; MeshStandardMaterial with the material's colour times the vertex colour, roughness and metalness,
// flat shading or the mesh's normals, from both sides where the material is double sided (the car shells'
// back faces at 45 %), the glass blended over the rest. Casting and receiving shadows, outlined.
// An instance is eight float4: the three rows of its matrix (translation in w), the three rows of its normal
// matrix, colour and opacity, then roughness, metalness, flags (1 flat, 2 dark backs, 4 receives shadows,
// 8 not outlined, 16 sways in the wind, 32 vegetation: the ground cover).
struct MachineOut {
    float4 pos : SV_Position;
    float3 world : WORLD;
    float3 normal : NORMAL;
    float3 colour : COLOR;
    nointerpolation uint inst : INSTANCE;
};

[RootSignature(RS)]
MachineOut machines_vs(uint id : SV_VertexID, uint instance : SV_InstanceID) {
    ModelVertex v = model_vertices[lod_step + id];  // the mesh's first vertex in lod_step, as for the trees
    uint i = first + instance, k = i * 8;
    float4 r0 = instances[k], r1 = instances[k + 1], r2 = instances[k + 2];
    float4 p = float4(v.p, 1);
    if (asuint(instances[k + 7].z) & 16) {
        // The grass's wind (scenery.ts Grass): the blades sway along x, more towards their tips.
        float3 ip = float3(r0.w, r1.w, r2.w);
        float sway = sin(time * 1.7 + ip.x * 0.35 + ip.z * 0.21) * 0.5 + sin(time * 3.1 + ip.x * 1.3) * 0.2;
        p.x += sway * 0.08 * smoothstep(0.0, 0.3, v.p.y);
    }
    MachineOut o;
    o.world = float3(dot(r0, p), dot(r1, p), dot(r2, p));
    o.normal = float3(dot(instances[k + 3].xyz, v.n), dot(instances[k + 4].xyz, v.n), dot(instances[k + 5].xyz, v.n));
    o.colour = v.c * instances[k + 6].rgb;
    o.inst = i;
    o.pos = mul(float4(o.world, 1), view_proj);
    return o;
}

// lit_standard with metalness: the diffuse colour times (1 - metalness), the specular colour from 0.04 towards
// the albedo (three.js: diffuseColor * (1 - metalness), mix(vec3(0.04), diffuseColor, metalness)).
float3 lit_metal(float3 albedo, float3 n, float roughness, float metalness, float3 world, float shadow) {
    float3 v = normalize(eye - world);
    float3 l = sun_dir, h = normalize(l + v);
    float nl = saturate(dot(n, l)), nv = saturate(abs(dot(n, v)) + 1e-5), nh = saturate(dot(n, h)), vh = saturate(dot(v, h));
    float a = max(roughness, 0.0525);
    a *= a;
    float a2 = a * a;
    float dd = nh * nh * (a2 - 1) + 1;
    float D = a2 / (PI * dd * dd);
    float gv = nl * sqrt(a2 + (1 - a2) * nv * nv), gl = nv * sqrt(a2 + (1 - a2) * nl * nl);
    float Vis = 0.5 / max(gv + gl, 1e-6);
    float fres = exp2((-5.55473 * vh - 6.98316) * vh);
    float3 f0 = lerp(float3(0.04, 0.04, 0.04), albedo, metalness);
    float3 F = f0 * (1 - fres) + fres;
    float3 hemi = lerp(hemi_ground, hemi_sky, 0.5 * n.y + 0.5) * hemi_intensity;
    float3 sun = sun_colour * sun_intensity * nl * shadow;
    return albedo * (1 - metalness) / PI * (hemi + sun) + F * (Vis * D) * sun;
}

[RootSignature(RS)]
Targets machines_ps(MachineOut i, bool front : SV_IsFrontFace) {
    uint k = i.inst * 8;
    float4 tint = instances[k + 6], prm = instances[k + 7];
    uint flags = asuint(prm.z);
    float3 face = normalize(cross(ddy(i.world), ddx(i.world)));  // outside the branch: derivatives in uniform flow
    float3 n;
    if (flags & 1) {
        n = dot(face, eye - i.world) < 0 ? -face : face;  // flatShading: the face's normal, towards the eye
    } else {
        n = normalize(i.normal);
        if (!front) n = -n;
    }
    float3 albedo = i.colour;
    if (!front && (flags & 2)) albedo *= 0.45;
    if ((flags & 32) && albedo.g > max(albedo.r, albedo.b)) albedo = meadow(natural(albedo), i.world.xz);  // the tufts in the meadow's own greens
    float shadow = (flags & 4) ? sun_shadow(i.world, n) : cloud_shade(i.world.xz);
    float3 seen = lit_metal(albedo, n, prm.x, prm.y, i.world, shadow);
    if (!(flags & 32)) seen += sky_mirrored(n, i.world, lerp(float3(0.04, 0.04, 0.04), albedo, prm.y), max(prm.x, 0.2));
    Targets o;
    o.colour = float4(fogged(seen, i.world), tint.a);
    // 32: the ground cover (drawn as vegetation); 8: in neither of the outline pass's layers (the grass and
    // flowers), so not outlined; apart from the ground's 0.5, for the ambient obscurance to leave them out.
    o.what = (flags & 32) ? 4 : 6;
    o.normal = outline_normal(n, (flags & 8) ? 0.3 : 1);
    return o;
}

// ---------------------------------------------------------------- tyre and track prints (traces.ts)
// Each kind's strip is a ring of segments, 6 vertices each (two rows of three across the print) in
// model_vertices from `first`: the position, then (u, v, birth time) in the colour. Its tread textures (64 x 64
// and their mip levels, colour in linear then the normal map) are in `instances`, from kind * 2 * TREAD_TEXELS,
// sampled here with trilinear filtering and up to 4 samples along the footprint (three.js: anisotropy 4).
// `lod_cells` holds the prints' clock (as a float): a print fades from 200 s to 360 s after it was laid.
static const uint TREAD_TEXELS = 5461;
static const uint TREAD_LEVEL[7] = {0, 4096, 5120, 5376, 5440, 5456, 5460};

struct PrintOut {
    float4 pos : SV_Position;
    float3 world : WORLD;
    float3 uvb : UVB;
};

[RootSignature(RS)]
PrintOut prints_vs(uint id : SV_VertexID) {
    // Two quads across a segment, each as two triangles wound to face up (traces.ts Strip).
    static const uint CORNER[6] = {0, 1, 3, 1, 4, 3};
    uint seg = id / 12, t = id % 12;
    ModelVertex v = model_vertices[first + seg * 6 + CORNER[t % 6] + t / 6];
    PrintOut o;
    o.world = v.p;
    o.uvb = v.c;
    o.pos = mul(float4(v.p, 1), view_proj);
    if (v.c.z < -1e8) o.pos = float4(0, 0, 0, 1);  // gone: no area
    return o;
}

float4 tread_texel(uint base, uint level, int2 xy) {
    int s = int(64u >> level);
    xy.x = clamp(xy.x, 0, s - 1);  // ClampToEdge across the print
    xy.y = ((xy.y % s) + s) % s;   // Repeat along it
    return instances[base + TREAD_LEVEL[level] + uint(xy.y * s + xy.x)];
}
float4 tread_bilinear(uint base, uint level, float2 uv) {
    float2 p = uv * float(64u >> level) - 0.5;
    float2 f = frac(p);
    int2 i = int2(floor(p));
    return lerp(lerp(tread_texel(base, level, i), tread_texel(base, level, i + int2(1, 0)), f.x),
                lerp(tread_texel(base, level, i + int2(0, 1)), tread_texel(base, level, i + int2(1, 1)), f.x), f.y);
}
float4 tread_trilinear(uint base, float2 uv, float lod) {
    lod = clamp(lod, 0, 6);
    uint l0 = uint(floor(lod)), l1 = min(l0 + 1, 6u);
    return lerp(tread_bilinear(base, l0, uv), tread_bilinear(base, l1, uv), lod - float(l0));
}
float4 tread_sample(uint base, float2 uv, float2 dx, float2 dy) {
    float lx = length(dx * 64), ly = length(dy * 64);
    float major = max(lx, ly), minor = max(min(lx, ly), 1e-6);
    float n = clamp(ceil(major / minor), 1, 4);
    float lod = log2(max(major / n, 1e-6));
    float2 axis = lx > ly ? dx : dy;
    float4 s = 0;
    for (int k = 0; k < 4; ++k) {
        if (float(k) >= n) break;
        s += tread_trilinear(base, uv + axis * ((k + 0.5) / n - 0.5), lod);
    }
    return s / n;
}

[RootSignature(RS)]
Targets prints_ps(PrintOut i) {
    float2 uv = i.uvb.xy, dx = ddx(uv), dy = ddy(uv);
    // three.js's tangent frame from the derivatives (getTangentFrame), with screen y up as in GLSL.
    float3 q0 = ddx(i.world), q1 = -ddy(i.world);
    float2 st0 = dx, st1 = -dy;
    uint base = kind * 2 * TREAD_TEXELS;
    float4 col = tread_sample(base, uv, dx, dy);
    float4 nm = tread_sample(base + TREAD_TEXELS, uv, dx, dy);
    float3 N = float3(0, 1, 0);  // the strip's normal attribute
    float3 mapN = nm.xyz * 2 - 1;
    mapN.xy *= 2;  // normalScale
    float3 q1perp = cross(q1, N), q0perp = cross(N, q0);
    float3 T = q1perp * st0.x + q0perp * st1.x, B = q1perp * st0.y + q0perp * st1.y;
    float det = max(dot(T, T), dot(B, B));
    float sc = det == 0 ? 0 : rsqrt(det);
    float3 n = normalize(T * (mapN.x * sc) + B * (mapN.y * sc) + N * mapN.z);
    float fade = 1 - smoothstep(200.0, 360.0, asfloat(lod_cells) - i.uvb.z);
    float shadow = sun_shadow(i.world, N);
    Targets o;
    o.colour = float4(fogged(lit_standard(natural(col.rgb), n, 1, i.world, shadow), i.world), col.a * fade);
    o.what = 0;
    o.normal = 0;
    return o;
}
