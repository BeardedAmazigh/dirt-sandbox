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
// (sky 0, ground 1, water 2, grain 3) for the smoke checks.
#include "common.hlsli"

#define RS "CBV(b0), RootConstants(num32BitConstants=4, b1), SRV(t0), SRV(t1), SRV(t2), SRV(t3), SRV(t4), SRV(t5), SRV(t6)"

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
    uint chunks;           uint n_grains;       float2 pad;
};
cbuffer Draw : register(b1) {
    uint first;  // this draw's first entry in the chunk list
    uint step;   // vertex step of its level of detail (1, 2, 4, 8)
    uint cells;  // cells a side of its chunks (64 / step)
    uint kind;
};
StructuredBuffer<float> rock : register(t0);
StructuredBuffer<float> soil : register(t1);
StructuredBuffer<float> loose : register(t2);
StructuredBuffer<uint2> colours : register(t3);
StructuredBuffer<float2> water : register(t4);   // per fine water cell: wet, depth
StructuredBuffer<uint> chunk_list : register(t5);
StructuredBuffer<float4> grains : register(t6);   // x, y, z, unused

static const float PI = 3.14159265358979;

struct Targets {
    float4 colour : SV_Target0;
    uint what : SV_Target1;
};

float height(uint ix, uint iz) {
    uint i = iz * verts + ix;
    return rock[i] + soil[i] + loose[i];
}

// three.js: irradiance from the hemisphere and the sun, times the Lambert BRDF (albedo / pi).
float3 lit(float3 albedo, float3 n) {
    float3 hemi = lerp(hemi_ground, hemi_sky, 0.5 * n.y + 0.5) * hemi_intensity;
    float3 sun = sun_colour * sun_intensity * saturate(dot(n, sun_dir));
    return albedo / PI * (hemi + sun);
}
// three.js Fog: linear in view depth, with a smoothstep.
float3 fogged(float3 c, float3 world) {
    float depth = dot(world - eye, cam_forward);
    return lerp(c, fog_colour, smoothstep(fog_near, fog_far, depth));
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

float h21(float2 p) { return frac(sin(dot(p, float2(127.1, 311.7))) * 43758.5453); }
float vn(float2 p) {
    float2 i = floor(p), f = frac(p);
    f = f * f * (3.0 - 2.0 * f);
    return lerp(lerp(h21(i), h21(i + float2(1, 0)), f.x), lerp(h21(i + float2(0, 1)), h21(i + float2(1, 1)), f.x), f.y);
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
    return o;
}

// ---------------------------------------------------------------- ground
// The chunk vertex `id` of this draw's level of detail: grid vertex (k, j), or a skirt hanging below one.
void chunk_vertex(uint id, uint instance, out uint ix, out uint iz, out bool skirt) {
    uint row = cells + 1, gv = row * row;
    uint k, j;
    skirt = id >= gv;
    if (!skirt) {
        k = id % row;
        j = id / row;
    } else {
        uint s = id - gv, side = s / row, t = s % row;
        // skirtGrid
        if (side == 0) { k = t; j = 0; }
        else if (side == 1) { k = cells; j = t; }
        else if (side == 2) { k = t; j = cells; }
        else { k = 0; j = t; }
    }
    uint c = chunk_list[first + instance];
    ix = (c % chunks) * 64 + k * step;
    iz = (c / chunks) * 64 + j * step;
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
    float hl = height(ix >= step ? ix - step : 0, iz), hr = height(min(n, ix + step), iz);
    float hd = height(ix, iz >= step ? iz - step : 0), hu = height(ix, min(n, iz + step));
    GroundOut o;
    o.normal = normalize(float3(hl - hr, 2 * step * cell, hd - hu));
    o.world = float3(ix * cell - half_extent, h - (skirt ? 0.6 + step * 0.9 : 0), iz * cell - half_extent);
    o.pos = mul(float4(o.world, 1), view_proj);
    uint2 p = colours[iz * verts + ix];
    o.colour = float3(f16tof32(p.x), f16tof32(p.x >> 16), f16tof32(p.y));
    o.rocky_loose_bare = float3(p.y >> 31, ((p.y >> 16) & 255) / 255.0, ((p.y >> 24) & 127) / 127.0);
    return o;
}

[RootSignature(RS)]
Targets ground_ps(GroundOut i) {
    Targets o;
    o.colour = float4(fogged(lit(i.colour, normalize(i.normal)), i.world), 1);
    o.what = 1;
    return o;
}

// ---------------------------------------------------------------- water
struct WaterOut {
    float4 pos : SV_Position;
    float3 world : WORLD;
    float depth : DEPTH;
    float skirt : SKIRT;  // 1 on skirt vertices: water needs no skirts, and on a see-through surface they show
};

[RootSignature(RS)]
WaterOut water_vs(uint id : SV_VertexID, uint instance : SV_InstanceID) {
    uint ix, iz;
    bool skirt;
    chunk_vertex(id, instance, ix, iz, skirt);
    uint n = verts - 1;  // water cells a side
    float h = height(ix, iz);
    // The surface over the wet cells round the vertex; dry vertices sink below the ground.
    float sum = 0, deepest = 0;
    uint wet = 0;
    for (int dz = -1; dz <= 0; ++dz)
        for (int dx = -1; dx <= 0; ++dx) {
            int cx = int(ix) + dx, cz = int(iz) + dz;
            if (cx < 0 || cz < 0 || cx >= int(n) || cz >= int(n)) continue;
            float d = water[uint(cz) * n + uint(cx)].y;
            if (d <= 0.004) continue;
            float ground = 0.25 * (height(cx, cz) + height(cx + 1, cz) + height(cx, cz + 1) + height(cx + 1, cz + 1));
            sum += ground + d;
            deepest = max(deepest, d);
            ++wet;
        }
    WaterOut o;
    float y = wet ? sum / wet : h - 0.05;
    o.world = float3(ix * cell - half_extent, y, iz * cell - half_extent);
    o.depth = deepest;
    o.skirt = skirt ? 1 : 0;
    o.pos = mul(float4(o.world, 1), view_proj);
    return o;
}

[RootSignature(RS)]
Targets water_ps(WaterOut i) {
    if (i.depth < 0.01 || i.skirt > 0) discard;
    // Shallow water shows the bed; deep water is a dark teal; the sky shows in it at grazing angles.
    float3 n = float3(0, 1, 0);
    float3 v = normalize(eye - i.world);
    float fresnel = 0.02 + 0.98 * pow(1 - saturate(dot(n, v)), 5);
    float3 body = lerp(float3(0.06, 0.18, 0.17), float3(0.015, 0.06, 0.07), saturate(i.depth * 0.8));
    float3 col = lerp(lit(body, n), lerp(sky_horizon, sky_top, 0.35), fresnel);
    Targets o;
    o.colour = float4(fogged(col, i.world), lerp(0.55, 0.9, saturate(i.depth * 1.2)));
    o.what = 2;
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
    o.tint = TINTS[instance % 5];
    return o;
}

[RootSignature(RS)]
Targets grains_ps(GrainOut i) {
    float3 n = normalize(cross(ddy(i.world), ddx(i.world)));
    if (dot(n, eye - i.world) < 0) n = -n;
    Targets o;
    o.colour = float4(fogged(lit(i.tint, n), i.world), 1);
    o.what = 3;
    return o;
}
