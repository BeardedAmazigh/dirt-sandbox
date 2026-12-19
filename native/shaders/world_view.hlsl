// Phase 4.4 diagnostic view of the game's world (not the game's renderer, which is Phase 6): a top-down
// picture drawn by a compute shader into a UAV texture, straight from the simulation's own GPU buffers:
// the ground mirror (rock, soil, loose per vertex) shaded by its slope with contour lines, the GPU
// water's depths over it, and a second pass drawing the grains the CPU wrote this frame.
#include "common.hlsli"

#define RS "RootConstants(num32BitConstants=12, b0), SRV(t0), SRV(t1), SRV(t2), SRV(t3), SRV(t4), DescriptorTable(UAV(u0))"

cbuffer Constants : register(b0) {
    uint width;
    uint height;
    uint verts;          // ground vertices per side (2049)
    uint n_grains;
    float metres_per_px;
    float centre_x;
    float centre_z;
    float cell;          // metres per ground cell (0.25)
    float half_extent;   // half the map's width (256 m)
    float grain_r;
    float2 pad;
};
StructuredBuffer<float> rock : register(t0);
StructuredBuffer<float> soil : register(t1);
StructuredBuffer<float> loose : register(t2);
StructuredBuffer<float2> water : register(t3);   // per fine water cell (0.25 m): wet, depth
StructuredBuffer<float4> grains : register(t4);  // x, y, z, unused
RWTexture2D<float4> output : register(u0);

float vh(int2 v) {
    v = clamp(v, 0, int(verts) - 1);
    uint i = uint(v.y) * verts + uint(v.x);
    return rock[i] + soil[i] + loose[i];
}
float height_at(float2 xz) {
    float2 g = (xz + half_extent) / cell;
    int2 i = int2(floor(g));
    float2 f = g - i;
    return lerp(lerp(vh(i), vh(i + int2(1, 0)), f.x), lerp(vh(i + int2(0, 1)), vh(i + int2(1, 1)), f.x), f.y);
}

[RootSignature(RS)]
[numthreads(8, 8, 1)]
void main(uint3 id : SV_DispatchThreadID) {
    if (id.x >= width || id.y >= height) return;
    float2 xz = float2(centre_x, centre_z) + (float2(id.xy) - 0.5 * float2(width, height)) * metres_per_px;
    float3 col = float3(0.06, 0.07, 0.08);
    if (all(abs(xz) < half_extent - cell)) {
        float e = max(metres_per_px, cell);
        float h = height_at(xz);
        float3 n = normalize(float3(height_at(xz - float2(e, 0)) - height_at(xz + float2(e, 0)), 2 * e,
                                    height_at(xz - float2(0, e)) - height_at(xz + float2(0, e))));
        float light = saturate(dot(n, normalize(float3(-0.5, 0.8, -0.3)))) * 0.8 + 0.2;
        col = lerp(float3(0.30, 0.24, 0.15), float3(0.52, 0.47, 0.30), saturate(frac(h * 0.05) * 0.6 + 0.2)) * light;
        float slope = length(n.xz) / max(n.y, 1e-3);
        float contour = abs(frac(h * 2 + 0.5) - 0.5) / max(slope * 2 * e, 1e-4);  // a line every 0.5 m
        col *= lerp(0.75, 1.0, saturate(contour));
        int2 c = int2(floor((xz + half_extent) / cell));
        uint fs = verts - 1;
        if (all(c >= 0) && all(c < int(fs))) {
            float d = water[uint(c.y) * fs + uint(c.x)].y;
            if (d > 0.004) col = lerp(col, float3(0.16, 0.36, 0.52), saturate(0.45 + d * 0.6));
        }
    }
    output[id.xy] = encoded(col);
}

// One thread per grain: a small disc, lighter when higher.
[RootSignature(RS)]
[numthreads(64, 1, 1)]
void grains_main(uint3 id : SV_DispatchThreadID) {
    if (id.x >= n_grains) return;
    float4 g = grains[id.x];
    float2 c = (g.xz - float2(centre_x, centre_z)) / metres_per_px + 0.5 * float2(width, height);
    float r = max(grain_r / metres_per_px, 0.75);
    int ir = (int)ceil(r);
    float h = height_at(g.xz);
    float3 col = lerp(float3(0.85, 0.55, 0.25), float3(1.0, 0.85, 0.6), saturate((g.y - h) / 1.5));
    for (int y = -ir; y <= ir; ++y)
        for (int x = -ir; x <= ir; ++x) {
            int2 p = int2(c) + int2(x, y);
            if (x * x + y * y <= r * r && all(p >= 0) && all(p < int2(width, height))) output[p] = encoded(col);
        }
}
