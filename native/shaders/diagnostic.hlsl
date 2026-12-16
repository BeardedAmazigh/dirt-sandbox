// Phase 2 diagnostic view (not gameplay): a top-down picture of the live Rapier test world, drawn by a
// compute shader into a UAV texture. It proves the data path C++ -> Rust (Rapier) -> C++ -> GPU:
// the heights are the heightfield handed to Rapier, and the bodies are the poses Rapier returned this
// frame, written by the CPU straight into an upload buffer (no readback). A second pass draws the grains
// of dirt_core's grain solver, one thread per grain.
#include "common.hlsli"

#define RS "RootConstants(num32BitConstants=12, b0), SRV(t0), SRV(t1), SRV(t2), DescriptorTable(UAV(u0))"

cbuffer Constants : register(b0) {
    uint width;          // output texture size
    uint height;
    uint n_bodies;
    uint cells;          // heightfield cells per side (heights are (cells+1)^2, column-major)
    float extent;        // heightfield width in metres (centred on the origin)
    float metres_per_px;
    float centre_x;
    float centre_z;
    uint n_grains;
    float grain_r;
    float2 pad;
};
StructuredBuffer<float> heights : register(t0);
StructuredBuffer<float4> bodies : register(t1);  // x, y, z, size: >0 ball radius, <0 box half extent
StructuredBuffer<float4> grains : register(t2);  // x, y, z, age: the grain solver's own array
RWTexture2D<float4> output : register(u0);

float height_at(float2 xz) {
    float2 g = saturate((xz / extent) + 0.5) * cells;   // grid coordinates; rows along z, columns along x
    uint2 i = min((uint2)g, cells - 1);
    float2 f = g - i;
    uint n = cells + 1;
    float h00 = heights[i.y + i.x * n], h01 = heights[i.y + 1 + i.x * n];
    float h10 = heights[i.y + (i.x + 1) * n], h11 = heights[i.y + 1 + (i.x + 1) * n];
    return lerp(lerp(h00, h01, f.y), lerp(h10, h11, f.y), f.x);
}

[RootSignature(RS)]
[numthreads(8, 8, 1)]
void main(uint3 id : SV_DispatchThreadID) {
    if (id.x >= width || id.y >= height) return;
    float2 xz = float2(centre_x, centre_z) + (float2(id.xy) - 0.5 * float2(width, height)) * metres_per_px;
    float3 col = float3(0.06, 0.07, 0.08);
    if (all(abs(xz) <= 0.5 * extent)) {
        float e = metres_per_px;
        float h = height_at(xz);
        float3 n = normalize(float3(height_at(xz - float2(e, 0)) - height_at(xz + float2(e, 0)), 2 * e,
                                    height_at(xz - float2(0, e)) - height_at(xz + float2(0, e))));
        float light = saturate(dot(n, normalize(float3(-0.5, 0.8, -0.3)))) * 0.8 + 0.2;
        col = lerp(float3(0.35, 0.25, 0.16), float3(0.55, 0.43, 0.30), saturate(h * 1.5 + 0.5)) * light;
        float slope = length(n.xz) / max(n.y, 1e-3);           // metres of rise per metre
        float contour = abs(frac(h * 10 + 0.5) - 0.5) / max(slope * 10 * e, 1e-4);
        col *= lerp(0.7, 1.0, saturate(contour));
    }
    for (uint b = 0; b < n_bodies; ++b) {
        float4 s = bodies[b];
        float2 d = xz - s.xz;
        bool inside = s.w > 0 ? dot(d, d) <= s.w * s.w : all(abs(d) <= -s.w);
        if (inside) col = lerp(float3(0.9, 0.6, 0.1), float3(1.0, 0.95, 0.8), saturate(s.y * 0.25));
    }
    output[id.xy] = encoded(col);
}

// One thread per grain: a small disc, lighter when higher in the heap.
[RootSignature(RS)]
[numthreads(64, 1, 1)]
void grains_main(uint3 id : SV_DispatchThreadID) {
    if (id.x >= n_grains) return;
    float4 g = grains[id.x];
    float2 c = (g.xz - float2(centre_x, centre_z)) / metres_per_px + 0.5 * float2(width, height);
    float r = max(grain_r / metres_per_px, 0.75);
    int ir = (int)ceil(r);
    float3 col = lerp(float3(0.32, 0.22, 0.14), float3(0.78, 0.62, 0.45), saturate(g.y / 1.2));
    for (int y = -ir; y <= ir; ++y)
        for (int x = -ir; x <= ir; ++x) {
            int2 p = int2(c) + int2(x, y);
            if (x * x + y * y <= r * r && all(p >= 0) && all(p < int2(width, height))) output[p] = encoded(col);
        }
}
