// The browser's composite pass (render.ts): ink outlines round outlined objects (from the scene's normal
// and flag target and its depth), then the scene's linear
// colour through ACES at 1.08, a touch less saturation, the afternoon grade (cool shadows, warm
// highlights), a gentle S-curve, a soft vignette, then sRGB. Alpha carries what the pixel shows (the
// scene's second target, / 255) for the smoke run's capture; the swap chain ignores it.
#include "common.hlsli"

#define RS "RootConstants(num32BitConstants=8, b0), DescriptorTable(SRV(t0)), DescriptorTable(SRV(t1)), DescriptorTable(UAV(u0)), " \
           "DescriptorTable(SRV(t2)), DescriptorTable(SRV(t3))"

cbuffer Constants : register(b0) {
    uint width;
    uint height;
    float near_m;      // the camera's near and far planes (reversed depth)
    float far_m;
    float outlines;    // 1 draws the ink outlines
    float line_width;  // pixels (render.ts: max(1, pixel ratio * 0.9))
    float2 pad;
};
Texture2D<float4> scene : register(t0);
Texture2D<uint> what : register(t1);
RWTexture2D<float4> output : register(u0);
Texture2D<float4> normals : register(t2);  // normal * 0.5 + 0.5, flag (0.5 ground, 1 outlined)
Texture2D<float> depth : register(t3);     // reversed: 1 at the near plane, 0 at the far

// View distance from the reversed depth: z = b / d - a, with a = n / (f - n), b = n f / (f - n).
float lin_depth(int2 p) {
    float a = near_m / (far_m - near_m), b = near_m * far_m / (far_m - near_m);
    return b / (depth[p] + a);
}

float3 aces(float3 x) {
    const float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
    return saturate((x * (a * x + b)) / (x * (c * x + d) + e));
}
float3 to_srgb(float3 c) {
    return lerp(c * 12.92, 1.055 * pow(c, 1.0 / 2.4) - 0.055, step(0.0031308, c));
}

[RootSignature(RS)]
[numthreads(8, 8, 1)]
void main(uint3 id : SV_DispatchThreadID) {
    if (id.x >= width || id.y >= height) return;
    float3 col = scene[id.xy].rgb;

    // ---- Ink outlines (only around flagged objects): render.ts, sampling a pixel away each side.
    int2 p0 = int2(id.xy);
    float4 c0 = normals[p0];
    float d0 = lin_depth(p0);
    float edge = 0.0;
    if (outlines > 0.5) {
        const int2 offs[4] = {int2(1, 0), int2(-1, 0), int2(0, 1), int2(0, -1)};
        for (int k = 0; k < 4; k++) {
            int2 p1 = clamp(p0 + int2(round(float2(offs[k]) * line_width)), int2(0, 0), int2(width - 1, height - 1));
            float4 c1 = normals[p1];
            if (max(c0.a, c1.a) < 0.99) continue;  // neither side is an outlined object
            float d1 = lin_depth(p1);
            // The nearer pixel must be the outlined one, so terrain in front hides lines.
            bool nearIsObj = (d0 <= d1) ? (c0.a > 0.99) : (c1.a > 0.99);
            if (!nearIsObj) continue;
            float dd = abs(d0 - d1) / min(d0, d1);
            float nd = 1.0 - dot(c0.rgb * 2.0 - 1.0, c1.rgb * 2.0 - 1.0);
            float e = max(step(0.035, dd), step(0.55, nd));
            if (abs(c0.a - c1.a) > 0.01) e = 1.0;
            edge = max(edge, e);
        }
    }
    // Fade lines with distance so far forests stay soft.
    edge *= 1.0 - smoothstep(60.0, 220.0, d0);
    col = lerp(col, col * 0.08, edge * 0.85);

    col = aces(col * 1.08);
    float l = dot(col, float3(0.2126, 0.7152, 0.0722));
    col = lerp(l.xxx, col, 0.97);
    col *= lerp(float3(0.95, 0.99, 1.05), float3(1.035, 1.0, 0.95), smoothstep(0.15, 0.75, l));
    col = saturate(col);
    col = lerp(col, col * col * (3.0 - 2.0 * col), 0.18);
    float2 q = (float2(id.xy) + 0.5) / float2(width, height) - 0.5;
    col *= 1.0 - dot(q, q) * 0.35;
    output[id.xy] = float4(to_srgb(saturate(col)), float(what[id.xy]) / 255.0);
}
