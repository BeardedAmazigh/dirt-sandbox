// The browser's composite pass (render.ts), without its ink outlines (Phase 6.2): the scene's linear
// colour through ACES at 1.08, a touch less saturation, the afternoon grade (cool shadows, warm
// highlights), a gentle S-curve, a soft vignette, then sRGB. Alpha carries what the pixel shows (the
// scene's second target, / 255) for the smoke run's capture; the swap chain ignores it.
#include "common.hlsli"

#define RS "RootConstants(num32BitConstants=4, b0), DescriptorTable(SRV(t0)), DescriptorTable(SRV(t1)), DescriptorTable(UAV(u0))"

cbuffer Constants : register(b0) {
    uint width;
    uint height;
    float2 pad;
};
Texture2D<float4> scene : register(t0);
Texture2D<uint> what : register(t1);
RWTexture2D<float4> output : register(u0);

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
