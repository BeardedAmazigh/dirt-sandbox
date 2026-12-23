// The browser's composite pass (render.ts): ink outlines round outlined objects (from the scene's normal
// and flag target and its depth), then the scene's linear
// colour through ACES at 1.08, a touch less saturation, the afternoon grade (cool shadows, warm
// highlights), a gentle S-curve, a soft vignette, then sRGB. The native view adds ambient obscurance and a glow
// (post.hlsl), a little more contrast and warmth. Alpha carries what the pixel shows (the
// scene's second target, / 255) for the smoke run's capture; the swap chain ignores it.
// The scene may be drawn smaller than the output (the GRAPHICS presets' render scale, render.ts setScale): its
// colour is then filtered up bilinearly, as the browser's canvas is; outlines and contents are read at the
// nearest scene pixel.
#include "common.hlsli"

#define RS "RootConstants(num32BitConstants=12, b0), DescriptorTable(SRV(t0)), DescriptorTable(SRV(t1)), DescriptorTable(UAV(u0)), " \
           "DescriptorTable(SRV(t2)), DescriptorTable(SRV(t3)), DescriptorTable(SRV(t4)), DescriptorTable(SRV(t5)), " \
           "StaticSampler(s0, filter=FILTER_MIN_MAG_LINEAR_MIP_POINT, addressU=TEXTURE_ADDRESS_CLAMP, addressV=TEXTURE_ADDRESS_CLAMP)"

cbuffer Constants : register(b0) {
    uint width;        // the output
    uint height;
    float near_m;      // the camera's near and far planes (reversed depth)
    float far_m;
    float outlines;    // 1 draws the ink outlines
    float line_width;  // scene pixels (render.ts: max(1, pixel ratio * 0.9))
    uint scene_w;      // the scene's targets (equal to the output at scale 1)
    uint scene_h;
    float ao_on;       // 1: darken by the ambient obscurance (post.hlsl), at half the scene's resolution
    float glow_on;     // 1: add the glow
    uint2 ao_size;
};
Texture2D<float4> scene : register(t0);
Texture2D<uint> what : register(t1);
RWTexture2D<float4> output : register(u0);
Texture2D<float4> normals : register(t2);  // normal * 0.5 + 0.5, flag (0.3 grass and flowers, 0.5 ground, 1 outlined)
Texture2D<float> depth : register(t3);     // reversed: 1 at the near plane, 0 at the far

Texture2D<float2> ao : register(t4);       // how open to the sky, the view distance there
Texture2D<float4> glow : register(t5);
SamplerState lin : register(s0);

// The obscurance here: 4 x 4 of its pixels (a whole tile of its noise), those at about this pixel's distance.
float openness(int2 p, float z) {
    float s = 0, w = 0;
    int2 c = p / 2;
    for (int y = -2; y < 2; ++y)
        for (int x = -2; x < 2; ++x) {
            float2 a = ao[clamp(c + int2(x, y) + (p & 1), int2(0, 0), int2(ao_size) - 1)];
            float k = max(1e-4, 1 - abs(a.y - z) / (0.12 + z * 0.02));
            s += a.x * k;
            w += k;
        }
    return s / w;
}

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
    const bool same = scene_w == width && scene_h == height;
    // Where this output pixel falls in the scene (in scene pixels).
    float2 sp = (float2(id.xy) + 0.5) * float2(scene_w, scene_h) / float2(width, height) - 0.5;
    int2 p0 = same ? int2(id.xy) : clamp(int2(round(sp)), int2(0, 0), int2(scene_w - 1, scene_h - 1));
    float3 col;
    if (same) {
        col = scene[p0].rgb;
    } else {
        int2 a = int2(floor(sp));
        float2 f = sp - float2(a);
        int2 mx = int2(scene_w - 1, scene_h - 1);
        int2 a0 = clamp(a, int2(0, 0), mx), a1 = clamp(a + int2(1, 1), int2(0, 0), mx);
        float3 c00 = scene[a0].rgb, c10 = scene[int2(a1.x, a0.y)].rgb;
        float3 c01 = scene[int2(a0.x, a1.y)].rgb, c11 = scene[a1].rgb;
        col = lerp(lerp(c00, c10, f.x), lerp(c01, c11, f.x), f.y);
    }

    const uint kind = what[p0];
    if (ao_on > 0.5 && kind != 0 && kind != 2) {  // not the sky, nor the water (its bed's depth is what is there)
        // The sun reaches into places the sky does not: less of it where the picture is bright.
        float lum = dot(col, float3(0.2126, 0.7152, 0.0722));
        col *= lerp(openness(p0, lin_depth(p0)), 1.0, 0.45 * smoothstep(0.3, 1.1, lum));
    }

    // ---- Ink outlines (only around flagged objects): render.ts, sampling a pixel away each side.
    float4 c0 = normals[p0];
    float d0 = lin_depth(p0);
    float edge = 0.0;
    if (outlines > 0.5) {
        const int2 offs[4] = {int2(1, 0), int2(-1, 0), int2(0, 1), int2(0, -1)};
        for (int k = 0; k < 4; k++) {
            int2 p1 = clamp(p0 + int2(round(float2(offs[k]) * line_width)), int2(0, 0), int2(scene_w - 1, scene_h - 1));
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

    if (glow_on > 0.5) col += glow.SampleLevel(lin, (float2(id.xy) + 0.5) / float2(width, height), 0).rgb * 0.35;

    col = aces(col * 1.08);
    float l = dot(col, float3(0.2126, 0.7152, 0.0722));
    col = lerp(l.xxx, col, 1.02);
    col *= lerp(float3(0.94, 0.985, 1.06), float3(1.045, 1.0, 0.94), smoothstep(0.15, 0.75, l));
    col = saturate(col);
    col = lerp(col, col * col * (3.0 - 2.0 * col), 0.26);
    float2 q = (float2(id.xy) + 0.5) / float2(width, height) - 0.5;
    col *= 1.0 - dot(q, q) * 0.3;
    output[id.xy] = float4(to_srgb(saturate(col)), float(kind) / 255.0);
}
