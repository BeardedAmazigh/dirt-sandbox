// The native view's own effects, which the browser does not have (docs/NATIVE_PHASE7.md 7.7), as compute passes:
//   ao_cs:   how much of the sky a point sees past what is within a metre of it (scalable ambient obscurance), at half
//            the scene's resolution, from its depth alone; the composite filters it and darkens the picture by it.
//   glow_cs: what is brighter than white (the sun, its glint on metal and water), an eighth of the resolution, blurred.
//   fxaa_cs: the finished picture's edges smoothed (the scene has no multisampling): Lottes' FXAA, the short form.
#include "common.hlsli"

#define RS "RootConstants(num32BitConstants=8, b0), DescriptorTable(SRV(t0)), DescriptorTable(UAV(u0)), DescriptorTable(SRV(t1)), " \
           "StaticSampler(s0, filter=FILTER_MIN_MAG_LINEAR_MIP_POINT, addressU=TEXTURE_ADDRESS_CLAMP, addressV=TEXTURE_ADDRESS_CLAMP)"

cbuffer Constants : register(b0) {
    uint2 size;     // what is written
    uint2 from;     // what is read
    float4 k;       // ao: near, far, tan(half the vertical view), samples. glow: blur direction (x, y; 0 0 gathers)
};
Texture2D<float4> src : register(t0);
Texture2D<float4> normals : register(t1);  // ao: alpha 0.3 marks grass and flowers (scene.hlsl)
RWTexture2D<float4> dst : register(u0);
SamplerState lin : register(s0);

// ---------------------------------------------------------------- ambient obscurance
float view_z(int2 p) {
    float d = src[clamp(p, int2(0, 0), int2(from) - 1)].x;
    float a = k.x / (k.y - k.x), b = k.x * k.y / (k.y - k.x);
    return b / (d + a);
}
// Grass and flowers are thin: seen as solid they would be black clumps in dark puddles. They neither shade nor are shaded.
bool thin(int2 p) {
    float a = normals[clamp(p, int2(0, 0), int2(from) - 1)].a;
    return a > 0.2 && a < 0.4;
}
float3 view_pos(int2 p) {
    float z = view_z(p);
    float2 ndc = ((float2(p) + 0.5) / float2(from) * 2 - 1) * float2(float(from.x) / float(from.y), 1);
    return float3(ndc * k.z * z, z);
}

[RootSignature(RS)]
[numthreads(8, 8, 1)]
void ao_cs(uint3 id : SV_DispatchThreadID) {
    if (any(id.xy >= size)) return;
    const int2 p = int2(id.xy) * 2;
    const float3 c = view_pos(p);
    if (c.z > 260 || thin(p)) {
        dst[id.xy] = float4(1, c.z, 0, 0);
        return;
    }
    // The surface's normal from the nearer neighbour on each axis, so edges keep their own side.
    float3 l = c - view_pos(p - int2(1, 0)), r = view_pos(p + int2(1, 0)) - c;
    float3 u = c - view_pos(p - int2(0, 1)), d = view_pos(p + int2(0, 1)) - c;
    float3 n = normalize(cross(abs(l.z) < abs(r.z) ? l : r, abs(u.z) < abs(d.z) ? u : d));
    if (dot(n, c) > 0) n = -n;
    const float radius = 1.1, r2 = radius * radius;
    // On the screen: that metre here, between 4 pixels and a tenth of the height.
    const float reach = clamp(radius / (k.z * c.z) * 0.5 * float(from.y), 4.0, float(from.y) * 0.1);
    // A turn of the spiral for each pixel of a 4 x 4 tile, which the composite's 4 x 4 filter averages out.
    static const float TILE[16] = {0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5};
    const float turn = TILE[(id.y & 3) * 4 + (id.x & 3)] / 16.0 * 6.2831853;
    const int count = int(k.w);
    float sum = 0;
    for (int i = 0; i < count; ++i) {
        float t = (i + 0.5) / count, a = turn + t * 5 * 6.2831853;
        int2 q = p + int2(round(float2(cos(a), sin(a)) * reach * t));
        if (thin(q)) continue;
        float3 v = view_pos(q) - c;
        float vv = dot(v, v), vn = dot(v, n);
        float f = max(r2 - vv, 0);
        sum += f * f * f * max((vn - 0.02 - 0.0008 * c.z) / (0.02 + vv), 0);
    }
    float open = max(0, 1 - sum * 5 * 1.0 / (r2 * r2 * radius) / count);
    open = lerp(0.3, 1, open);  // some light always gets in
    open = lerp(open, 1, smoothstep(120, 260, c.z));
    dst[id.xy] = float4(open, c.z, 0, 0);
}

// ---------------------------------------------------------------- glow
[RootSignature(RS)]
[numthreads(8, 8, 1)]
void glow_cs(uint3 id : SV_DispatchThreadID) {
    if (any(id.xy >= size)) return;
    float2 uv = (float2(id.xy) + 0.5) / float2(size);
    float3 s = 0;
    if (k.x == 0 && k.y == 0) {
        for (int y = 0; y < 4; ++y)
            for (int x = 0; x < 4; ++x) {
                float3 c = min(src.SampleLevel(lin, uv + (float2(x, y) * 2 - 3) / float2(from), 0).rgb, 8);
                float l = max(c.r, max(c.g, c.b));
                s += c * max(l - 1.15, 0) / max(l, 1e-3) / 16;
            }
    } else {
        static const float W[5] = {0.1964, 0.1747, 0.1210, 0.0656, 0.0405};
        for (int i = -4; i <= 4; ++i) s += src.SampleLevel(lin, uv + k.xy * i, 0).rgb * W[abs(i)];
    }
    dst[id.xy] = float4(s, 1);
}

// ---------------------------------------------------------------- edges
float luma(float3 c) { return dot(c, float3(0.299, 0.587, 0.114)); }

[RootSignature(RS)]
[numthreads(8, 8, 1)]
void fxaa_cs(uint3 id : SV_DispatchThreadID) {
    if (any(id.xy >= size)) return;
    const float2 px = 1.0 / float2(size), uv = (float2(id.xy) + 0.5) * px;
    const int2 p = int2(id.xy), mx = int2(size) - 1;
    float4 m = src[p];  // the alpha (what the pixel shows) goes through as it is
    float lm = luma(m.rgb);
    float nw = luma(src[clamp(p + int2(-1, -1), 0, mx)].rgb), ne = luma(src[clamp(p + int2(1, -1), 0, mx)].rgb);
    float sw = luma(src[clamp(p + int2(-1, 1), 0, mx)].rgb), se = luma(src[clamp(p + int2(1, 1), 0, mx)].rgb);
    float lo = min(lm, min(min(nw, ne), min(sw, se))), hi = max(lm, max(max(nw, ne), max(sw, se)));
    if (hi - lo < max(0.04, hi * 0.125)) {
        dst[id.xy] = m;
        return;
    }
    float2 dir = float2(-((nw + ne) - (sw + se)), (nw + sw) - (ne + se));
    float reduce = max((nw + ne + sw + se) * 0.25 * 0.125, 1.0 / 128);
    dir = clamp(dir / (min(abs(dir.x), abs(dir.y)) + reduce), -8, 8) * px;
    float3 a = 0.5 * (src.SampleLevel(lin, uv + dir * (1.0 / 3 - 0.5), 0).rgb + src.SampleLevel(lin, uv + dir * (2.0 / 3 - 0.5), 0).rgb);
    float3 b = a * 0.5 + 0.25 * (src.SampleLevel(lin, uv - dir * 0.5, 0).rgb + src.SampleLevel(lin, uv + dir * 0.5, 0).rgb);
    float lb = luma(b);
    dst[id.xy] = float4(lb < lo || lb > hi ? a : b, m.a);
}
