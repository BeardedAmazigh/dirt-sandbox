// The soil grains' solver on the GPU: the browser's WebGPU solver (src/gpu/grainsGpu.ts), pass for
// pass, with the same buffers, layout and arithmetic. Driven by gpu::GpuGrains (src/gpu/grains_gpu.cpp);
// src/sim/grains_mirror.cpp is the same passes in C++ single precision, for checking on machines
// without Direct3D 12.
//
// Per step: edits (the game's changes to the grain list), then per substep
//   clear_counts, predict (gravity, damping, new cell, rank in the cell), scan (cell starts),
//   scatter (grains sorted by cell), iters x (contacts, boundary), finish (velocities, age).
//
// As in the browser, a grain's rank in its cell comes from an atomic counter, so the order in which a
// grain's contacts are summed, and with it the last bit of the result, can change from run to run.
// The browser's own GPU solver does the same (tests/gpu_grains_tests.cpp measures it).

#define RS "RootConstants(num32BitConstants=28, b0), UAV(u0), UAV(u1), UAV(u2), SRV(t0), SRV(t1), SRV(t2)"

cbuffer Params : register(b0) {
    uint n;  uint sub;  uint nB;   uint nBed;
    float h; float R;   float cellS; float gy;
    float muS; float muK; float muG; float omega;
    float vMax; float vFresh; float dvMax; uint nOps;
    float tN; uint tV;  float tCell; float tHalf;
    uint bkOff; uint bedOff; uint bedHOff; uint opsOff;
    float damp; float PLATE; float UNDER_FLOOR; uint MAX;
};
// Grain state: positions (w: age) | previous positions (w: speed before the solve) | velocities | scratch.
RWStructuredBuffer<float4> S : register(u0);
// Cell of each grain (xyz, hash) | rank in its cell | grains sorted by cell | first sorted index per cell.
RWStructuredBuffer<uint> I : register(u1);
RWStructuredBuffer<uint> C : register(u2);
// Bucket shapes: distance fields, cavity/outline masks, outlines.
StructuredBuffer<float> F : register(t0);
// This step: bucket and bed records per substep, bed heaps, edit ops.
StructuredBuffer<float> D : register(t1);
// Ground heights per terrain vertex.
StructuredBuffer<float> H : register(t2);

static const uint HASH = 1u << 16;
static const uint REC = 68;
static const uint OP = 12;
static const uint OP_ADD = 1, OP_MOVE = 2, OP_SETV = 3, OP_SPILL = 4;

uint RANK() { return 4u * MAX; }
uint SORTED() { return 5u * MAX; }
uint STARTS() { return 6u * MAX; }

uint hashc(int3 c) {
    const uint3 u = asuint(c);
    return ((u.x * 73856093u) ^ (u.y * 19349663u) ^ (u.z * 83492791u)) & (HASH - 1u);
}
int3 cellOf(uint i) { return int3(asint(I[4u * i]), asint(I[4u * i + 1u]), asint(I[4u * i + 2u])); }
// WGSL's select(f, t, c).
float sel(float f, float t, bool c) { return c ? t : f; }

[RootSignature(RS)] [numthreads(1, 1, 1)] void edits() {
    for (uint k = 0; k < nOps; k++) {
        const uint o = opsOff + k * OP;
        const uint t = uint(D[o]);
        const uint i = uint(D[o + 1u]);
        const uint j = uint(D[o + 2u]);
        if (t == OP_ADD) {
            const float4 x = float4(D[o + 4u], D[o + 5u], D[o + 6u], 0.0);
            S[i] = x; S[MAX + i] = x; S[2u * MAX + i] = float4(D[o + 8u], D[o + 9u], D[o + 10u], 0.0);
        } else if (t == OP_MOVE) {
            S[i] = S[j]; S[MAX + i] = S[MAX + j]; S[2u * MAX + i] = S[2u * MAX + j];
        } else if (t == OP_SETV) {
            S[2u * MAX + i] = float4(D[o + 8u], D[o + 9u], D[o + 10u], 0.0);
        } else if (t == OP_SPILL) {
            float3 v = S[2u * MAX + i].xyz;
            const float hs = length(v.xz);
            if (hs > D[o + 8u]) { v = float3(v.x * D[o + 8u] / hs, v.y, v.z * D[o + 8u] / hs); }
            v.y = min(v.y, 0.0);
            S[2u * MAX + i] = float4(v, 0.0);
        }
    }
}

[RootSignature(RS)] [numthreads(256, 1, 1)] void clear_counts(uint3 g : SV_DispatchThreadID) {
    if (g.x < HASH) { C[g.x] = 0u; }
}

[RootSignature(RS)] [numthreads(64, 1, 1)] void predict(uint3 g : SV_DispatchThreadID) {
    const uint i = g.x;
    if (i >= n) { return; }
    float3 v = S[2u * MAX + i].xyz;
    v.y += gy * h;
    v *= damp;
    const float4 x0 = S[i];
    S[MAX + i] = float4(x0.xyz, length(v));
    const float3 x = x0.xyz + v * h;
    S[i] = float4(x, x0.w);
    S[2u * MAX + i] = float4(v, 0.0);
    const int3 c = int3(floor(x / cellS));
    const uint hh = hashc(c);
    I[4u * i] = asuint(c.x); I[4u * i + 1u] = asuint(c.y); I[4u * i + 2u] = asuint(c.z); I[4u * i + 3u] = hh;
    uint rank;
    InterlockedAdd(C[hh], 1u, rank);
    I[RANK() + i] = rank;
}

groupshared uint part[256];
[RootSignature(RS)] [numthreads(256, 1, 1)] void scan(uint3 l : SV_GroupThreadID) {
    const uint per = HASH / 256u;
    const uint b = l.x * per;
    uint s = 0u;
    for (uint k = 0; k < per; k++) { s += C[b + k]; }
    part[l.x] = s;
    GroupMemoryBarrierWithGroupSync();
    for (uint off = 1u; off < 256u; off = off << 1u) {
        uint t = 0u;
        if (l.x >= off) { t = part[l.x - off]; }
        GroupMemoryBarrierWithGroupSync();
        part[l.x] += t;
        GroupMemoryBarrierWithGroupSync();
    }
    uint run = part[l.x] - s;
    for (uint k2 = 0; k2 < per; k2++) { I[STARTS() + b + k2] = run; run += C[b + k2]; }
}

[RootSignature(RS)] [numthreads(64, 1, 1)] void scatter(uint3 g : SV_DispatchThreadID) {
    const uint i = g.x;
    if (i >= n) { return; }
    const uint hh = I[4u * i + 3u];
    I[SORTED() + I[STARTS() + hh] + I[RANK() + i]] = i;
}

// Grain on grain: non-penetration and static / kinetic friction, every contact of a grain at once,
// averaged (Jacobi with over-relaxation).
[RootSignature(RS)] [numthreads(64, 1, 1)] void contacts(uint3 g : SV_DispatchThreadID) {
    const uint i = g.x;
    if (i >= n) { return; }
    const float4 xi4 = S[i];
    const float3 xi = xi4.xyz;
    const float3 pi = S[MAX + i].xyz;
    const int3 ci = cellOf(i);
    const float d0 = 2.0 * R;
    float3 dx = float3(0.0, 0.0, 0.0);
    float cnt = 0.0;
    for (int a = -1; a <= 1; a++) {
        for (int b = -1; b <= 1; b++) {
            for (int c = -1; c <= 1; c++) {
                const int3 cc = ci + int3(a, b, c);
                const uint hh = hashc(cc);
                const uint st = I[STARTS() + hh];
                const uint en = st + C[hh];
                for (uint k = st; k < en; k++) {
                    const uint j = I[SORTED() + k];
                    if (j == i) { continue; }
                    if (any(cellOf(j) != cc)) { continue; }
                    const float3 xj = S[j].xyz;
                    float3 nrm = xj - xi;
                    const float d2 = dot(nrm, nrm);
                    if (d2 >= d0 * d0 || d2 < 1e-12) { continue; }
                    const float d = sqrt(d2);
                    nrm = nrm / d;
                    const float pen = d0 - d;
                    float3 corr = -nrm * (pen * 0.5);
                    float3 r = (xj - S[MAX + j].xyz) - (xi - pi);
                    r = r - dot(r, nrm) * nrm;
                    const float rt = length(r);
                    if (rt > 1e-9) {
                        const float kk = sel(min(1.0, muK * pen / rt), 1.0, rt < muS * pen);
                        corr += r * (kk * 0.5);
                    }
                    dx += corr;
                    cnt += 1.0;
                }
            }
        }
    }
    float3 o = xi;
    if (cnt > 0.0) { o = xi + dx * min(1.0, omega / cnt); }
    S[3u * MAX + i] = float4(o, xi4.w);
}

// A record's matrices are column-major (as three.js and WGSL's mat4x4f keep them).
struct M4 { float4 c0, c1, c2, c3; };
M4 m4(uint o) {
    M4 m;
    m.c0 = float4(D[o], D[o + 1u], D[o + 2u], D[o + 3u]);
    m.c1 = float4(D[o + 4u], D[o + 5u], D[o + 6u], D[o + 7u]);
    m.c2 = float4(D[o + 8u], D[o + 9u], D[o + 10u], D[o + 11u]);
    m.c3 = float4(D[o + 12u], D[o + 13u], D[o + 14u], D[o + 15u]);
    return m;
}
float4 mul4(M4 m, float4 v) { return m.c0 * v.x + m.c1 * v.y + m.c2 * v.z + m.c3 * v.w; }
float4 v4(uint o) { return float4(D[o], D[o + 1u], D[o + 2u], D[o + 3u]); }

struct Rec { M4 mk, mp, inv; float4 ce, a, b, c, d; };
Rec rec(uint o) {
    Rec r;
    r.mk = m4(o); r.mp = m4(o + 16u); r.inv = m4(o + 32u);
    r.ce = v4(o + 48u); r.a = v4(o + 52u); r.b = v4(o + 56u); r.c = v4(o + 60u); r.d = v4(o + 64u);
    return r;
}

// Bucket record: a = (cx, halfW, gy0, gz0), b = (res, gw, gh, open), c = (y0, y1, z0, z1),
// d = (field offset, outline offset, outline points, mouth edge).
float distAt(Rec k, float y, float z) {
    const float fy = (y - k.a.z) / k.b.x;
    const float fz = (z - k.a.w) / k.b.x;
    const int iy = int(floor(fy)); const int iz = int(floor(fz));
    const int gw = int(k.b.y); const int gh = int(k.b.z);
    if (iy < 0 || iz < 0 || iy >= gw - 1 || iz >= gh - 1) { return 1.0; }
    const float ty = fy - float(iy); const float tz = fz - float(iz);
    const uint c = uint(k.d.x) + uint(iz * gw + iy);
    const uint W = uint(gw);
    return (F[c] * (1.0 - ty) + F[c + 1u] * ty) * (1.0 - tz) + (F[c + W] * (1.0 - ty) + F[c + W + 1u] * ty) * tz;
}
// bit 1: inside the cavity; bit 2: inside the outline.
uint maskAt(Rec k, float y, float z) {
    const int iy = int(floor((y - k.a.z) / k.b.x + 0.5));
    const int iz = int(floor((z - k.a.w) / k.b.x + 0.5));
    const int gw = int(k.b.y); const int gh = int(k.b.z);
    if (iy < 0 || iz < 0 || iy >= gw || iz >= gh) { return 0u; }
    return uint(F[uint(k.d.x) + uint(gw * gh) + uint(iz * gw + iy)]);
}
float3 pushOut(Rec k, float y, float z) {
    float best = 1e9;
    float2 o = float2(0.0, 0.0);
    const uint hn = uint(k.d.z); const uint ho = uint(k.d.y); const uint me = uint(k.d.w);
    for (uint e = 0u; e < hn; e++) {
        if (e == me) { continue; }
        const uint e2 = (e + 1u) % hn;
        const float2 p = float2(F[ho + 2u * e], F[ho + 2u * e + 1u]);
        const float2 q = float2(F[ho + 2u * e2], F[ho + 2u * e2 + 1u]);
        const float2 ed = q - p;
        const float l = length(ed);
        if (l < 1e-6) { continue; }
        const float2 nrm = float2(ed.y / l, -ed.x / l);
        const float d = -((y - p.x) * nrm.x + (z - p.y) * nrm.y);
        if (d < best) { best = d; o = nrm; }
    }
    return float3(best, o);
}

// Bed record: a = (halfW, zTail, zRamp, zFront), b = (floorY, lipY, bottomY, wallTop),
// c = (frontTop, wall, cell x, cell z), d = (heap offset, nx, nz, 0).
float floorAt(Rec k, float z) {
    if (z >= k.a.z) { return k.b.x; }
    return k.b.x + (k.b.y - k.b.x) * (k.a.z - max(z, k.a.y)) / (k.a.z - k.a.y);
}
float heapAt(Rec k, float x, float z) {
    const float nx = k.d.y; const float nz = k.d.z;
    const float fx = clamp((x + k.a.x) / k.c.z - 0.5, 0.0, nx - 1.0);
    const float fz = clamp((z - k.a.y) / k.c.w - 0.5, 0.0, nz - 1.0);
    const float x0 = min(nx - 2.0, floor(fx)); const float z0 = min(nz - 2.0, floor(fz));
    const float tx = fx - x0; const float tz = fz - z0;
    const uint nn = uint(nx);
    const uint o = bedHOff + uint(k.d.x) + uint(z0) * nn + uint(x0);
    return (D[o] * (1.0 - tx) + D[o + 1u] * tx) * (1.0 - tz) + (D[o + nn] * (1.0 - tx) + D[o + nn + 1u] * tx) * tz;
}

float heightAt(float x, float z) {
    const float gx = clamp((x + tHalf) / tCell, 0.0, tN - 1e-3);
    const float gz = clamp((z + tHalf) / tCell, 0.0, tN - 1e-3);
    const float ix = floor(gx); const float iz = floor(gz);
    const float fx = gx - ix; const float fz = gz - iz;
    const uint i = uint(iz) * tV + uint(ix);
    return (H[i] * (1.0 - fx) + H[i + 1u] * fx) * (1.0 - fz) + (H[i + tV] * (1.0 - fx) + H[i + tV + 1u] * fx) * fz;
}

// WGSL's sign(): -1, 0 or 1 as a float.
float fsign(float v) { return v > 0.0 ? 1.0 : (v < 0.0 ? -1.0 : 0.0); }

// After a solid pushed the grain to wNow (its point on the solid moved from wPrev): earth does not
// bounce off the solid, and rubs on it with Coulomb friction.
void rub(inout float3 x, inout float3 p, float3 wNow, float3 wPrev, float3 nn, float pen) {
    x = wNow;
    float3 r = (x - p) - (wNow - wPrev);
    const float rn = dot(r, nn);
    if (rn > 0.0) { p = p + nn * rn; }
    r = r - rn * nn;
    const float rt = length(r);
    if (rt < 1e-9) { return; }
    const float kk = sel(min(1.0, muK * pen / rt), 1.0, rt < muS * pen);
    x = x - r * kk;
}

// Buckets, beds and the ground, for each grain in turn.
[RootSignature(RS)] [numthreads(64, 1, 1)] void boundary(uint3 g : SV_DispatchThreadID) {
    const uint i = g.x;
    if (i >= n) { return; }
    const float4 x4 = S[3u * MAX + i];
    float3 x = x4.xyz;
    float3 p = S[MAX + i].xyz;
    bool shield = false;
    for (uint b = 0u; b < nB; b++) {
        const Rec k = rec(bkOff + (sub * nB + b) * REC);
        const float3 e = x - k.ce.xyz;
        if (dot(e, e) > k.ce.w * k.ce.w) { continue; }
        float3 loc = mul4(k.inv, float4(x, 1.0)).xyz;
        const float cx = k.a.x; const float halfW = k.a.y; const float w = halfW + PLATE;
        const float ax = abs(loc.x - cx);
        if (ax < halfW && (maskAt(k, loc.y, loc.z) & 2u) != 0u) { shield = true; }
        if (ax > w + R || loc.y < k.c.x - R || loc.y > k.c.y + R || loc.z < k.c.z - R || loc.z > k.c.w + R) { continue; }
        float3 nrm = float3(0.0, 0.0, 0.0);
        float pen = 0.0;
        if (ax < w) {
            const float d = distAt(k, loc.y, loc.z);
            if (d < R) {
                const float s = k.b.x;
                float2 gr = float2(distAt(k, loc.y + s, loc.z) - distAt(k, loc.y - s, loc.z), distAt(k, loc.y, loc.z + s) - distAt(k, loc.y, loc.z - s));
                const float gl = length(gr);
                if (gl > 1e-6) {
                    gr = gr / gl;
                    const float push = R - d;
                    loc = float3(loc.x, loc.y + gr.x * push, loc.z + gr.y * push);
                    pen = push; nrm = float3(0.0, gr.x, gr.y);
                }
            }
        }
        const uint m = maskAt(k, loc.y, loc.z);
        const bool inProf = (m & 1u) != 0u;
        const bool inHull = (m & 2u) != 0u;
        if (k.b.w < 0.5 && inHull && ax > halfW - R && ax < w + R) {
            float sgn = fsign(loc.x - cx);
            if (sgn == 0.0) { sgn = 1.0; }
            const bool insideSide = ax < halfW + PLATE * 0.5;
            const float tgt = sel(w + R, halfW - R, insideSide);
            const float push = abs(ax - tgt);
            loc.x = cx + sgn * tgt;
            if (push > pen) { pen = push; nrm = float3(sel(sgn, -sgn, insideSide), 0.0, 0.0); }
        } else if (inHull && !inProf && ax < halfW && distAt(k, loc.y, loc.z) >= R) {
            const float3 po = pushOut(k, loc.y, loc.z);
            const float d = po.x;
            if (d > 0.0 && d < 0.5) {
                loc = float3(loc.x, loc.y + po.y * (d + R), loc.z + po.z * (d + R));
                if (d + R > pen) { pen = d + R; nrm = float3(0.0, po.y, po.z); }
            }
        }
        if (pen <= 0.0) { continue; }
        const float3 wNow = mul4(k.mk, float4(loc, 1.0)).xyz;
        const float3 wPrev = mul4(k.mp, float4(loc, 1.0)).xyz;
        const float3 nn = normalize(mul4(k.mk, float4(nrm, 0.0)).xyz);
        rub(x, p, wNow, wPrev, nn, pen);
    }
    if (!shield) {
        for (uint b2 = 0u; b2 < nBed; b2++) {
            const Rec k = rec(bedOff + (sub * nBed + b2) * REC);
            const float3 e = x - k.ce.xyz;
            if (dot(e, e) > k.ce.w * k.ce.w) { continue; }
            float3 loc = mul4(k.inv, float4(x, 1.0)).xyz;
            const float halfW = k.a.x; const float zTail = k.a.y; const float zFront = k.a.w;
            const float bottomY = k.b.z; const float wallTop = k.b.w; const float frontTop = k.c.x; const float wall = k.c.y;
            const float ax = abs(loc.x);
            const float outW = halfW + wall;
            if (ax > outW + R || loc.z < zTail - R || loc.z > zFront + wall + R || loc.y < bottomY - UNDER_FLOOR) { continue; }
            float3 nrm = float3(0.0, 0.0, 0.0);
            float pen = 0.0;
            float sgn = fsign(loc.x);
            if (sgn == 0.0) { sgn = 1.0; }
            if (ax < halfW && loc.z > zTail && loc.z < zFront) {
                shield = true;
                const float surf = floorAt(k, loc.z) + heapAt(k, loc.x, loc.z) + R;
                if (loc.y < surf) { pen = surf - loc.y; loc.y = surf; nrm = float3(0.0, 1.0, 0.0); }
                if (loc.y < wallTop && ax > halfW - R) {
                    const float d = ax - (halfW - R);
                    loc.x = sgn * (halfW - R);
                    if (d > pen) { pen = d; nrm = float3(-sgn, 0.0, 0.0); }
                }
                if (loc.y < frontTop && loc.z > zFront - R) {
                    const float d = loc.z - (zFront - R);
                    loc.z = zFront - R;
                    if (d > pen) { pen = d; nrm = float3(0.0, 0.0, -1.0); }
                }
            } else if (loc.y < wallTop && loc.y > bottomY - R && loc.z > zTail - R) {
                if (ax >= halfW && ax < outW + R) {
                    pen = outW + R - ax; loc.x = sgn * (outW + R); nrm = float3(sgn, 0.0, 0.0);
                } else if (loc.z >= zFront && loc.y < frontTop) {
                    pen = zFront + wall + R - loc.z; loc.z = zFront + wall + R; nrm = float3(0.0, 0.0, 1.0);
                }
            }
            if (pen <= 0.0) { continue; }
            const float3 wNow = mul4(k.mk, float4(loc, 1.0)).xyz;
            const float3 wPrev = mul4(k.mp, float4(loc, 1.0)).xyz;
            const float3 nn = normalize(mul4(k.mk, float4(nrm, 0.0)).xyz);
            rub(x, p, wNow, wPrev, nn, pen);
        }
    }
    if (!shield) {
        const float hgt = heightAt(x.x, x.z);
        if (x.y - R < hgt) {
            const float e = tCell;
            float3 nv = float3(heightAt(x.x - e, x.z) - heightAt(x.x + e, x.z), 2.0 * e, heightAt(x.x, x.z - e) - heightAt(x.x, x.z + e));
            nv = normalize(nv);
            const float pen = (hgt + R - x.y) * nv.y;
            x = x + nv * pen;
            float3 r = x - p;
            const float rn = dot(r, nv);
            if (rn > 0.0) { p = p + nv * rn; }
            r = r - rn * nv;
            const float rt = length(r);
            if (rt > 1e-9) {
                const float kk = sel(min(1.0, muK * pen / rt), 1.0, rt < muG * pen);
                x = x - r * kk;
            }
        }
    }
    S[i] = float4(x, x4.w);
    S[MAX + i] = float4(p, S[MAX + i].w);
}

[RootSignature(RS)] [numthreads(64, 1, 1)] void finish(uint3 g : SV_DispatchThreadID) {
    const uint i = g.x;
    if (i >= n) { return; }
    const float4 x = S[i];
    const float4 p = S[MAX + i];
    float3 v = (x.xyz - p.xyz) / h;
    const float cap = min(sel(vMax, vFresh + 2.0, x.w < 0.2), p.w + dvMax);
    const float sp = length(v);
    if (sp > cap) { v = v * (cap / sp); }
    S[2u * MAX + i] = float4(v, 0.0);
    S[i] = float4(x.xyz, x.w + h);
}
