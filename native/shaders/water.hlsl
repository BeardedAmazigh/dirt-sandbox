// Free water: the browser's GPU water (src/gpu/waterGpu.ts, "virtual pipes" shallow water on the
// 0.25 m grid) as compute passes. Pass for pass the same:
//   init     the CPU water's hand-over (0.5 m cells) spread over the fine cells, as the browser's constructor
//   bed      fine-cell beds from the ground heights (rock + soil + loose at the four corners), over the
//            rectangle that changed: read straight from the ground's own GPU buffers, no CPU copy
//   flux     outflow through each side (+x, -x, +z, -z), with machines dragging the water
//   depth    new depth from the flows; river inflow, outflow level, soaking, wetness
//   summary  the CPU's 0.5 m view: mean depth, depth-weighted flow, biggest fall
//   wet      wet ground for the terrain's shader (bytes, coarse)
// Compiled with IEEE strictness (-Gis) so that it follows the CPU mirror (src/water/water_mirror.cpp).

#define RS "RootConstants(num32BitConstants=8, b0), " \
           "SRV(t0), SRV(t1), SRV(t2), SRV(t3), SRV(t4), SRV(t5), SRV(t6), SRV(t7), SRV(t8), " \
           "UAV(u0), UAV(u1), UAV(u2), UAV(u3), UAV(u4), UAV(u5)"

cbuffer Constants : register(b0) {
    uint n_push;     // flux: machine pushes this step
    uint a0, b0;     // bed: first fine cell of the rectangle
    uint a1, b1;     // bed: last
    uint verts;      // bed: ground vertices per side
    uint pad0, pad1;
};

struct Push { float a, b, vx, vz, strength, p0, p1, p2; };

StructuredBuffer<float2> state_in : register(t0);   // wet (0..1), depth (m)
StructuredBuffer<float4> flux_in : register(t1);    // outflow +x, -x, +z, -z (m3/s)
StructuredBuffer<float> bed : register(t2);         // bed height (m)
StructuredBuffer<float3> statics : register(t3);    // river level, outflow level, roughness g n^2
StructuredBuffer<Push> pushes : register(t4);
StructuredBuffer<float> rock : register(t5);        // the ground, per vertex
StructuredBuffer<float> soil : register(t6);
StructuredBuffer<float> loose : register(t7);
RWStructuredBuffer<float4> flux_out : register(u0);
RWStructuredBuffer<float2> state_out : register(u1);
RWStructuredBuffer<float4> summary : register(u2);
RWStructuredBuffer<uint> wet_map : register(u3);    // 4 coarse cells per uint, a byte each
RWStructuredBuffer<float> bed_out : register(u4);
RWStructuredBuffer<float3> statics_out : register(u5);
// The CPU water's hand-over, per coarse cell (water::Coarse, interleaved).
struct CoarseCell { float bed, depth, river, out_level, rough, fxp, fxn, fzp, fzn; };
StructuredBuffer<CoarseCell> coarse : register(t8);

static const int FS = 2048, CS = 1024;
static const float CELL = 0.25, AREA = 0.0625;
static const float DT = 0.016666666666666666;
static const float PIPE = 0.040874999999999995;
static const float NONE = -1e9, MIN_DEPTH = 0.004, SOAK = 0.0004, FILM = 0.015;
static const float DRY = 0.031372549019607843;  // 8 / 255

uint at(int2 c) { return uint(c.y) * FS + uint(c.x); }
float dep(int2 c) { return state_in[at(c)].y; }
float lvl(int2 c) { return bed[at(c)] + dep(c); }

[RootSignature(RS)]
[numthreads(8, 8, 1)]
void bed_main(uint3 id : SV_DispatchThreadID) {
    const uint a = a0 + id.x, b = b0 + id.y;
    if (a > a1 || b > b1) return;
    const uint i = b * verts + a;
    const float h00 = rock[i] + soil[i] + loose[i], h10 = rock[i + 1] + soil[i + 1] + loose[i + 1];
    const float h01 = rock[i + verts] + soil[i + verts] + loose[i + verts];
    const float h11 = rock[i + verts + 1] + soil[i + verts + 1] + loose[i + verts + 1];
    bed_out[b * FS + a] = (h00 + h10 + h01 + h11) * 0.25;
}

// Needs the beds (bed pass over the whole map first).
[RootSignature(RS)]
[numthreads(8, 8, 1)]
void init_main(uint3 id : SV_DispatchThreadID) {
    const int2 c = int2(id.xy);
    const uint i = at(c);
    const CoarseCell k = coarse[(id.y >> 1) * CS + (id.x >> 1)];
    statics_out[i] = float3(k.river, k.out_level, k.rough);
    const float level = k.depth > 0.0 ? k.bed + k.depth : NONE;
    const float d = level > NONE ? max(0.0, level - bed[i]) : 0.0;
    state_out[i] = float2(d > MIN_DEPTH ? 1.0 : 0.0, d);
    flux_out[i] = d > 0.0 ? float4(k.fxp, k.fxn, k.fzp, k.fzn) / 2.0 : float4(0.0, 0.0, 0.0, 0.0);
}

// The flux pass for one cell, from its own previous flows `f`.
void flux_cell(int2 c, uint i, float4 f) {
    const float d = state_in[i].y;
    // Machines dragging the water: the net flow out of their cell eased towards 45% of their velocity.
    for (uint k = 0; k < n_push; ++k) {
        const Push p = pushes[k];
        if (any(int2(p.a, p.b) != c)) continue;
        const float q = d * CELL * 0.45, e = p.strength;
        const float nx = f.x - f.y + (q * p.vx - (f.x - f.y)) * e;
        const float nz = f.z - f.w + (q * p.vz - (f.z - f.w)) * e;
        f = float4(max(0.0, nx), max(0.0, -nx), max(0.0, nz), max(0.0, -nz));
    }
    if (d <= 0.0 || c.x == 0 || c.y == 0 || c.x == FS - 1 || c.y == FS - 1) { flux_out[i] = 0; return; }
    const float h = bed[i] + d;
    const float dd = max(d, 0.02);
    const float sp = (f.x + f.y + f.z + f.w) / (CELL * dd);
    const float rough = statics[i].z;
    const float damp = 1.0 / (1.0 + DT * (0.004 + 0.06 * max(0.0, 1.0 - sp * 5.0) + rough * sp / pow(dd, 4.0 / 3.0) +
                                          0.0015 / (d * d + 2e-4)));
    float4 o = max(0.0, f * damp + PIPE * (h - float4(lvl(c + int2(1, 0)), lvl(c - int2(1, 0)), lvl(c + int2(0, 1)), lvl(c - int2(0, 1)))));
    const float sum = o.x + o.y + o.z + o.w;
    if (sum > 0.0) o *= min(1.0, (d * AREA) / (sum * DT));
    flux_out[i] = o;
}

// Two flux buffers (the browser's ping-pong): previous flows from flux_in, new ones to flux_out.
[RootSignature(RS)]
[numthreads(8, 8, 1)]
void flux_main(uint3 id : SV_DispatchThreadID) {
    const int2 c = int2(id.xy);
    flux_cell(c, at(c), flux_in[at(c)]);
}

// One flux buffer (Phase 5): a cell reads its own previous flows from the buffer it writes. No other
// cell reads them in this pass (neighbours read depths only), so the result is the same, bit for bit.
[RootSignature(RS)]
[numthreads(8, 8, 1)]
void flux_inplace_main(uint3 id : SV_DispatchThreadID) {
    const int2 c = int2(id.xy);
    flux_cell(c, at(c), flux_out[at(c)]);
}

// The depth pass for one cell, from its own previous state `st` and the flows just written (flux_in =
// this step's new flux).
void depth_cell(int2 c, uint i, float2 st) {
    const float d = st.y;
    const float4 f = flux_in[i];
    const float outf = f.x + f.y + f.z + f.w;
    float inn = 0.0;
    if (c.x > 0) inn += flux_in[i - 1].x;
    if (c.x < FS - 1) inn += flux_in[i + 1].y;
    if (c.y > 0) inn += flux_in[i - FS].z;
    if (c.y < FS - 1) inn += flux_in[i + FS].w;
    float nd = d;
    const float3 s = statics[i];
    const float b = bed[i];
    if (d > 0.0 || inn > 0.0) {
        nd = d + DT * (inn - outf) / AREA;
        if (c.x == 0 || c.y == 0 || c.x == FS - 1 || c.y == FS - 1) nd = 0.0;
        else if (s.y > NONE) nd = min(nd, max(0.0, s.y - b));
        else if (nd < FILM) nd = max(0.0, nd - SOAK * DT);
        if (nd < 1e-6) nd = 0.0;
    }
    // The river's inflow holds its level.
    if (s.x > NONE) nd = max(0.0, s.x - b);
    const float wet = nd > MIN_DEPTH ? 1.0 : max(0.0, st.x - DRY * DT);
    state_out[i] = float2(wet, nd);
}

// Two state buffers: previous state from state_in, new state to state_out.
[RootSignature(RS)]
[numthreads(8, 8, 1)]
void depth_main(uint3 id : SV_DispatchThreadID) {
    const int2 c = int2(id.xy);
    depth_cell(c, at(c), state_in[at(c)]);
}

// One state buffer: a cell reads its own previous state from the buffer it writes. Neighbours read
// flows only in this pass, so the result is the same, bit for bit.
[RootSignature(RS)]
[numthreads(8, 8, 1)]
void depth_inplace_main(uint3 id : SV_DispatchThreadID) {
    const int2 c = int2(id.xy);
    depth_cell(c, at(c), state_out[at(c)]);
}

// Flow velocity at a fine cell (m/s), from the pipes on its four sides.
float2 vel(int2 c) {
    const uint i = at(c);
    const float d = max(dep(c), 0.02) * CELL;
    const float4 f = flux_in[i];
    const float inL = c.x > 0 ? flux_in[i - 1].x - f.y : 0.0;
    const float inR = c.x < FS - 1 ? f.x - flux_in[i + 1].y : 0.0;
    const float inD = c.y > 0 ? flux_in[i - FS].z - f.w : 0.0;
    const float inU = c.y < FS - 1 ? f.z - flux_in[i + FS].w : 0.0;
    return float2(inL + inR, inD + inU) * 0.5 / d;
}

// Water tumbling into this cell from a higher one, or pouring over its lip into a lower one.
float fall(int2 c) {
    const uint i = at(c);
    const float hs = lvl(c);
    float fl = 0.0;
    const float4 f = flux_in[i];
    if (c.x > 0) fl = max(fl, (bed[i - 1] - hs) * flux_in[i - 1].x);
    if (c.x < FS - 1) fl = max(fl, (bed[i + 1] - hs) * flux_in[i + 1].y);
    if (c.y > 0) fl = max(fl, (bed[i - FS] - hs) * flux_in[i - FS].z);
    if (c.y < FS - 1) fl = max(fl, (bed[i + FS] - hs) * flux_in[i + FS].w);
    float lip = 0.0;
    if (c.x < FS - 1) lip = max(lip, (hs - lvl(c + int2(1, 0)) - 0.2) * f.x);
    if (c.x > 0) lip = max(lip, (hs - lvl(c - int2(1, 0)) - 0.2) * f.y);
    if (c.y < FS - 1) lip = max(lip, (hs - lvl(c + int2(0, 1)) - 0.2) * f.z);
    if (c.y > 0) lip = max(lip, (hs - lvl(c - int2(0, 1)) - 0.2) * f.w);
    return max(fl, lip * 0.6) * 2.0;  // in the units of the CPU grid's cells
}

[RootSignature(RS)]
[numthreads(8, 8, 1)]
void summary_main(uint3 id : SV_DispatchThreadID) {
    const int2 C = int2(id.xy) * 2;
    float ds = 0.0, fl = 0.0, w = 0.0;
    float2 v = 0.0;
    for (int k = 0; k < 4; ++k) {
        const int2 c = C + int2(k & 1, k >> 1);
        const float d = dep(c);
        ds += d;
        if (d > MIN_DEPTH) { v += vel(c) * d; w += d; fl = max(fl, fall(c)); }
    }
    summary[id.y * CS + id.x] = float4(ds * 0.25, w > 0.0 ? v / w : float2(0.0, 0.0), fl);
}

[RootSignature(RS)]
[numthreads(64, 1, 1)]
void wet_main(uint3 id : SV_DispatchThreadID) {
    const uint word = id.x;  // 4 coarse cells along a row
    if (word >= CS * CS / 4) return;
    const uint B = word / (CS / 4), A0 = (word % (CS / 4)) * 4;
    uint packed = 0;
    for (uint k = 0; k < 4; ++k) {
        const int2 C = int2(A0 + k, B) * 2;
        float w = 0.0;
        for (int j = 0; j < 4; ++j) w = max(w, state_in[at(C + int2(j & 1, j >> 1))].x);
        packed |= uint(saturate(w) * 255.0 + 0.5) << (k * 8);
    }
    wet_map[word] = packed;
}
