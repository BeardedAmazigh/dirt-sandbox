// Ground slumping on the GPU: the flux (Jacobi) scheme of src/terrain/slump_flux.cpp, with the
// browser's rules (src/terrain.ts: start and stop angles for loose soil and mud, wall failure of
// compact soil, the 2 mm threshold). GPU-driven: each iteration the GPU itself lists the active
// 32-cell blocks and dispatches over them indirectly, so the CPU never waits for the GPU and an
// iteration with nothing to do dispatches nothing.
//
// Per iteration:
//   build_list  every block: active if it or a neighbour changed last iteration -> list, slot
//   write_args  the indirect dispatch for the list
//   sends       active vertices: how much loose / compact soil they may send (scale factors)
//   gather      active vertices: their own sends and their neighbours' sends to them (into scratch;
//               the ground is only read, so every vertex sees the same frozen heights)
//   commit      active vertices: the gathered change applied to the ground
// Sends are recomputed in `gather` from the same frozen heights with `precise` arithmetic, so the
// amount a vertex sends and the amount its neighbour receives are the same float: volume is kept.
// Single precision (doubles are optional in Direct3D 12): checked against the CPU version by the
// heap measures (tests/gpu_tests.cpp), not bit for bit.

#define RS "RootConstants(num32BitConstants=8, b0), SRV(t0), SRV(t1), " \
           "UAV(u0), UAV(u1), UAV(u2), UAV(u3), UAV(u4), UAV(u5), UAV(u6), UAV(u7), UAV(u8), UAV(u9), UAV(u10)"

cbuffer Constants : register(b0) {
    uint n;            // cells per side
    uint v;            // vertices per side
    uint bs;           // blocks per side
    uint capacity;     // slots (active blocks per iteration)
    float loose_rate;
    float compact_rate;
    uint any_water;
    uint pad;
};
StructuredBuffer<float> rock : register(t0);
ByteAddressBuffer submerged : register(t1);       // one byte per vertex
RWStructuredBuffer<float> soil : register(u0);
RWStructuredBuffer<float> loose : register(u1);
RWStructuredBuffer<uint> disturbed : register(u2);  // 0..255 per vertex
RWStructuredBuffer<float> fresh : register(u3);
RWStructuredBuffer<uint> changed_prev : register(u4);  // per block: changed last iteration
RWStructuredBuffer<uint> changed_next : register(u5);  // per block: changed this iteration
RWStructuredBuffer<int> block_slot : register(u6);     // per block: its slot, or -1
RWStructuredBuffer<uint> list : register(u7);          // [0] count, then the active blocks
RWStructuredBuffer<float2> scale : register(u8);       // per slot, per vertex: loose and compact scale
RWStructuredBuffer<uint> args : register(u9);          // indirect dispatch: x, y, z
RWStructuredBuffer<float4> delta : register(u10);      // per slot, per vertex: loose out, compact out, in

static const uint BLOCK = 32;
static const uint SIDE = 33;  // a slot's vertices per side (the last block owns vertex n)
static const float CELL = 0.25;
static const float THRESHOLD = 0.002;
static const float TAN_LOOSE = 0.78128562650671729, TAN_LOOSE_STOP = 0.67450851684242674;
static const float TAN_COMPACT = 3.0776835371752527;
static const float TAN_MUD = 0.24932800284318068, TAN_MUD_STOP = 0.19438030913771848;
static const int NX[8] = {1, -1, 0, 0, 1, 1, -1, -1};
static const int NZ[8] = {0, 0, 1, -1, 1, -1, 1, -1};
static const int BACK[8] = {1, 0, 3, 2, 7, 6, 5, 4};  // the opposite direction
static const float ND[8] = {1, 1, 1, 1, 1.41421356237309505, 1.41421356237309505, 1.41421356237309505, 1.41421356237309505};

uint owner(uint x, uint z) { return min(bs - 1, z / BLOCK) * bs + min(bs - 1, x / BLOCK); }
precise float height(uint i) { return rock[i] + soil[i] + loose[i]; }
bool wet(uint i) { return any_water != 0 && ((submerged.Load(i & ~3u) >> ((i & 3u) * 8)) & 0xFF) != 0; }

// What vertex i (height hi, loose li, soil si) wants to send to its neighbour in direction d:
// x = loose soil, y = compact soil (wall failure). The browser's rules, pair by pair.
precise float2 want(uint i, uint ix, uint iz, int d, precise float hi, float li, float si, bool mud) {
    const uint j = (iz + NZ[d]) * v + (ix + NX[d]);
    precise const float dist = ND[d] * CELL;
    precise const float diff = hi - height(j);
    if (diff <= 0) return float2(0, 0);
    if (li > 0 && diff - TAN_MUD * dist > THRESHOLD) {
        if (diff - (mud ? TAN_MUD : TAN_LOOSE) * dist > THRESHOLD)
            return float2((diff - (mud ? TAN_MUD_STOP : TAN_LOOSE_STOP) * dist) * loose_rate, 0);
    }
    precise const float excess = diff - TAN_COMPACT * dist;
    if (excess > THRESHOLD && si > 0) return float2(0, excess * compact_rate);
    return float2(0, 0);
}

// ---------------------------------------------------------------------------------------------------

[RootSignature(RS)]
[numthreads(64, 1, 1)]
void build_list(uint3 id : SV_DispatchThreadID) {
    const uint b = id.x;
    if (b >= bs * bs) return;
    const int bx = int(b % bs), bz = int(b / bs);
    bool active = false;
    for (int dz = -1; dz <= 1; ++dz)
        for (int dx = -1; dx <= 1; ++dx) {
            const int x = bx + dx, z = bz + dz;
            if (x >= 0 && z >= 0 && x < int(bs) && z < int(bs) && changed_prev[z * bs + x] != 0) active = true;
        }
    int slot = -1;
    if (active) {
        uint k;
        InterlockedAdd(list[0], 1, k);
        if (k < capacity) {
            list[1 + k] = b;
            slot = int(k);
        }
    }
    block_slot[b] = slot;
    // A block that could not get a slot flags itself, to be taken next iteration (with its
    // neighbours, which costs a little extra work but never loses a change).
    changed_next[b] = (active && slot < 0) ? 1 : 0;
}

[RootSignature(RS)]
[numthreads(1, 1, 1)]
void write_args(uint3 id : SV_DispatchThreadID) {
    args[0] = 16;                          // 16 groups of 8 x 8 threads cover a 32 x 32 block
    args[1] = min(list[0], capacity);      // one row of groups per active block
    args[2] = 1;
    list[0] = 0;                           // ready for the next build_list
}

// The vertex of this thread: block from the group's row, 8 x 8 tile from its column.
void locate(uint3 gid, uint3 gtid, out uint b, out uint x, out uint z, out uint slot) {
    slot = gid.y;
    b = list[1 + slot];
    x = (b % bs) * BLOCK + (gid.x % 4) * 8 + gtid.x;
    z = (b / bs) * BLOCK + (gid.x / 4) * 8 + gtid.y;
}

[RootSignature(RS)]
[numthreads(8, 8, 1)]
void sends(uint3 gid : SV_GroupID, uint3 gtid : SV_GroupThreadID) {
    uint b, x, z, slot;
    locate(gid, gtid, b, x, z, slot);
    if (x < 1 || z < 1 || x > n - 1 || z > n - 1) return;  // the map's edge never sends
    const uint i = z * v + x;
    precise const float hi = height(i);
    const float li = loose[i], si = soil[i];
    const bool mud = wet(i);
    precise float tl = 0, tc = 0;
    [unroll] for (int d = 0; d < 8; ++d) {
        const float2 w = want(i, x, z, d, hi, li, si, mud);
        tl += w.x;
        tc += w.y;
    }
    const float sl = tl > li ? (li > 0 ? li / tl : 0) : 1;
    const float sc = tc > si ? (si > 0 ? si / tc : 0) : 1;
    scale[slot * SIDE * SIDE + (z - (b / bs) * BLOCK) * SIDE + (x - (b % bs) * BLOCK)] = float2(sl, sc);
}

// What vertex (x, z) sends in direction d this iteration: its want scaled, 0 if it was not active.
precise float2 sent(uint x, uint z, int d) {
    if (x < 1 || z < 1 || x > n - 1 || z > n - 1) return float2(0, 0);
    const uint ob = owner(x, z);
    const int s = block_slot[ob];
    if (s < 0) return float2(0, 0);
    const float2 k = scale[uint(s) * SIDE * SIDE + (z - (ob / bs) * BLOCK) * SIDE + (x - (ob % bs) * BLOCK)];
    const uint i = z * v + x;
    const float2 w = want(i, x, z, d, height(i), loose[i], soil[i], wet(i));
    return float2(w.x * k.x, w.y * k.y);
}

uint local(uint b, uint x, uint z) { return (z - (b / bs) * BLOCK) * SIDE + (x - (b % bs) * BLOCK); }

void gather_vertex(uint b, uint slot, uint x, uint z) {
    precise float out_l = 0, out_c = 0, in_sum = 0;
    [unroll] for (int d = 0; d < 8; ++d) {
        const float2 o = sent(x, z, d);
        out_l += o.x;
        out_c += o.y;
        const float2 r = sent(x + NX[d], z + NZ[d], BACK[d]);
        in_sum += r.x + r.y;
    }
    delta[slot * SIDE * SIDE + local(b, x, z)] = float4(out_l, out_c, in_sum, 0);
}

void commit_vertex(uint b, uint slot, uint x, uint z) {
    const float4 c = delta[slot * SIDE * SIDE + local(b, x, z)];
    if (c.x == 0 && c.y == 0 && c.z == 0) return;
    const uint i = z * v + x;
    loose[i] = max(0.0, loose[i] - c.x + c.z);
    if (c.y > 0) {
        soil[i] = max(0.0, soil[i] - c.y);
        fresh[i] = 1;
        disturbed[i] = 255;
    }
    if (c.z > 0) disturbed[i] = 255;
    changed_next[b] = 1;
}

// The last block in a row (column) also owns vertex n: its threads at n - 1 take it too.
#define EACH_OWNED(F)                                                                   \
    uint b, x, z, slot;                                                                 \
    locate(gid, gtid, b, x, z, slot);                                                   \
    const bool ex = (b % bs) == bs - 1 && x == n - 1, ez = (b / bs) == bs - 1 && z == n - 1; \
    F(b, slot, x, z);                                                                   \
    if (ex) F(b, slot, n, z);                                                           \
    if (ez) F(b, slot, x, n);                                                           \
    if (ex && ez) F(b, slot, n, n);

[RootSignature(RS)]
[numthreads(8, 8, 1)]
void gather(uint3 gid : SV_GroupID, uint3 gtid : SV_GroupThreadID) { EACH_OWNED(gather_vertex) }

[RootSignature(RS)]
[numthreads(8, 8, 1)]
void commit(uint3 gid : SV_GroupID, uint3 gtid : SV_GroupThreadID) { EACH_OWNED(commit_vertex) }
