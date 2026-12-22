// GPU test: every thread writes a hash of its index; the test reads the buffer back and checks it.
#define RS "RootConstants(num32BitConstants=2, b0), UAV(u0)"
cbuffer Constants : register(b0) { uint count; uint seed; };
RWStructuredBuffer<uint> output : register(u0);

uint hash(uint x) {  // lowbias32 (Chris Wellons); the test computes the same on the CPU
    x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; x ^= x >> 16;
    return x;
}

[RootSignature(RS)]
[numthreads(256, 1, 1)]
void main(uint3 id : SV_DispatchThreadID) {
    if (id.x < count) output[id.x] = hash(id.x ^ seed);
}
