// Copies the diagnostic texture to the back buffer with one full-screen triangle.
#include "common.hlsli"

#define RS "DescriptorTable(SRV(t0), visibility=SHADER_VISIBILITY_PIXEL)"
Texture2D<float4> source : register(t0);

struct VsOut { float4 pos : SV_Position; };

[RootSignature(RS)]
VsOut vs_main(uint id : SV_VertexID) {
    float2 uv = float2((id << 1) & 2, id & 2);
    VsOut o;
    o.pos = float4(uv * float2(2, -2) + float2(-1, 1), 0, 1);
    return o;
}

[RootSignature(RS)]
float4 ps_main(VsOut i) : SV_Target {
    return source.Load(int3(i.pos.xy, 0));
}
