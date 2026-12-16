// Shared by every shader of the native engine. Root signatures are declared in HLSL beside the
// code that uses them, and Direct3D 12 reads them back from the compiled bytecode.
#ifndef DIRT_COMMON_HLSLI
#define DIRT_COMMON_HLSLI

// The swap chain and the diagnostic texture are R8G8B8A8_UNORM holding sRGB-encoded colour.
float4 encoded(float3 srgb) { return float4(saturate(srgb), 1); }

#endif
