// Pipelines built from the HLSL compiled at build time (shaders/*.hlsl -> DXIL headers). Each shader
// declares its root signature, which is read back from the bytecode.
#pragma once

#include "gpu/d3d12.hpp"

namespace gpu {

struct Pipeline {
    Com<ID3D12RootSignature> root;
    Com<ID3D12PipelineState> pso;
};

struct Bytecode {
    const void* data;
    size_t size;
};

Result<Pipeline> compute_pipeline(ID3D12Device* d, Bytecode cs, const wchar_t* name);
Result<Pipeline> fullscreen_pipeline(ID3D12Device* d, Bytecode vs, Bytecode ps, DXGI_FORMAT rtv, const wchar_t* name);

/// The compiled shaders of this build.
namespace shaders {
Bytecode diagnostic_cs();
Bytecode diagnostic_grains_cs();
Bytecode blit_vs();
Bytecode blit_ps();
Bytecode fill_test_cs();
}  // namespace shaders

}  // namespace gpu
