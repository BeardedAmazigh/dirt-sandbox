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
/// A compute pipeline on an existing root signature (several shaders sharing one).
Result<Pipeline> compute_pipeline(ID3D12Device* d, ID3D12RootSignature* root, Bytecode cs, const wchar_t* name);
Result<Pipeline> fullscreen_pipeline(ID3D12Device* d, Bytecode vs, Bytecode ps, DXGI_FORMAT rtv, const wchar_t* name);

/// The compiled shaders of this build.
namespace shaders {
Bytecode diagnostic_cs();
Bytecode diagnostic_grains_cs();
Bytecode world_view_cs();
Bytecode world_view_grains_cs();
Bytecode blit_vs();
Bytecode blit_ps();
Bytecode fill_test_cs();
Bytecode slump_build_list_cs();
Bytecode slump_write_args_cs();
Bytecode slump_sends_cs();
Bytecode slump_gather_cs();
Bytecode slump_commit_cs();
Bytecode water_init_cs();
Bytecode water_bed_cs();
Bytecode water_flux_cs();
Bytecode water_depth_cs();
Bytecode water_flux_inplace_cs();
Bytecode water_depth_inplace_cs();
Bytecode water_build_cs();
Bytecode water_args_cs();
Bytecode water_flux_tiles_cs();
Bytecode water_depth_tiles_cs();
Bytecode water_summary_tiles_cs();
Bytecode water_summary_cs();
Bytecode water_wet_cs();
Bytecode grains_edits_cs();
Bytecode grains_clear_counts_cs();
Bytecode grains_predict_cs();
Bytecode grains_scan_cs();
Bytecode grains_scatter_cs();
Bytecode grains_contacts_cs();
Bytecode grains_boundary_cs();
Bytecode grains_finish_cs();
}  // namespace shaders

}  // namespace gpu
