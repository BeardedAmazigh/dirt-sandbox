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

/// A graphics pipeline: up to 4 targets, optional depth, alpha blending on target 0 only.
struct GraphicsDesc {
    Bytecode vs{}, ps{};
    ID3D12RootSignature* root = nullptr;  // shared; read from the vertex shader when null
    uint32_t targets = 1;
    DXGI_FORMAT formats[4] = {};
    DXGI_FORMAT depth_format = DXGI_FORMAT_UNKNOWN;
    bool depth_test = false, depth_write = false;
    D3D12_COMPARISON_FUNC depth_func = D3D12_COMPARISON_FUNC_GREATER;  // reversed depth
    D3D12_CULL_MODE cull = D3D12_CULL_MODE_NONE;
    bool front_ccw = false;  // counter-clockwise on screen is the front (three.js's winding); also SV_IsFrontFace
    bool alpha_blend = false;
    uint8_t write_mask[4] = {0xf, 0xf, 0xf, 0xf};  // per target (D3D12_COLOR_WRITE_ENABLE bits)
    int depth_bias = 0;       // towards the eye is positive with reversed depth
    float slope_bias = 0;
};
Result<Pipeline> graphics_pipeline(ID3D12Device* d, const GraphicsDesc& g, const wchar_t* name);

/// The compiled shaders of this build.
namespace shaders {
Bytecode diagnostic_cs();
Bytecode diagnostic_grains_cs();
Bytecode scene_sky_vs();
Bytecode scene_sky_ps();
Bytecode scene_ground_vs();
Bytecode scene_ground_ps();
Bytecode scene_water_vs();
Bytecode scene_water_ps();
Bytecode scene_grains_vs();
Bytecode scene_grains_ps();
Bytecode scene_trees_vs();
Bytecode scene_trees_ps();
Bytecode scene_rocks_vs();
Bytecode scene_rocks_ps();
Bytecode scene_machines_vs();
Bytecode scene_machines_ps();
Bytecode scene_prints_vs();
Bytecode scene_prints_ps();
Bytecode scene_far_vs();
Bytecode scene_fall_ps();
Bytecode composite_cs();
Bytecode post_ao_cs();
Bytecode post_glow_cs();
Bytecode post_fxaa_cs();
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
