#include "gpu/pipelines.hpp"

// DXC output (see cmake/App.cmake): `const unsigned char g_<name>[] = {...};`
#include "g_blit_ps.h"
#include "g_blit_vs.h"
#include "g_diagnostic_cs.h"
#include "g_diagnostic_grains_cs.h"
#include "g_scene_sky_vs.h"
#include "g_scene_sky_ps.h"
#include "g_scene_ground_vs.h"
#include "g_scene_ground_ps.h"
#include "g_scene_water_vs.h"
#include "g_scene_water_ps.h"
#include "g_scene_grains_vs.h"
#include "g_scene_grains_ps.h"
#include "g_scene_trees_vs.h"
#include "g_scene_trees_ps.h"
#include "g_scene_rocks_vs.h"
#include "g_scene_rocks_ps.h"
#include "g_scene_machines_vs.h"
#include "g_scene_machines_ps.h"
#include "g_scene_prints_vs.h"
#include "g_scene_prints_ps.h"
#include "g_scene_far_vs.h"
#include "g_scene_fall_ps.h"
#include "g_composite_cs.h"
#include "g_post_ao_cs.h"
#include "g_post_glow_cs.h"
#include "g_post_fxaa_cs.h"
#include "g_fill_test_cs.h"
#include "g_slump_build_list_cs.h"
#include "g_slump_commit_cs.h"
#include "g_slump_gather_cs.h"
#include "g_slump_sends_cs.h"
#include "g_slump_write_args_cs.h"
#include "g_water_init_cs.h"
#include "g_water_bed_cs.h"
#include "g_water_flux_cs.h"
#include "g_water_depth_cs.h"
#include "g_water_flux_inplace_cs.h"
#include "g_water_depth_inplace_cs.h"
#include "g_water_build_cs.h"
#include "g_water_args_cs.h"
#include "g_water_flux_tiles_cs.h"
#include "g_water_depth_tiles_cs.h"
#include "g_water_summary_tiles_cs.h"
#include "g_water_summary_cs.h"
#include "g_water_wet_cs.h"
#include "g_grains_edits_cs.h"
#include "g_grains_clear_counts_cs.h"
#include "g_grains_predict_cs.h"
#include "g_grains_scan_cs.h"
#include "g_grains_scatter_cs.h"
#include "g_grains_contacts_cs.h"
#include "g_grains_boundary_cs.h"
#include "g_grains_finish_cs.h"

namespace gpu {

namespace shaders {
Bytecode diagnostic_cs() { return {g_diagnostic_cs, sizeof g_diagnostic_cs}; }
Bytecode diagnostic_grains_cs() { return {g_diagnostic_grains_cs, sizeof g_diagnostic_grains_cs}; }
Bytecode scene_sky_vs() { return {g_scene_sky_vs, sizeof g_scene_sky_vs}; }
Bytecode scene_sky_ps() { return {g_scene_sky_ps, sizeof g_scene_sky_ps}; }
Bytecode scene_ground_vs() { return {g_scene_ground_vs, sizeof g_scene_ground_vs}; }
Bytecode scene_ground_ps() { return {g_scene_ground_ps, sizeof g_scene_ground_ps}; }
Bytecode scene_water_vs() { return {g_scene_water_vs, sizeof g_scene_water_vs}; }
Bytecode scene_water_ps() { return {g_scene_water_ps, sizeof g_scene_water_ps}; }
Bytecode scene_grains_vs() { return {g_scene_grains_vs, sizeof g_scene_grains_vs}; }
Bytecode scene_grains_ps() { return {g_scene_grains_ps, sizeof g_scene_grains_ps}; }
Bytecode scene_trees_vs() { return {g_scene_trees_vs, sizeof g_scene_trees_vs}; }
Bytecode scene_trees_ps() { return {g_scene_trees_ps, sizeof g_scene_trees_ps}; }
Bytecode scene_rocks_vs() { return {g_scene_rocks_vs, sizeof g_scene_rocks_vs}; }
Bytecode scene_rocks_ps() { return {g_scene_rocks_ps, sizeof g_scene_rocks_ps}; }
Bytecode scene_machines_vs() { return {g_scene_machines_vs, sizeof g_scene_machines_vs}; }
Bytecode scene_machines_ps() { return {g_scene_machines_ps, sizeof g_scene_machines_ps}; }
Bytecode scene_prints_vs() { return {g_scene_prints_vs, sizeof g_scene_prints_vs}; }
Bytecode scene_prints_ps() { return {g_scene_prints_ps, sizeof g_scene_prints_ps}; }
Bytecode scene_far_vs() { return {g_scene_far_vs, sizeof g_scene_far_vs}; }
Bytecode scene_fall_ps() { return {g_scene_fall_ps, sizeof g_scene_fall_ps}; }
Bytecode composite_cs() { return {g_composite_cs, sizeof g_composite_cs}; }
Bytecode post_ao_cs() { return {g_post_ao_cs, sizeof g_post_ao_cs}; }
Bytecode post_glow_cs() { return {g_post_glow_cs, sizeof g_post_glow_cs}; }
Bytecode post_fxaa_cs() { return {g_post_fxaa_cs, sizeof g_post_fxaa_cs}; }
Bytecode blit_vs() { return {g_blit_vs, sizeof g_blit_vs}; }
Bytecode blit_ps() { return {g_blit_ps, sizeof g_blit_ps}; }
Bytecode fill_test_cs() { return {g_fill_test_cs, sizeof g_fill_test_cs}; }
Bytecode slump_build_list_cs() { return {g_slump_build_list_cs, sizeof g_slump_build_list_cs}; }
Bytecode slump_write_args_cs() { return {g_slump_write_args_cs, sizeof g_slump_write_args_cs}; }
Bytecode slump_sends_cs() { return {g_slump_sends_cs, sizeof g_slump_sends_cs}; }
Bytecode slump_gather_cs() { return {g_slump_gather_cs, sizeof g_slump_gather_cs}; }
Bytecode slump_commit_cs() { return {g_slump_commit_cs, sizeof g_slump_commit_cs}; }
Bytecode water_init_cs() { return {g_water_init_cs, sizeof g_water_init_cs}; }
Bytecode water_bed_cs() { return {g_water_bed_cs, sizeof g_water_bed_cs}; }
Bytecode water_flux_cs() { return {g_water_flux_cs, sizeof g_water_flux_cs}; }
Bytecode water_depth_cs() { return {g_water_depth_cs, sizeof g_water_depth_cs}; }
Bytecode water_flux_inplace_cs() { return {g_water_flux_inplace_cs, sizeof g_water_flux_inplace_cs}; }
Bytecode water_depth_inplace_cs() { return {g_water_depth_inplace_cs, sizeof g_water_depth_inplace_cs}; }
Bytecode water_build_cs() { return {g_water_build_cs, sizeof g_water_build_cs}; }
Bytecode water_args_cs() { return {g_water_args_cs, sizeof g_water_args_cs}; }
Bytecode water_flux_tiles_cs() { return {g_water_flux_tiles_cs, sizeof g_water_flux_tiles_cs}; }
Bytecode water_depth_tiles_cs() { return {g_water_depth_tiles_cs, sizeof g_water_depth_tiles_cs}; }
Bytecode water_summary_tiles_cs() { return {g_water_summary_tiles_cs, sizeof g_water_summary_tiles_cs}; }
Bytecode water_summary_cs() { return {g_water_summary_cs, sizeof g_water_summary_cs}; }
Bytecode water_wet_cs() { return {g_water_wet_cs, sizeof g_water_wet_cs}; }
Bytecode grains_edits_cs() { return {g_grains_edits_cs, sizeof g_grains_edits_cs}; }
Bytecode grains_clear_counts_cs() { return {g_grains_clear_counts_cs, sizeof g_grains_clear_counts_cs}; }
Bytecode grains_predict_cs() { return {g_grains_predict_cs, sizeof g_grains_predict_cs}; }
Bytecode grains_scan_cs() { return {g_grains_scan_cs, sizeof g_grains_scan_cs}; }
Bytecode grains_scatter_cs() { return {g_grains_scatter_cs, sizeof g_grains_scatter_cs}; }
Bytecode grains_contacts_cs() { return {g_grains_contacts_cs, sizeof g_grains_contacts_cs}; }
Bytecode grains_boundary_cs() { return {g_grains_boundary_cs, sizeof g_grains_boundary_cs}; }
Bytecode grains_finish_cs() { return {g_grains_finish_cs, sizeof g_grains_finish_cs}; }
}  // namespace shaders

static Result<Com<ID3D12RootSignature>> root_from(ID3D12Device* d, Bytecode b) {
    Com<ID3D12RootSignature> r;
    if (auto c = check(d->CreateRootSignature(0, b.data, b.size, IID_PPV_ARGS(&r)), "CreateRootSignature"); !c)
        return std::unexpected(c.error());
    return r;
}

Result<Pipeline> compute_pipeline(ID3D12Device* d, Bytecode cs, const wchar_t* name) {
    Pipeline p;
    auto root = root_from(d, cs);
    if (!root) return std::unexpected(root.error());
    p.root = std::move(*root);
    D3D12_COMPUTE_PIPELINE_STATE_DESC pd{};
    pd.pRootSignature = p.root.Get();
    pd.CS = {cs.data, cs.size};
    if (auto c = check(d->CreateComputePipelineState(&pd, IID_PPV_ARGS(&p.pso)), "CreateComputePipelineState"); !c)
        return std::unexpected(c.error());
    p.pso->SetName(name);
    return p;
}

Result<Pipeline> compute_pipeline(ID3D12Device* d, ID3D12RootSignature* root, Bytecode cs, const wchar_t* name) {
    Pipeline p;
    p.root = root;
    D3D12_COMPUTE_PIPELINE_STATE_DESC pd{};
    pd.pRootSignature = root;
    pd.CS = {cs.data, cs.size};
    if (auto c = check(d->CreateComputePipelineState(&pd, IID_PPV_ARGS(&p.pso)), "CreateComputePipelineState"); !c)
        return std::unexpected(c.error());
    p.pso->SetName(name);
    return p;
}

Result<Pipeline> fullscreen_pipeline(ID3D12Device* d, Bytecode vs, Bytecode ps, DXGI_FORMAT rtv, const wchar_t* name) {
    Pipeline p;
    auto root = root_from(d, vs);
    if (!root) return std::unexpected(root.error());
    p.root = std::move(*root);
    D3D12_GRAPHICS_PIPELINE_STATE_DESC pd{};
    pd.pRootSignature = p.root.Get();
    pd.VS = {vs.data, vs.size};
    pd.PS = {ps.data, ps.size};
    pd.BlendState.RenderTarget[0].RenderTargetWriteMask = D3D12_COLOR_WRITE_ENABLE_ALL;
    pd.SampleMask = UINT_MAX;
    pd.RasterizerState.FillMode = D3D12_FILL_MODE_SOLID;
    pd.RasterizerState.CullMode = D3D12_CULL_MODE_NONE;
    pd.RasterizerState.DepthClipEnable = TRUE;
    pd.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
    pd.NumRenderTargets = 1;
    pd.RTVFormats[0] = rtv;
    pd.SampleDesc.Count = 1;
    if (auto c = check(d->CreateGraphicsPipelineState(&pd, IID_PPV_ARGS(&p.pso)), "CreateGraphicsPipelineState"); !c)
        return std::unexpected(c.error());
    p.pso->SetName(name);
    return p;
}

Result<Pipeline> graphics_pipeline(ID3D12Device* d, const GraphicsDesc& g, const wchar_t* name) {
    Pipeline p;
    if (g.root) {
        p.root = g.root;
    } else {
        auto root = root_from(d, g.vs);
        if (!root) return std::unexpected(root.error());
        p.root = std::move(*root);
    }
    D3D12_GRAPHICS_PIPELINE_STATE_DESC pd{};
    pd.pRootSignature = p.root.Get();
    pd.VS = {g.vs.data, g.vs.size};
    pd.PS = {g.ps.data, g.ps.size};
    pd.BlendState.IndependentBlendEnable = TRUE;
    for (uint32_t i = 0; i < g.targets; ++i) {
        auto& rt = pd.BlendState.RenderTarget[i];
        rt.RenderTargetWriteMask = g.write_mask[i];
        rt.LogicOp = D3D12_LOGIC_OP_NOOP;
        if (i == 0 && g.alpha_blend) {
            rt.BlendEnable = TRUE;
            rt.SrcBlend = D3D12_BLEND_SRC_ALPHA;
            rt.DestBlend = D3D12_BLEND_INV_SRC_ALPHA;
            rt.BlendOp = D3D12_BLEND_OP_ADD;
            rt.SrcBlendAlpha = D3D12_BLEND_ONE;
            rt.DestBlendAlpha = D3D12_BLEND_ZERO;
            rt.BlendOpAlpha = D3D12_BLEND_OP_ADD;
        }
        pd.RTVFormats[i] = g.formats[i];
    }
    pd.NumRenderTargets = g.targets;
    pd.SampleMask = UINT_MAX;
    pd.RasterizerState.FillMode = D3D12_FILL_MODE_SOLID;
    pd.RasterizerState.CullMode = g.cull;
    pd.RasterizerState.FrontCounterClockwise = g.front_ccw ? TRUE : FALSE;
    pd.RasterizerState.DepthClipEnable = TRUE;
    pd.RasterizerState.DepthBias = g.depth_bias;
    pd.RasterizerState.SlopeScaledDepthBias = g.slope_bias;
    pd.DSVFormat = g.depth_format;
    pd.DepthStencilState.DepthEnable = g.depth_test ? TRUE : FALSE;
    pd.DepthStencilState.DepthWriteMask = g.depth_write ? D3D12_DEPTH_WRITE_MASK_ALL : D3D12_DEPTH_WRITE_MASK_ZERO;
    pd.DepthStencilState.DepthFunc = g.depth_func;
    pd.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
    pd.SampleDesc.Count = 1;
    if (auto c = check(d->CreateGraphicsPipelineState(&pd, IID_PPV_ARGS(&p.pso)), "CreateGraphicsPipelineState"); !c)
        return std::unexpected(c.error());
    p.pso->SetName(name);
    return p;
}

}  // namespace gpu
