#include "app/map_view.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <format>

#include <imgui.h>

namespace app {

namespace {
constexpr ImU32 kFrame = IM_COL32(20, 22, 18, 215), kGold = IM_COL32(242, 194, 72, 255), kInk = IM_COL32(16, 16, 14, 255);
constexpr ImU32 kOff = IM_COL32(34, 38, 30, 255);  // beyond the map's edge

// An arrow at p pointing along (fx, fz) on the map (screen y is the world's z).
void arrow(ImDrawList* dl, ImVec2 p, double fx, double fz, float size, ImU32 fill) {
    const double l = std::hypot(fx, fz);
    const float ux = l > 1e-6 ? float(fx / l) : 0.f, uy = l > 1e-6 ? float(fz / l) : -1.f;
    const ImVec2 tip{p.x + ux * size, p.y + uy * size};
    const ImVec2 left{p.x - ux * size * 0.6f + uy * size * 0.65f, p.y - uy * size * 0.6f - ux * size * 0.65f};
    const ImVec2 right{p.x - ux * size * 0.6f - uy * size * 0.65f, p.y - uy * size * 0.6f + ux * size * 0.65f};
    const ImVec2 back{p.x - ux * size * 0.25f, p.y - uy * size * 0.25f};
    dl->AddQuadFilled(tip, left, back, right, fill);
    dl->AddQuad(tip, left, back, right, kInk, 1.5f);
}

void marker(ImDrawList* dl, ImVec2 p, const MapView::Marker& m, float scale) {
    if (m.self) arrow(dl, p, m.fx, m.fz, std::max(7.f, 9.f * scale), kGold);
    else if (m.fx != 0 || m.fz != 0) arrow(dl, p, m.fx, m.fz, std::max(5.f, 6.f * scale), m.colour);
    else {
        dl->AddCircleFilled(p, std::max(3.f, 4.f * scale), m.colour);
        dl->AddCircle(p, std::max(3.f, 4.f * scale), kInk, 0, 1.2f);
    }
}

void text_shadowed(ImDrawList* dl, ImVec2 p, ImU32 col, const char* s) {
    dl->AddText({p.x + 1, p.y + 1}, IM_COL32(0, 0, 0, 200), s);
    dl->AddText(p, col, s);
}
}  // namespace

gpu::Result<> MapView::create(gpu::Device& d, gpu::DescriptorHeap& srv) {
    cache_ = std::make_unique<terrain::colour::NoiseCache>(size_t(2049) * 2049);
    auto t = d.texture2d(mapview::kPx, mapview::kPx, DXGI_FORMAT_R8G8B8A8_UNORM, D3D12_RESOURCE_FLAG_NONE,
                         D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, L"map view");
    if (!t) return std::unexpected(t.error());
    tex_ = std::move(*t);
    D3D12_RESOURCE_DESC desc = tex_.get()->GetDesc();
    UINT64 total = 0;
    d.raw()->GetCopyableFootprints(&desc, 0, 1, 0, &fp_, nullptr, nullptr, &total);
    for (uint32_t k = 0; k < gpu::FrameRing::kFrames; ++k) {
        auto b = d.buffer(total, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, L"map view upload");
        if (!b) return std::unexpected(b.error());
        up_[k] = std::move(*b);
        D3D12_RANGE none{0, 0};
        if (auto r = gpu::check(up_[k].res->Map(0, &none, &up_ptr_[k]), "Map map view upload"); !r) return std::unexpected(r.error());
    }
    auto slot = srv.alloc();
    if (!slot) return std::unexpected(slot.error());
    D3D12_SHADER_RESOURCE_VIEW_DESC sv{};
    sv.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    sv.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
    sv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    sv.Texture2D.MipLevels = 1;
    d.raw()->CreateShaderResourceView(tex_.get(), &sv, slot->cpu);
    tex_id_ = slot->gpu.ptr;
    return {};
}

void MapView::update(double dt, const sim::World::Terrain& t, const std::vector<float>& depth, bool force) {
    clock_ += dt;
    if (!force && clock_ < 0.5) return;
    clock_ = 0;
    blocks_ = img_.update_ground(t, *cache_);
    img_.compose(depth);
    dirty_ = true;
}

void MapView::record(ID3D12GraphicsCommandList* cl, uint32_t slot) {
    if (!dirty_ || !up_ptr_[slot]) return;
    dirty_ = false;
    auto* dst8 = static_cast<uint8_t*>(up_ptr_[slot]) + fp_.Offset;
    for (int row = 0; row < mapview::kPx; ++row)
        std::memcpy(dst8 + size_t(row) * fp_.Footprint.RowPitch, img_.rgba.data() + size_t(row) * mapview::kPx, size_t(mapview::kPx) * 4);
    tex_.transition(cl, D3D12_RESOURCE_STATE_COPY_DEST);
    D3D12_TEXTURE_COPY_LOCATION dst{}, src{};
    dst.pResource = tex_.get();
    dst.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
    src.pResource = up_[slot].get();
    src.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
    src.PlacedFootprint = fp_;
    cl->CopyTextureRegion(&dst, 0, 0, 0, &src, nullptr);
    tex_.transition(cl, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
    ++uploads_;
}

void MapView::draw(const std::vector<Marker>& markers) {
    if (!tex_id_) return;
    const ImVec2 view = ImGui::GetIO().DisplaySize;
    const Marker* me = nullptr;
    for (const auto& m : markers) if (m.self) me = &m;
    constexpr ImGuiWindowFlags kFlags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoBackground |
                                        ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav;
    const ImTextureRef tex{ImTextureID(tex_id_)};

    if (minimap && !full) {
        // A square of view_m metres round you, north up, at the bottom right.
        const float side = std::round(std::clamp(view.y * 0.24f, 150.f, 260.f));
        const ImVec2 a{view.x - 18 - side, view.y - 18 - side}, b{a.x + side, a.y + side};
        ImGui::SetNextWindowPos({a.x - 6, a.y - 6});
        ImGui::SetNextWindowSize({side + 12, side + 30});
        ImGui::Begin("##minimap", nullptr, kFlags);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled({a.x - 5, a.y - 5}, {b.x + 5, b.y + 5}, kFrame, 8);
        dl->AddRectFilled(a, b, kOff, 4);
        const double cx = me ? me->x : 0, cz = me ? me->z : 0, half = view_m / 2;
        // The part of the picture in view (clipped to the map), drawn where it falls in the square.
        const double u0 = mapview::to_px(cx - half) / mapview::kPx, v0 = mapview::to_px(cz - half) / mapview::kPx;
        const double u1 = mapview::to_px(cx + half) / mapview::kPx, v1 = mapview::to_px(cz + half) / mapview::kPx;
        const double cu0 = std::max(0.0, u0), cv0 = std::max(0.0, v0), cu1 = std::min(1.0, u1), cv1 = std::min(1.0, v1);
        auto sx = [&](double u) { return a.x + float((u - u0) / (u1 - u0)) * side; };
        auto sy = [&](double v) { return a.y + float((v - v0) / (v1 - v0)) * side; };
        if (cu1 > cu0 && cv1 > cv0)
            dl->AddImageRounded(tex, {sx(cu0), sy(cv0)}, {sx(cu1), sy(cv1)}, {float(cu0), float(cv0)}, {float(cu1), float(cv1)}, IM_COL32_WHITE, 4);
        dl->PushClipRect(a, b, true);
        for (const auto& [x, z] : path) dl->AddCircleFilled({sx(mapview::to_px(x) / mapview::kPx), sy(mapview::to_px(z) / mapview::kPx)}, 2.f, kGold);
        for (int pass = 0; pass < 2; ++pass)
            for (const auto& m : markers) {
                if (m.self != (pass == 1)) continue;
                marker(dl, {sx(mapview::to_px(m.x) / mapview::kPx), sy(mapview::to_px(m.z) / mapview::kPx)}, m, 1.f);
            }
        dl->PopClipRect();
        dl->AddRect(a, b, IM_COL32(255, 255, 255, 60), 4);
        text_shadowed(dl, {a.x + 6, a.y + 4}, IM_COL32(255, 255, 255, 230), "N");
        // A 50 m scale bar.
        const float bar = float(50 / view_m) * side;
        dl->AddLine({b.x - 8 - bar, b.y - 8}, {b.x - 8, b.y - 8}, IM_COL32(255, 255, 255, 220), 2);
        text_shadowed(dl, {b.x - 8 - bar, b.y - 24}, IM_COL32(255, 255, 255, 220), "50 m");
        text_shadowed(dl, {a.x, b.y + 6}, IM_COL32(255, 255, 255, 170), "P  map");
        ImGui::End();
    }

    if (full) {
        // The whole map, as large as fits, in the middle of the screen.
        const float side = std::round(std::min(view.x - 80, view.y - 120));
        const ImVec2 a{std::round((view.x - side) / 2), std::round((view.y - side) / 2) + 10}, b{a.x + side, a.y + side};
        ImGui::SetNextWindowPos({0, 0});
        ImGui::SetNextWindowSize(view);
        ImGui::Begin("##fullmap", nullptr, kFlags);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled({0, 0}, view, IM_COL32(0, 0, 0, 120));
        dl->AddRectFilled({a.x - 8, a.y - 34}, {b.x + 8, b.y + 8}, kFrame, 10);
        dl->AddImageRounded(tex, a, b, {0, 0}, {1, 1}, IM_COL32_WHITE, 6);
        const float k = side / float(mapview::kPx);  // screen pixels per metre
        auto at = [&](double x, double z) { return ImVec2{a.x + float(mapview::to_px(x)) * k, a.y + float(mapview::to_px(z)) * k}; };
        for (const auto& [x, z] : path) dl->AddCircleFilled(at(x, z), 2.5f, kGold);
        // Names where they do not overlap one already written (yours first, then the places, then the rest).
        std::vector<ImVec4> taken;
        auto free_at = [&](ImVec2 p, float w) {
            const ImVec4 r{p.x, p.y, p.x + w, p.y + 15};
            for (const auto& t : taken)
                if (r.x < t.z && t.x < r.z && r.y < t.w && t.y < r.w) return false;
            taken.push_back(r);
            return true;
        };
        for (int pass = 0; pass < 2; ++pass)
            for (const auto& m : markers)
                if (m.self == (pass == 1)) marker(dl, at(m.x, m.z), m, 1.3f);
        for (int pass = 0; pass < 3; ++pass)
            for (const auto& m : markers) {
                const int rank = m.self ? 0 : (m.fx == 0 && m.fz == 0) ? 1 : 2;  // places have no heading
                if (rank != pass || m.label.empty()) continue;
                const ImVec2 p = at(m.x, m.z), q{p.x + 10, p.y - 7};
                if (free_at(q, ImGui::CalcTextSize(m.label.c_str()).x))
                    text_shadowed(dl, q, m.self ? kGold : IM_COL32(255, 255, 255, 235), m.label.c_str());
            }
        std::string title = "MAP";
        if (me) title += std::format("    you: x {:.0f}  z {:.0f}", me->x, me->z);
        text_shadowed(dl, {a.x, a.y - 26}, kGold, title.c_str());
        const char* close = "P or Esc to close";
        text_shadowed(dl, {b.x - ImGui::CalcTextSize(close).x, a.y - 26}, IM_COL32(255, 255, 255, 190), close);
        text_shadowed(dl, {a.x + 8, a.y + 6}, IM_COL32(255, 255, 255, 230), "N");
        const float bar = 100 * k;
        dl->AddLine({b.x - 12 - bar, b.y - 12}, {b.x - 12, b.y - 12}, IM_COL32(255, 255, 255, 230), 2);
        text_shadowed(dl, {b.x - 12 - bar, b.y - 28}, IM_COL32(255, 255, 255, 230), "100 m");
        ImGui::End();
    }
}

}  // namespace app
