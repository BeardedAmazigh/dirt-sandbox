#include "app/renderer.hpp"

#include "profile.hpp"
#include "scenery/ground_cover.hpp"
#include "scenery/crops.hpp"
#include "scenery/props.hpp"
#include "scenery/props_geometry.hpp"
#include "machines/traces.hpp"
#include "scenery/trees.hpp"

#include "terrain/mapgen.hpp"
#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstring>
#include <map>
#include <numbers>
#include <unordered_map>

namespace app {
namespace {
using terrain::colour::hex;
constexpr uint32_t kFrames = gpu::FrameRing::kFrames;
constexpr int kChunks = Renderer::Terrain::N / render::kChunkCells;  // 32 a side
constexpr uint32_t kConstBytes = 512;                                 // FrameConstants, in 256-byte CBV blocks
constexpr uint32_t kListBytes = kChunks * kChunks * 4;
// Per frame in flight: the main constants, the shadow pass's (the same with the sun's matrix as view_proj),
// the main chunk list, the shadow chunk list.
constexpr uint32_t kLightAt = kConstBytes, kListAt = 2 * kConstBytes, kShadowListAt = kListAt + kListBytes;
// Then the trees and rocks drawn this frame and those casting shadows, by mesh (6,493 trees, 275 rocks).
constexpr uint32_t kTreeListBytes = 8192 * 4;
constexpr uint32_t kTreeListAt = kShadowListAt + kListBytes, kTreeShadowListAt = kTreeListAt + kTreeListBytes;
constexpr uint32_t kSlotBytes = kTreeShadowListAt + kTreeListBytes;
static_assert(kSlotBytes % 256 == 0);

// scene.hlsl's cbuffer Frame.
struct F3 {
    float x, y, z;
};
struct FrameConstants {
    float view_proj[16];
    F3 eye;            float time;
    F3 cam_right;      float tan_half;
    F3 cam_up;         float aspect;
    F3 cam_forward;    float cell;
    F3 sun_dir;        float half_extent;
    F3 sky_top;        float fog_near;
    F3 sky_horizon;    float fog_far;
    F3 fog_colour;     float hemi_intensity;
    F3 hemi_sky;       float sun_intensity;
    F3 hemi_ground;    uint32_t verts;
    F3 sun_colour;     float grain_r;
    uint32_t chunks, n_grains;
    float contour_on, contour_step;
    float light_view_proj[16];
    float shadow_on, shadow_texel, asphalt_on, pad2;
};
static_assert(sizeof(FrameConstants) == 336 && sizeof(FrameConstants) <= kConstBytes);

// scenery.ts: the sun's shadow camera, 45 m either side of the camera's target, from 1 to 220 m.
constexpr double kShadowHalf = 45, kShadowNear = 1, kShadowFar = 220;
F3 f3(const render::Vec3& v) { return {float(v.x), float(v.y), float(v.z)}; }
F3 f3(const terrain::Rgb& c) { return {float(c.r), float(c.g), float(c.b)}; }

struct DrawConstants {
    uint32_t first, step, cells, kind;
};

// Root parameters of scene.hlsl: CBV b0, 4 constants b1, SRVs t0..t6, t8..t12, a table for t7.
// then t13. (kRock is the ground's rock layer, kTrees the models' instances.)
enum : uint32_t { kCbv = 0, kDraw = 1, kRock = 2, kSoil, kLoose, kColours, kWater, kList, kGrains, kFlux, kBed, kModel, kTrees, kTreeList, kShadowMap, kFar };

// scene.hlsl's TreeInstance.
struct TreeInstance {
    float x, y, z, yaw, r, g, b, s;
};
static_assert(sizeof(TreeInstance) == 32);
// A rock's instance: the three rows of its matrix (translation in w), its colour and kind (0 rock, 1 a tree's
// piece, 2 end grain, 3 a chip), then the model's height range drawn (a piece's).
struct RockInstance {
    float row[3][4];
    float r, g, b, kind;
    float y0, y1, fade, pad;  // fade: 0 whole .. 1 gone
};
static_assert(sizeof(RockInstance) == 80);
constexpr size_t kRockFloats = sizeof(RockInstance) / 4;

// woodcut.ts breakFace at radius 1 (it scales with r): end grain facing +y with a raised rim and splinters;
// the vertex colour carries the end-grain texture's coordinates. Unshared triangles, their face normals.
static void break_face(int seed, std::vector<float>& pos, std::vector<float>& col) {
    double sd = double(seed) * 9301 + 49297;
    auto rnd = [&] { sd = std::fmod(sd * 9301 + 49297, 233280); return sd / 233280; };
    const double r = 1;
    double uvk = 1;
    auto v = [&](const std::array<double, 3>& a) {
        pos.insert(pos.end(), {float(a[0]), float(a[1]), float(a[2])});
        col.insert(col.end(), {float(0.5 + uvk * a[0] / (2 * r * 1.02)), float(0.5 - uvk * a[2] / (2 * r * 1.02)), 0.f});
    };
    auto tri = [&](const std::array<double, 3>& a, const std::array<double, 3>& b, const std::array<double, 3>& c) { v(a); v(b); v(c); };
    constexpr int N = 16;
    std::array<std::array<double, 3>, N> inner{}, outer{};
    for (int i = 0; i < N; ++i) {
        const double a = double(i) / N * std::numbers::pi * 2;
        inner[size_t(i)] = {std::cos(a) * r * 0.55, (rnd() - 0.3) * r * 0.25, std::sin(a) * r * 0.55};
        outer[size_t(i)] = {std::cos(a) * r, (rnd() - 0.2) * r * 0.6, std::sin(a) * r};
    }
    const std::array<double, 3> centre{0, r * 0.05, 0};
    for (int i = 0; i < N; ++i) {
        const size_t a = size_t(i), b = size_t((i + 1) % N);
        tri(centre, inner[b], inner[a]);
        tri(inner[a], inner[b], outer[a]);
        tri(inner[b], outer[b], outer[a]);
    }
    uvk = 0.75;
    const int n = 4 + int(std::floor(rnd() * 3));
    for (int k = 0; k < n; ++k) {
        const double a = rnd() * std::numbers::pi * 2, w = 0.18 + rnd() * 0.2, rr = r * (0.7 + rnd() * 0.25);
        const double h = r * (0.8 + rnd() * 1.6);
        const std::array<double, 3> p0{std::cos(a - w / 2) * rr, 0, std::sin(a - w / 2) * rr}, p1{std::cos(a + w / 2) * rr, 0, std::sin(a + w / 2) * rr},
            pi{std::cos(a) * rr * 0.8, 0, std::sin(a) * rr * 0.8};
        const double ta = a + (rnd() - 0.5) * 0.2, k1 = 0.9 + rnd() * 0.15, k2 = 0.9 + rnd() * 0.15;
        const std::array<double, 3> tip{std::cos(ta) * rr * k1, h, std::sin(a) * rr * k2};
        tri(p0, p1, tip);
        tri(p1, pi, tip);
        tri(pi, p0, tip);
    }
}

// Woodcut Chips' BoxGeometry(1, 0.25, 0.5): 12 triangles, white, outward faces.
static void chip_box(std::vector<float>& pos, std::vector<float>& col) {
    const float hx = 0.5f, hy = 0.125f, hz = 0.25f;
    const float c[8][3] = {{-hx, -hy, -hz}, {hx, -hy, -hz}, {hx, hy, -hz}, {-hx, hy, -hz}, {-hx, -hy, hz}, {hx, -hy, hz}, {hx, hy, hz}, {-hx, hy, hz}};
    const int quads[6][4] = {{1, 2, 6, 5}, {0, 4, 7, 3}, {3, 7, 6, 2}, {0, 1, 5, 4}, {4, 5, 6, 7}, {0, 3, 2, 1}};
    for (const auto& q : quads)
        for (const int k : {q[0], q[1], q[2], q[0], q[2], q[3]}) {
            pos.insert(pos.end(), c[k], c[k] + 3);
            col.insert(col.end(), {1.f, 1.f, 1.f});
        }
}

// Face normals of unshared triangles (computeVertexNormals on a non-indexed geometry).
static std::vector<float> face_normals(const std::vector<float>& p) {
    std::vector<float> n(p.size());
    for (size_t t = 0; t + 9 <= p.size(); t += 9) {
        const float ax = p[t + 3] - p[t], ay = p[t + 4] - p[t + 1], az = p[t + 5] - p[t + 2];
        const float bx = p[t + 6] - p[t], by = p[t + 7] - p[t + 1], bz = p[t + 8] - p[t + 2];
        float nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
        const float l = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (l > 0) { nx /= l; ny /= l; nz /= l; }
        for (int k = 0; k < 3; ++k) {
            n[t + size_t(k) * 3] = nx;
            n[t + size_t(k) * 3 + 1] = ny;
            n[t + size_t(k) * 3 + 2] = nz;
        }
    }
    return n;
}
// scene.hlsl's FarVertex.
struct FarVertex {
    float p[3], c[3], n[3], rocky;
};
static_assert(sizeof(FarVertex) == 40);

// A buffer in GPU memory, filled once through an upload buffer and left in `state`.
gpu::Result<gpu::Resource> static_buffer(gpu::Device& d, gpu::FrameRing& ring, const void* src, uint64_t bytes,
                                         D3D12_RESOURCE_STATES state, const wchar_t* name) {
    bytes = std::max<uint64_t>(bytes, 256);
    auto up = d.buffer(bytes, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, name);
    if (!up) return std::unexpected(up.error());
    void* p = nullptr;
    if (auto c = gpu::check(up->res->Map(0, nullptr, &p), "Map static buffer upload"); !c) return std::unexpected(c.error());
    std::memcpy(p, src, bytes);
    up->res->Unmap(0, nullptr);
    auto b = d.buffer(bytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_FLAG_NONE, name);
    if (!b) return std::unexpected(b.error());
    auto cl = ring.begin(d);
    if (!cl) return std::unexpected(cl.error());
    (*cl)->CopyBufferRegion(b->get(), 0, up->get(), 0, bytes);
    b->transition(*cl, state);
    if (auto e = ring.end(d); !e) return std::unexpected(e.error());
    if (auto e = d.wait_idle(); !e) return std::unexpected(e.error());
    return std::move(*b);
}
}  // namespace

namespace {
/// A machine placement's instance (scene.hlsl machines_vs): the world matrix's rows, the normal matrix's,
/// the colour and opacity, roughness, metalness, flags. 32 floats each, in the order of `draws`.
/// One placement (scene.hlsl machines_vs): rows of `world`, of its normal matrix, the tint and opacity, roughness,
/// metalness, flags (1 flat, 2 dark backs, 4 shadowed). `hidden`: all zeros but the flags, so it draws nothing.
float* write_instance(float* out, const three::Mat4& world, const machines::Rgb& tint, double opacity, double roughness, double metalness,
                      uint32_t flags, bool hidden = false) {
    if (hidden) {
        std::fill(out, out + 30, 0.f);
        out[30] = std::bit_cast<float>(flags);
        out[31] = 0;
        return out + 32;
    }
    const auto& e = world.e;  // column-major
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 4; ++col) *out++ = float(e[size_t(col * 4 + row)]);
    three::Mat3 nm;
    nm.get_normal_matrix(world);
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) *out++ = float(nm.e[size_t(col * 3 + row)]);
        *out++ = 0;
    }
    for (double c : {tint.r, tint.g, tint.b, opacity}) *out++ = float(c);
    *out++ = float(roughness);
    *out++ = float(metalness);
    *out++ = std::bit_cast<float>(flags);
    *out++ = 0;
    return out;
}

void write_machine_instances(const std::vector<machines::FleetDraw>& draws, float* out) {
    for (const auto& dr : draws) {
        const auto& mm = *dr.mesh;
        const auto& g = mm.geo;
        const auto& mat = mm.material;
        const bool has_n = g.normal.size() == g.position.size();
        const uint32_t flags = (mat.flat || !has_n ? 1u : 0u) | (mat.dark_back ? 2u : 0u) | (mm.receive_shadow ? 4u : 0u);
        const auto& e = dr.world.e;  // column-major
        for (int row = 0; row < 3; ++row)
            for (int col = 0; col < 4; ++col) *out++ = float(e[size_t(col * 4 + row)]);
        three::Mat3 nm;
        nm.get_normal_matrix(dr.world);
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) *out++ = float(nm.e[size_t(col * 3 + row)]);
            *out++ = 0;
        }
        for (double c : {mat.colour.r, mat.colour.g, mat.colour.b, mat.opacity}) *out++ = float(c);
        *out++ = float(mat.roughness);
        *out++ = float(mat.metalness);
        *out++ = std::bit_cast<float>(flags);
        *out++ = 0;
    }
}
}  // namespace

void Renderer::write_dyn(uint32_t slot, DynMesh& dm) {
    const auto& g = dm.mesh->geo;
    const bool has_c = dm.mesh->material.vertex_colours && g.colour.size() == g.position.size();
    const bool has_n = g.normal.size() == g.position.size();
    float* o = dyn_map_ + (size_t(slot) * dyn_room_ + dm.first) * 9;
    const uint32_t n = std::min<uint32_t>(dm.count, uint32_t(g.position.size() / 3));
    for (uint32_t k = 0; k < n; ++k, o += 9) {
        for (int c = 0; c < 3; ++c) o[c] = g.position[k * 3 + size_t(c)];
        for (int c = 0; c < 3; ++c) o[3 + c] = has_c ? g.colour[k * 3 + size_t(c)] : 1.f;
        for (int c = 0; c < 3; ++c) o[6 + c] = has_n ? g.normal[k * 3 + size_t(c)] : 0.f;
    }
    dm.written[slot] = dm.mesh->version;
}

bool Renderer::machines_added(size_t from, size_t like) {
    if (!fleet_ || !machine_map_) return false;
    const auto draws = fleet_->draws();
    if (draws.size() > machine_room_) return false;
    // The new placements' draws, in the list's order after the others; each as its model's: the k-th run of the new one is the
    // k-th of the old one.
    std::vector<MachineDraw> old;
    for (size_t p = like; p < like + (fleet_->placed.size() - from); ++p)
        for (const auto& md : machine_draws_)
            if (md.placed == int(p)) old.push_back(md);
    std::vector<MachineDraw> fresh;
    std::vector<DynMesh> moving;
    uint32_t verts = dyn_verts_;
    size_t k = 0;
    for (size_t i = stats_.machine_instances; i < draws.size(); ++k) {
        size_t j = i;
        while (j < draws.size() && draws[j].mesh == draws[i].mesh) ++j;
        if (k >= old.size() || old[k].count != j - i) return false;
        MachineDraw md = old[k];
        md.first = uint32_t(i);
        md.placed = draws[i].placed;
        if (md.dyn >= 0) {
            const uint32_t n = draws[i].mesh->geo.vertices();
            if (n != old[k].mesh.count || verts + n > dyn_room_) return false;
            md.mesh = Mesh{verts, n};
            md.dyn = int(dyn_.size() + moving.size());
            moving.push_back({draws[i].mesh, verts, n, {}});
            verts += n;
        } else if (draws[i].mesh->geo.vertices() != old[k].mesh.count) return false;
        fresh.push_back(md);
        i = j;
    }
    machine_draws_.insert(machine_draws_.end(), fresh.begin(), fresh.end());
    dyn_.insert(dyn_.end(), moving.begin(), moving.end());
    dyn_verts_ = verts;
    for (size_t d = dyn_.size() - moving.size(); d < dyn_.size(); ++d)
        for (uint32_t s = 0; s < gpu::FrameRing::kFrames; ++s) write_dyn(s, dyn_[d]);
    stats_.machine_instances = uint32_t(draws.size());
    machines_moved();
    return true;
}

gpu::Result<std::unique_ptr<Renderer>> Renderer::create(gpu::Device& d, gpu::FrameRing& ring, gpu::DescriptorHeap& srv,
                                                        sim::World& world, core::Jobs* jobs, uint32_t w, uint32_t h,
                                                        const std::string& models, const std::function<void(LoadStage)>& stage,
                                                        const machines::Counts& counts) {
    ZoneScopedN("Renderer create");
    std::unique_ptr<Renderer> r(new Renderer(world, jobs));
    r->dev_ = &d;
    r->srv_ = &srv;
    auto* dv = d.raw();

    auto on = [&](LoadStage s) { if (stage) stage(s); };
    // ---- The whole map's colours, on every thread, then up in one copy.
    on(LoadStage::ground);
    r->colours_cpu_ = std::make_unique<terrain::GroundColours<Terrain>>();
    {
        const auto t0 = std::chrono::steady_clock::now();
        r->colours_cpu_->build_all(world.terrain(), jobs);
        r->stats_.startup_colour_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    }
    const uint64_t cbytes = terrain::GroundColours<Terrain>::bytes();
    {
        auto up = d.buffer(cbytes, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, L"ground colours upload");
        if (!up) return std::unexpected(up.error());
        void* p = nullptr;
        if (auto c = gpu::check(up->res->Map(0, nullptr, &p), "Map ground colours upload"); !c) return std::unexpected(c.error());
        std::memcpy(p, r->colours_cpu_->data(), cbytes);
        up->res->Unmap(0, nullptr);
        auto b = d.buffer(cbytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_FLAG_NONE, L"ground colours");
        if (!b) return std::unexpected(b.error());
        r->colours_ = std::move(*b);
        auto cl = ring.begin(d);
        if (!cl) return std::unexpected(cl.error());
        (*cl)->CopyBufferRegion(r->colours_.get(), 0, up->get(), 0, cbytes);
        r->colours_.transition(*cl, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        if (auto e = ring.end(d); !e) return std::unexpected(e.error());
        if (auto e = d.wait_idle(); !e) return std::unexpected(e.error());
    }
    r->chunk_y_.resize(size_t(kChunks) * kChunks);
    r->chunk_bounds(0, 0, Terrain::N, Terrain::N);

    // ---- Index buffers, one per level of detail (the browser's chunkIndex), in an upload heap: small, read often.
    for (size_t lod = 0; lod < 4; ++lod) {
        const auto idx = render::chunk_index(render::kChunkCells / render::kLodSteps[lod]);
        auto b = d.buffer(idx.size() * 2, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, L"chunk indices");
        if (!b) return std::unexpected(b.error());
        void* p = nullptr;
        if (auto c = gpu::check(b->res->Map(0, nullptr, &p), "Map chunk indices"); !c) return std::unexpected(c.error());
        std::memcpy(p, idx.data(), idx.size() * 2);
        b->res->Unmap(0, nullptr);
        r->index_[lod] = std::move(*b);
        r->index_count_[lod] = uint32_t(idx.size());
    }
    {
        auto b = d.buffer(uint64_t(kFrames) * kSlotBytes, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ,
                          D3D12_RESOURCE_FLAG_NONE, L"scene frame constants and chunk lists");
        if (!b) return std::unexpected(b.error());
        r->frame_buf_ = std::move(*b);
        void* p = nullptr;
        D3D12_RANGE none{0, 0};
        if (auto c = gpu::check(r->frame_buf_.res->Map(0, &none, &p), "Map scene frame buffer"); !c) return std::unexpected(c.error());
        r->frame_map_ = static_cast<uint8_t*>(p);
    }

    // ---- Models: the trees (placed on the map as it stands, before any play, and beyond it) from the vegetation
    // pack, the boulders and big rocks from the rock pack; all their meshes in one vertex buffer.
    {
        ZoneScopedN("Models");
        on(LoadStage::models);
        std::vector<float> verts;  // position, colour, normal
        auto add_mesh = [&](const render::PackGeometry& g) {
            const Mesh m{uint32_t(verts.size() / 9), g.vertices()};
            for (uint32_t k = 0; k < g.vertices(); ++k)
                for (const auto* a : {&g.position, &g.colour, &g.normal})
                    for (int c = 0; c < 3; ++c) verts.push_back((*a)[k * 3 + c]);
            return m;
        };
        auto upload = [&](const void* src, uint64_t bytes, const wchar_t* name) {
            return static_buffer(d, ring, src, bytes, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, name);
        };
        std::string err;
        auto pack = render::load_model_pack(models + "/vegetation.glb", &err);
        const char* tier_suffix[3] = {"", "_far", "_lo"};
        bool complete = !!pack;
        for (int sp = 0; sp < 3 && complete; ++sp) {
            const auto dit = pack->dims.find(scenery::kSpeciesName[sp]);
            if (dit == pack->dims.end()) complete = false;
            else r->dims_[size_t(sp)] = dit->second;
            for (int v = 0; v < 3 && complete; ++v)
                for (int t = 0; t < 3; ++t) {
                    const auto it = pack->geo.find(std::string(scenery::kSpeciesName[sp]) + std::to_string(v) + tier_suffix[t]);
                    if (it == pack->geo.end()) {
                        complete = false;
                        break;
                    }
                    r->meshes_[size_t(sp)][size_t(v)][size_t(t)] = add_mesh(it->second);
                }
        }
        if (!complete) {
            r->stats_.models_error = pack ? models + "/vegetation.glb: trees missing from the pack" : err;
            verts.clear();
        } else {
            r->trees_cpu_ = scenery::place_trees(world.terrain());
            for (const auto& t : r->trees_cpu_) ++(t.in_map ? r->stats_.trees : r->stats_.trees_far);
            std::vector<TreeInstance> inst;
            inst.reserve(r->trees_cpu_.size());
            for (const auto& t : r->trees_cpu_) {
                const auto c = hex(scenery::kTintHex[t.tint]);
                // Forest.matrixOf: at the ground, 0.12 m down.
                inst.push_back({float(t.x), float(t.base - 0.12), float(t.z), float(t.yaw), float(c.r), float(c.g), float(c.b), float(t.s)});
            }
            auto ib = upload(inst.data(), inst.size() * sizeof(TreeInstance), L"tree instances");
            if (!ib) return std::unexpected(ib.error());
            r->tree_inst_ = std::move(*ib);
            r->tree_gone_.assign(r->trees_cpu_.size(), 0);
            r->veg_pack_ = std::move(pack);  // the forest's dims and trunk profiles
        }

        // Rocks: rock0, rock1, ... of the rock pack (rockShapes).
        r->rock_pack_ = render::load_model_pack(models + "/rocks.glb", &err);
        const auto& rpack = r->rock_pack_;
        std::vector<const std::vector<float>*> shapes;
        for (int v = 0; rpack && rpack->geo.count("rock" + std::to_string(v)); ++v) {
            const auto& g = rpack->geo.at("rock" + std::to_string(v));
            shapes.push_back(&g.position);
            r->rock_meshes_.push_back(add_mesh(g));
            float m = 0;
            for (uint32_t k = 0; k < g.vertices(); ++k)
                m = std::max(m, std::hypot(g.position[k * 3], g.position[k * 3 + 1], g.position[k * 3 + 2]));
            r->rock_reach_.push_back(m);
        }
        // The forest's pieces (the trees' near models), end grain and chips, drawn as rocks are.
        if (!shapes.empty() && r->veg_pack_) {
            auto reach = [](const std::vector<float>& p) {
                float m = 0;
                for (size_t k = 0; k + 2 < p.size(); k += 3) m = std::max(m, std::hypot(p[k], p[k + 1], p[k + 2]));
                return m;
            };
            r->tree_mesh_at_ = uint32_t(r->rock_meshes_.size());
            for (int sp = 0; sp < 3; ++sp)
                for (int v = 0; v < 3; ++v) {
                    const auto& g = r->veg_pack_->geo.at(std::string(scenery::kSpeciesName[sp]) + std::to_string(v));
                    r->rock_meshes_.push_back(r->meshes_[size_t(sp)][size_t(v)][0]);
                    r->rock_reach_.push_back(reach(g.position));
                }
            auto add_raw = [&](const std::vector<float>& p, const std::vector<float>& c) {
                const auto nrm = face_normals(p);
                const Mesh m{uint32_t(verts.size() / 9), uint32_t(p.size() / 3)};
                for (size_t k = 0; k < p.size() / 3; ++k)
                    for (const auto* a : {&p, &c, &nrm})
                        for (size_t j = 0; j < 3; ++j) verts.push_back((*a)[k * 3 + j]);
                r->rock_meshes_.push_back(m);
                r->rock_reach_.push_back(reach(p));
            };
            r->cap_mesh_at_ = uint32_t(r->rock_meshes_.size());
            for (int sd = 0; sd < 8; ++sd) {
                std::vector<float> p, c;
                break_face(sd, p, c);
                add_raw(p, c);
            }
            r->chip_mesh_at_ = uint32_t(r->rock_meshes_.size());
            std::vector<float> p, c;
            chip_box(p, c);
            add_raw(p, c);
        }
        if (shapes.empty()) {
            const std::string e = rpack ? models + "/rocks.glb: no rocks in the pack" : err;
            r->stats_.models_error += (r->stats_.models_error.empty() ? "" : "; ") + e;
            r->rock_pack_.reset();
        } else {
            constexpr std::array<float, 3> plain{1, 1, 1};  // ROCK_PLAIN
            // The boulders where they are seated (as their bodies hold them: Rapier keeps single-precision poses),
            // until set_boulders gives where the physics has them.
            for (const auto& b : scenery::place_boulders(world.terrain(), shapes)) {
                const scenery::Quat q{double(float(b.q.x)), double(float(b.q.y)), double(float(b.q.z)), double(float(b.q.w))};
                r->add_rock(r->boulders_cpu_, r->boulders_inst_cpu_, b.variant, b.size, double(float(b.x)), double(float(b.y)), double(float(b.z)), q, plain);
            }
            r->stats_.boulders = uint32_t(r->boulders_cpu_.size());
            for (const auto& k : scenery::place_rocks(world.terrain(), int(shapes.size())))
                r->add_rock(r->bedded_cpu_, r->bedded_inst_cpu_, k.variant, k.size, k.x, k.y, k.z, k.q, plain);
            r->stats_.rocks = uint32_t(r->bedded_cpu_.size());
            r->combine_rocks();
            // A region per frame in flight, persistently mapped: the boulders move.
            const uint64_t region = uint64_t(kRockMax) * sizeof(RockInstance);
            auto rb = d.buffer(region * kFrames, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, L"rock instances");
            if (!rb) return std::unexpected(rb.error());
            r->rock_inst_ = std::move(*rb);
            void* p = nullptr;
            D3D12_RANGE none{0, 0};
            if (auto c = gpu::check(r->rock_inst_.res->Map(0, &none, &p), "Map rock instances"); !c) return std::unexpected(c.error());
            r->rock_map_ = static_cast<float*>(p);
            if (mapgen::highland()) {
                for (int v = 0; r->rock_pack_->geo.count("rock" + std::to_string(v)); ++v) {
                    const auto& col = r->rock_pack_->geo.at("rock" + std::to_string(v)).colour;
                    std::array<float, 3> mean{0.4f, 0.4f, 0.38f};
                    if (col.size() >= 3) {
                        double sum[3] = {0, 0, 0};
                        for (size_t k = 0; k < col.size(); ++k) sum[k % 3] += col[k];
                        for (int c = 0; c < 3; ++c) mean[size_t(c)] = float(sum[c] / double(col.size() / 3));
                    }
                    r->rock_tone_.push_back(mean);
                }
                auto cb = d.buffer(uint64_t(kCutVerts) * 36, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, L"cut rocks");
                if (!cb) return std::unexpected(cb.error());
                r->cut_vb_ = std::move(*cb);
                if (auto c = gpu::check(r->cut_vb_.res->Map(0, &none, &p), "Map cut rocks"); !c) return std::unexpected(c.error());
                r->cut_map_ = static_cast<float*>(p);
                r->cut_free_.push_back({0, kCutVerts, 0});
            }
            r->rocks_moved_ = kFrames;
        }
        // Machines: the fleet at its spawn spots; consecutive placements of one mesh (an instanced mesh's
        // copies) in one draw.
        {
            ZoneScopedN("Machines");
            on(LoadStage::machines);
            r->fleet_ = machines::build_fleet(world.terrain(), models, models, "", counts);
            for (const auto& e : r->fleet_->errors) r->stats_.models_error += (r->stats_.models_error.empty() ? "" : "; ") + e;
            r->stats_.machines = r->fleet_->machines;
            const auto draws = r->fleet_->draws();
            std::unordered_map<const machines::Mesh*, Mesh> ranges;
            for (size_t i = 0; i < draws.size();) {
                size_t j = i;
                while (j < draws.size() && draws[j].mesh == draws[i].mesh) ++j;
                const machines::Mesh& mm = *draws[i].mesh;
                const auto& g = mm.geo;
                const bool has_c = mm.material.vertex_colours && g.colour.size() == g.position.size();
                const bool has_n = g.normal.size() == g.position.size();
                auto it = ranges.find(&mm);
                if (it == ranges.end() && mm.dynamic) it = ranges.emplace(&mm, Mesh{0, 0}).first;
                if (it == ranges.end()) {
                    const Mesh range{uint32_t(verts.size() / 9), g.vertices()};
                    for (uint32_t k = 0; k < g.vertices(); ++k) {
                        for (int c = 0; c < 3; ++c) verts.push_back(g.position[k * 3 + c]);
                        for (int c = 0; c < 3; ++c) verts.push_back(has_c ? g.colour[k * 3 + c] : 1.f);
                        for (int c = 0; c < 3; ++c) verts.push_back(has_n ? g.normal[k * 3 + c] : 0.f);
                    }
                    it = ranges.emplace(&mm, range).first;
                }
                const auto& mat = mm.material;
                int dyn = -1;
                if (mm.dynamic) {
                    // Its vertices go in the moving meshes' buffer, not the models'.
                    auto f = std::find_if(r->dyn_.begin(), r->dyn_.end(), [&](const DynMesh& d) { return d.mesh == &mm; });
                    if (f == r->dyn_.end()) {
                        r->dyn_.push_back({&mm, r->dyn_verts_, g.vertices(), {}});
                        r->dyn_verts_ += g.vertices();
                        f = r->dyn_.end() - 1;
                    }
                    dyn = int(f - r->dyn_.begin());
                }
                const Mesh range = dyn >= 0 ? Mesh{r->dyn_[size_t(dyn)].first, r->dyn_[size_t(dyn)].count} : it->second;
                r->machine_draws_.push_back({range, uint32_t(i), uint32_t(j - i), (mat.transparent ? 2u : 0u) + (mat.double_sided ? 1u : 0u),
                                             mm.cast_shadow, dyn, draws[i].placed});
                i = j;
            }
            r->stats_.machine_meshes = uint32_t(ranges.size());
            r->stats_.machine_instances = uint32_t(draws.size());
            if (!draws.empty()) {
                // A region per frame in flight, persistently mapped: the driven machines move every frame.
                r->machine_room_ = uint32_t(draws.size()) * 7;  // every type seven times: MOST_OF_TYPE
                const uint64_t region = uint64_t(r->machine_room_) * kMachineFloats * 4;
                auto mb = d.buffer(region * gpu::FrameRing::kFrames, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ,
                                   D3D12_RESOURCE_FLAG_NONE, L"machine instances");
                if (!mb) return std::unexpected(mb.error());
                r->machine_inst_ = std::move(*mb);
                void* p = nullptr;
                D3D12_RANGE none{0, 0};
                if (auto c = gpu::check(r->machine_inst_.res->Map(0, &none, &p), "Map machine instances"); !c) return std::unexpected(c.error());
                r->machine_map_ = static_cast<float*>(p);
                for (uint32_t k = 0; k < gpu::FrameRing::kFrames; ++k) write_machine_instances(draws, r->machine_map_ + size_t(k) * r->machine_room_ * kMachineFloats);
            }
            if (r->dyn_verts_) {
                r->dyn_room_ = r->dyn_verts_ * 7;
                const uint64_t region = uint64_t(r->dyn_room_) * 9 * 4;
                auto db = d.buffer(region * gpu::FrameRing::kFrames, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ,
                                   D3D12_RESOURCE_FLAG_NONE, L"moving machine vertices");
                if (!db) return std::unexpected(db.error());
                r->dyn_vb_ = std::move(*db);
                void* p = nullptr;
                D3D12_RANGE none{0, 0};
                if (auto c = gpu::check(r->dyn_vb_.res->Map(0, &none, &p), "Map moving machine vertices"); !c) return std::unexpected(c.error());
                r->dyn_map_ = static_cast<float*>(p);
                for (auto& dm : r->dyn_) {
                    for (uint32_t k = 0; k < gpu::FrameRing::kFrames; ++k) r->write_dyn(k, dm);
                }
            }
        }
        if (!verts.empty()) {
            auto vb = upload(verts.data(), verts.size() * 4, L"model vertices");
            if (!vb) return std::unexpected(vb.error());
            r->model_vb_ = std::move(*vb);
        }
    }

    // ---- The land beyond the map, under the detailed ground inside it.
    {
        ZoneScopedN("Far terrain");
        on(LoadStage::land);
        const auto land = scenery::far_terrain(Terrain::HALF, jobs);
        const size_t n = land.position.size() / 3;
        std::vector<FarVertex> fv(n);
        for (size_t i = 0; i < n; ++i) {
            for (int c = 0; c < 3; ++c) {
                fv[i].p[c] = land.position[i * 3 + size_t(c)];
                fv[i].c[c] = land.colour[i * 3 + size_t(c)];
                fv[i].n[c] = land.normal[i * 3 + size_t(c)];
            }
            fv[i].rocky = land.rocky[i];
        }
        auto vb = static_buffer(d, ring, fv.data(), fv.size() * sizeof(FarVertex), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
                                L"far terrain vertices");
        if (!vb) return std::unexpected(vb.error());
        r->far_vb_ = std::move(*vb);
        auto ib = static_buffer(d, ring, land.index.data(), land.index.size() * 4, D3D12_RESOURCE_STATE_INDEX_BUFFER, L"far terrain indices");
        if (!ib) return std::unexpected(ib.error());
        r->far_ib_ = std::move(*ib);
        r->far_indices_ = uint32_t(land.index.size());
        r->stats_.far_triangles = r->far_indices_ / 3;
    }

    // ---- The waterfall (the game's map).
    if (mapgen::highland()) {
        static_assert(sizeof(scenery::FallVertex) == sizeof(FarVertex));
        const auto fall = scenery::waterfall_mesh();
        auto vb = static_buffer(d, ring, fall.data(), fall.size() * sizeof(FarVertex), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, L"waterfall");
        if (!vb) return std::unexpected(vb.error());
        r->fall_vb_ = std::move(*vb);
        r->fall_vertices_ = uint32_t(fall.size());
    }

    // ---- Pipelines: one root signature (read from the sky's vertex shader) for every scene pass.
    on(LoadStage::shaders);
    {
        gpu::GraphicsDesc g;
        g.vs = gpu::shaders::scene_sky_vs();
        g.ps = gpu::shaders::scene_sky_ps();
        g.targets = 3;
        g.formats[0] = kHdr;
        g.formats[1] = kWhat;
        g.formats[2] = kNormal;
        g.depth_format = kDepth;
        auto sky = gpu::graphics_pipeline(dv, g, L"sky");
        if (!sky) return std::unexpected(sky.error());
        r->sky_ = std::move(*sky);
        g.root = r->sky_.root.Get();
        g.depth_test = g.depth_write = true;
        g.vs = gpu::shaders::scene_ground_vs();
        g.ps = gpu::shaders::scene_ground_ps();
        auto ground = gpu::graphics_pipeline(dv, g, L"ground");
        if (!ground) return std::unexpected(ground.error());
        r->ground_ = std::move(*ground);
        g.vs = gpu::shaders::scene_grains_vs();
        g.ps = gpu::shaders::scene_grains_ps();
        auto grains = gpu::graphics_pipeline(dv, g, L"grains");
        if (!grains) return std::unexpected(grains.error());
        r->grains_ = std::move(*grains);
        g.vs = gpu::shaders::scene_trees_vs();
        g.ps = gpu::shaders::scene_trees_ps();
        auto trees = gpu::graphics_pipeline(dv, g, L"trees");
        if (!trees) return std::unexpected(trees.error());
        r->trees_ = std::move(*trees);
        g.vs = gpu::shaders::scene_rocks_vs();
        g.ps = gpu::shaders::scene_rocks_ps();
        auto rocks = gpu::graphics_pipeline(dv, g, L"rocks");
        if (!rocks) return std::unexpected(rocks.error());
        r->rocks_ = std::move(*rocks);
        // Machines: single-sided materials with their back faces culled (three.js FrontSide), double-sided
        // ones from both sides. three.js's front faces are counter-clockwise on screen (the view keeps x right
        // and y up), Direct3D's by default clockwise: so counter-clockwise here, for culling and SV_IsFrontFace.
        g.vs = gpu::shaders::scene_machines_vs();
        g.ps = gpu::shaders::scene_machines_ps();
        g.front_ccw = true;
        g.cull = D3D12_CULL_MODE_BACK;
        auto mach = gpu::graphics_pipeline(dv, g, L"machines");
        if (!mach) return std::unexpected(mach.error());
        r->machines_ = std::move(*mach);
        g.cull = D3D12_CULL_MODE_NONE;
        auto mach2 = gpu::graphics_pipeline(dv, g, L"machines, double sided");
        if (!mach2) return std::unexpected(mach2.error());
        r->machines_double_ = std::move(*mach2);
        {
            // The glass: blended over what is behind, not in the depth buffer, nor in the outline pass or
            // what-is-where target.
            gpu::GraphicsDesc gl = g;
            gl.depth_write = false;
            gl.alpha_blend = true;
            gl.write_mask[1] = gl.write_mask[2] = 0;
            gl.cull = D3D12_CULL_MODE_BACK;
            auto glass = gpu::graphics_pipeline(dv, gl, L"machine glass");
            if (!glass) return std::unexpected(glass.error());
            r->glass_ = std::move(*glass);
            gl.cull = D3D12_CULL_MODE_NONE;
            auto glass2 = gpu::graphics_pipeline(dv, gl, L"machine glass, double sided");
            if (!glass2) return std::unexpected(glass2.error());
            r->glass_double_ = std::move(*glass2);
        }
        {
            // Fallen trees fading out: blended, and out of the depth buffer and the outlines, as the glass.
            gpu::GraphicsDesc gf = g;
            gf.vs = gpu::shaders::scene_rocks_vs();
            gf.ps = gpu::shaders::scene_rocks_ps();
            gf.depth_write = false;
            gf.alpha_blend = true;
            gf.write_mask[1] = gf.write_mask[2] = 0;
            gf.cull = D3D12_CULL_MODE_BACK;
            auto fading = gpu::graphics_pipeline(dv, gf, L"fading trees");
            if (!fading) return std::unexpected(fading.error());
            r->rocks_fading_ = std::move(*fading);
        }
        {
            // The tyre and track prints (traces.ts): blended over the ground, not in the depth buffer, nor in the
            // outline pass or what-is-where target; pulled towards the eye (polygonOffset -2, -4).
            gpu::GraphicsDesc gp = g;
            gp.vs = gpu::shaders::scene_prints_vs();
            gp.ps = gpu::shaders::scene_prints_ps();
            gp.depth_write = false;
            gp.alpha_blend = true;
            gp.write_mask[1] = gp.write_mask[2] = 0;
            gp.cull = D3D12_CULL_MODE_NONE;
            gp.depth_bias = 4;
            gp.slope_bias = 2;
            auto prints = gpu::graphics_pipeline(dv, gp, L"prints");
            if (!prints) return std::unexpected(prints.error());
            r->prints_ = std::move(*prints);
        }
        g.front_ccw = false;
        g.vs = gpu::shaders::scene_far_vs();
        g.ps = gpu::shaders::scene_ground_ps();
        auto land = gpu::graphics_pipeline(dv, g, L"far terrain");
        if (!land) return std::unexpected(land.error());
        r->far_ = std::move(*land);
        g.vs = gpu::shaders::scene_water_vs();
        g.ps = gpu::shaders::scene_water_ps();
        g.depth_write = false;
        g.alpha_blend = true;
        g.write_mask[2] = 0;  // the water is not in the outline pass
        auto water = gpu::graphics_pipeline(dv, g, L"water");
        if (!water) return std::unexpected(water.error());
        r->water_ = std::move(*water);
        g.vs = gpu::shaders::scene_far_vs();
        g.ps = gpu::shaders::scene_fall_ps();
        auto fall = gpu::graphics_pipeline(dv, g, L"waterfall");
        if (!fall) return std::unexpected(fall.error());
        r->fall_ = std::move(*fall);
        // Into the shadow map: depth only, nearer wins (not reversed), no pixel shader.
        gpu::GraphicsDesc s;
        s.root = g.root;
        s.targets = 0;
        s.depth_format = kDepth;
        s.depth_test = s.depth_write = true;
        s.depth_func = D3D12_COMPARISON_FUNC_LESS;
        s.vs = gpu::shaders::scene_ground_vs();
        auto gs = gpu::graphics_pipeline(dv, s, L"ground shadow");
        if (!gs) return std::unexpected(gs.error());
        r->ground_shadow_ = std::move(*gs);
        s.vs = gpu::shaders::scene_grains_vs();
        auto ss = gpu::graphics_pipeline(dv, s, L"grains shadow");
        if (!ss) return std::unexpected(ss.error());
        r->grains_shadow_ = std::move(*ss);
        s.vs = gpu::shaders::scene_trees_vs();
        auto ts = gpu::graphics_pipeline(dv, s, L"trees shadow");
        if (!ts) return std::unexpected(ts.error());
        r->trees_shadow_ = std::move(*ts);
        s.vs = gpu::shaders::scene_rocks_vs();
        auto rs = gpu::graphics_pipeline(dv, s, L"rocks shadow");
        if (!rs) return std::unexpected(rs.error());
        r->rocks_shadow_ = std::move(*rs);
        s.vs = gpu::shaders::scene_machines_vs();
        auto ms = gpu::graphics_pipeline(dv, s, L"machines shadow");
        if (!ms) return std::unexpected(ms.error());
        r->machines_shadow_ = std::move(*ms);
        auto comp = gpu::compute_pipeline(dv, gpu::shaders::composite_cs(), L"composite");
        if (!comp) return std::unexpected(comp.error());
        r->composite_ = std::move(*comp);
        auto ao = gpu::compute_pipeline(dv, gpu::shaders::post_ao_cs(), L"ambient obscurance");
        if (!ao) return std::unexpected(ao.error());
        r->ao_pass_ = std::move(*ao);
        auto glow = gpu::compute_pipeline(dv, r->ao_pass_.root.Get(), gpu::shaders::post_glow_cs(), L"glow");
        if (!glow) return std::unexpected(glow.error());
        r->glow_pass_ = std::move(*glow);
        auto fxaa = gpu::compute_pipeline(dv, r->ao_pass_.root.Get(), gpu::shaders::post_fxaa_cs(), L"smoothed edges");
        if (!fxaa) return std::unexpected(fxaa.error());
        r->fxaa_pass_ = std::move(*fxaa);
    }

    // ---- Targets and their descriptors.
    auto rtv = gpu::DescriptorHeap::create(dv, D3D12_DESCRIPTOR_HEAP_TYPE_RTV, 3, false);
    auto dsv = gpu::DescriptorHeap::create(dv, D3D12_DESCRIPTOR_HEAP_TYPE_DSV, 2, false);
    if (!rtv) return std::unexpected(rtv.error());
    if (!dsv) return std::unexpected(dsv.error());
    r->rtv_.emplace(std::move(*rtv));
    r->dsv_.emplace(std::move(*dsv));
    auto a = r->rtv_->alloc(), b2 = r->rtv_->alloc(), b3 = r->rtv_->alloc(), c = r->dsv_->alloc(), c2 = r->dsv_->alloc();
    auto s0 = srv.alloc(), s1 = srv.alloc(), s2 = srv.alloc(), s3 = srv.alloc(), s4 = srv.alloc();
    if (!a || !b2 || !b3 || !c || !c2 || !s0 || !s1 || !s2 || !s3 || !s4)
        return std::unexpected(gpu::Error{E_OUTOFMEMORY, "scene descriptors"});
    for (PostTex* t : {&r->ao_, &r->glow_a_, &r->glow_b_, &r->ldr_}) {
        auto rd = srv.alloc(), wr = srv.alloc();
        if (!rd || !wr) return std::unexpected(gpu::Error{E_OUTOFMEMORY, "post descriptors"});
        t->srv = *rd;
        t->uav = *wr;
    }
    r->normals_srv_ = *s3;
    r->depth_srv_ = *s4;
    r->hdr_srv_ = *s0;
    r->what_srv_ = *s1;
    r->shadow_srv_ = *s2;

    if (auto e = r->create_shadow_map(); !e) return std::unexpected(e.error());
    if (auto e = r->create_targets(w, h); !e) return std::unexpected(e.error());
    return r;
}

void Renderer::add_rock(std::vector<RockBound>& bounds, std::vector<float>& inst, uint32_t variant, double size, double x, double y, double z,
                        const scenery::Quat& q, const std::array<float, 3>& colour, float kind, float y0, float y1, float seen) {
    const auto m = scenery::compose(x, y, z, q, size);  // column-major
    RockInstance ri{};
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 4; ++col) ri.row[row][col] = m[size_t(col * 4 + row)];
    ri.r = colour[0];
    ri.g = colour[1];
    ri.b = colour[2];
    ri.kind = kind;
    ri.y0 = y0;
    ri.y1 = y1;
    ri.fade = 1 - seen;
    const float* f = reinterpret_cast<const float*>(&ri);
    inst.insert(inst.end(), f, f + kRockFloats);
    bounds.push_back({ri.row[0][3], ri.row[1][3], ri.row[2][3], float(rock_reach_[variant] * size), variant, seen});
}

std::vector<scenery::RockShape> Renderer::rock_shapes() const {
    std::vector<scenery::RockShape> out;
    if (!rock_pack_) return out;
    for (int v = 0; rock_pack_->geo.count("rock" + std::to_string(v)); ++v) {
        const auto& g = rock_pack_->geo.at("rock" + std::to_string(v));
        // (The browser's hulls have the colours for corners too: scenery::hull_source. The game's fit the rocks.)
        out.push_back({&g.position, mapgen::highland() ? g.position : scenery::hull_source(g.position, g.colour)});
    }
    return out;
}

/// A cut rock's faces as flat triangles, written once; none when there is no room for them.
const Renderer::Mesh* Renderer::cut_mesh(const scenery::Boulders::Item& it) {
    if (!cut_map_ || it.variant >= rock_tone_.size()) return nullptr;
    if (auto have = cut_meshes_.find(it.id); have != cut_meshes_.end()) {
        have->second.seen = cut_pass_;
        return &have->second.mesh;
    }
    uint32_t n = 0;
    for (const auto& c : it.solid->cells)
        for (const auto& f : c.f) n += uint32_t(f.v.size() - 2) * 3;
    for (auto& room : cut_free_) {
        if (room.count < n || room.from > rock_frame_) continue;
        const Mesh m{room.first, n};
        room.first += n;
        room.count -= n;
        float* at = cut_map_ + size_t(m.first) * 9;
        const auto& tone = rock_tone_[it.variant];
        uint32_t k = it.id * 7919u;
        for (const auto& c : it.solid->cells)
            for (const auto& f : c.f) {
                const auto nrm = c.plane(f).n;
                k = k * 1664525u + 1013904223u;
                const float shade = (f.fresh ? 1.16f : 1.f) * (0.93f + 0.14f * float(k >> 24) / 255.f);  // a fresh break is paler
                for (size_t i = 1; i + 1 < f.v.size(); ++i)
                    for (const uint16_t v : {f.v[0], f.v[i], f.v[i + 1]}) {
                        const auto& p = c.v[v];
                        const float out[9] = {float(p.x), float(p.y), float(p.z), tone[0] * shade, tone[1] * shade, tone[2] * shade, float(nrm.x), float(nrm.y), float(nrm.z)};
                        std::memcpy(at, out, sizeof out);
                        at += 9;
                    }
            }
        return &cut_meshes_.emplace(it.id, CutMesh{m, cut_pass_}).first->second.mesh;
    }
    return nullptr;
}

void Renderer::set_boulders(const std::vector<scenery::Boulders::Item>& items, const std::vector<float>& poses) {
    if (!rock_map_ || poses.size() < items.size() * 7) return;
    boulders_cpu_.clear();
    boulders_inst_cpu_.clear();
    cut_now_.clear();
    ++cut_pass_;
    std::erase_if(cut_free_, [](const CutFree& f) { return f.count == 0; });
    for (size_t i = 0; i < items.size(); ++i) {
        const float* p = &poses[i * 7];
        const auto& b = items[i];
        if (b.variant >= rock_reach_.size()) continue;
        if (const Mesh* m = b.solid ? cut_mesh(b) : nullptr) {
            add_rock(boulders_cpu_, boulders_inst_cpu_, b.variant, 1, p[0], p[1], p[2], scenery::Quat{p[3], p[4], p[5], p[6]}, b.colour);
            boulders_cpu_.back().r = float(b.solid->reach);
            boulders_cpu_.back().cut = int(cut_now_.size());
            cut_now_.push_back(*m);
            continue;
        }
        add_rock(boulders_cpu_, boulders_inst_cpu_, b.variant, b.size, p[0], p[1], p[2], scenery::Quat{p[3], p[4], p[5], p[6]}, b.colour);
    }
    // The meshes of those that are gone: free once no frame on its way draws them.
    for (auto it = cut_meshes_.begin(); it != cut_meshes_.end();) {
        if (it->second.seen == cut_pass_) { ++it; continue; }
        cut_free_.push_back({it->second.mesh.first, it->second.mesh.count, rock_frame_ + kFrames + 1});
        it = cut_meshes_.erase(it);
    }
    if (cut_free_.size() > 64) {  // stretches side by side become one
        std::sort(cut_free_.begin(), cut_free_.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        std::vector<CutFree> one;
        for (const auto& f : cut_free_) {
            if (!one.empty() && one.back().first + one.back().count == f.first) { one.back().count += f.count; one.back().from = std::max(one.back().from, f.from); }
            else one.push_back(f);
        }
        cut_free_ = std::move(one);
    }
    stats_.boulders = uint32_t(boulders_cpu_.size());
    stats_.cut_rocks = uint32_t(cut_now_.size());
    combine_rocks();
}

void Renderer::set_bedded_gone(const std::vector<uint8_t>& gone) {
    if (bedded_all_.empty()) { bedded_all_ = bedded_cpu_; bedded_all_inst_ = bedded_inst_cpu_; }
    if (gone.size() != bedded_all_.size()) return;
    bedded_cpu_.clear();
    bedded_inst_cpu_.clear();
    for (size_t k = 0; k < gone.size(); ++k) {
        if (gone[k]) continue;
        bedded_cpu_.push_back(bedded_all_[k]);
        const auto from = bedded_all_inst_.begin() + std::ptrdiff_t(k * kRockFloats);
        bedded_inst_cpu_.insert(bedded_inst_cpu_.end(), from, from + std::ptrdiff_t(kRockFloats));
    }
    stats_.rocks = uint32_t(bedded_cpu_.size());
    combine_rocks();
}

void Renderer::combine_rocks() {
    rocks_cpu_ = boulders_cpu_;
    rocks_cpu_.insert(rocks_cpu_.end(), bedded_cpu_.begin(), bedded_cpu_.end());
    rocks_cpu_.insert(rocks_cpu_.end(), forest_cpu_.begin(), forest_cpu_.end());
    rock_inst_cpu_ = boulders_inst_cpu_;
    rock_inst_cpu_.insert(rock_inst_cpu_.end(), bedded_inst_cpu_.begin(), bedded_inst_cpu_.end());
    rock_inst_cpu_.insert(rock_inst_cpu_.end(), forest_inst_cpu_.begin(), forest_inst_cpu_.end());
    rocks_moved_ = kFrames;
}

void Renderer::set_forest(scenery::Forest& forest) {
    if (!rock_map_ || tree_mesh_at_ == UINT32_MAX || forest.trees.size() != trees_cpu_.size()) return;
    for (size_t i = 0; i < trees_cpu_.size(); ++i) tree_gone_[i] = forest.state[i].fallen ? 1 : 0;
    forest_cpu_.clear();
    forest_inst_cpu_.clear();
    const auto poses = forest.read_piece_poses();
    for (size_t i = 0; i < forest.pieces.size(); ++i) {
        const auto& pc = forest.pieces[i];
        const auto& t = trees_cpu_[size_t(pc.tree)];
        const float* p = &poses[i * 7];
        const scenery::Quat q{p[3], p[4], p[5], p[6]};
        const float seen = float(forest.seen(pc.tree));
        const auto tint = hex(scenery::kTintHex[t.tint]);
        // trees.ts addPiece: the near model between y0 and y1, at the tree's scale.
        add_rock(forest_cpu_, forest_inst_cpu_, tree_mesh_at_ + uint32_t(t.species * 3 + t.variant), t.s, p[0], p[1], p[2], q,
                 {float(tint.r), float(tint.g), float(tint.b)}, 1.f, float(pc.y0), float(pc.y1), seen);
        // Its torn end grain: a face at either broken end, radius 0.97 of the trunk there, the foot's upside down.
        const int seed = int(t.x * 13.1 + t.z * 7.7 + pc.y0 * 31 + pc.y1 * 17);
        const auto& prof = forest.profile(t);
        for (const bool up : {false, true}) {
            if (up ? !pc.cap_high : !pc.cap_low) continue;
            const double y = up ? pc.y1 : pc.y0, rad = prof(y) * 0.97;
            three::Quat qr{q.x, q.y, q.z, q.w};
            three::Vec3 at{0, y * t.s, 0};
            at.apply_quaternion(qr);
            if (!up) qr.multiply(three::Quat{1, 0, 0, 0});  // rotation.x = PI
            add_rock(forest_cpu_, forest_inst_cpu_, cap_mesh_at_ + uint32_t(((seed + (up ? 1 : 0)) % 8 + 8) % 8), t.s * rad, p[0] + at.x,
                     p[1] + at.y, p[2] + at.z, scenery::Quat{qr.x, qr.y, qr.z, qr.w}, {1.f, 1.f, 1.f}, 2.f, -1e30f, 1e30f, seen);
        }
    }
    // Chips: in Chips.update's order (the newest first), every fourth bark, the rest pale wood; shrinking away.
    const auto pale = hex(0xe0c48f), bark = hex(0x4a3524);
    uint32_t n = 0;
    const auto& parts = forest.chips.parts;
    for (size_t k = parts.size(); k-- > 0; ++n) {
        const auto& c = parts[k];
        const auto& col = n % 4 == 0 ? bark : pale;
        add_rock(forest_cpu_, forest_inst_cpu_, chip_mesh_at_, c.s * std::min(1.0, c.life / 0.6), c.p.x, c.p.y, c.p.z,
                 scenery::quat_from_euler(c.r.x, c.r.y, c.r.z), {float(col.r), float(col.g), float(col.b)}, 3.f);
    }
    combine_rocks();
}

Renderer::~Renderer() {
    for (uint32_t s = 0; s < kFrames; ++s)
        if (up_map_[s]) up_[s].res->Unmap(0, nullptr);
    if (frame_map_) frame_buf_.res->Unmap(0, nullptr);
    if (machine_map_) machine_inst_.res->Unmap(0, nullptr);
    if (rock_map_) rock_inst_.res->Unmap(0, nullptr);
    if (cut_map_) cut_vb_.res->Unmap(0, nullptr);
    for (PostTex* t : {&ao_, &glow_a_, &glow_b_, &ldr_})
        for (const auto& s : {t->srv, t->uav})
            if (srv_ && s.index != UINT32_MAX) srv_->free(s.index);
    if (srv_ && hdr_srv_.index != UINT32_MAX) srv_->free(hdr_srv_.index);
    if (srv_ && what_srv_.index != UINT32_MAX) srv_->free(what_srv_.index);
    if (srv_ && shadow_srv_.index != UINT32_MAX) srv_->free(shadow_srv_.index);
    if (srv_ && normals_srv_.index != UINT32_MAX) srv_->free(normals_srv_.index);
    if (srv_ && depth_srv_.index != UINT32_MAX) srv_->free(depth_srv_.index);
}

// The sun's shadow map: written as depth, read as a float texture (its size from the GRAPHICS preset).
gpu::Result<> Renderer::create_shadow_map() {
    auto sm = dev_->texture2d(shadow_size_, shadow_size_, DXGI_FORMAT_R32_TYPELESS, D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL,
                          D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, L"sun shadow map");
    if (!sm) return std::unexpected(sm.error());
    shadow_ = std::move(*sm);
    D3D12_DEPTH_STENCIL_VIEW_DESC dd{};
    dd.Format = DXGI_FORMAT_D32_FLOAT;
    dd.ViewDimension = D3D12_DSV_DIMENSION_TEXTURE2D;
    dev_->raw()->CreateDepthStencilView(shadow_.get(), &dd, dsv_->at(1).cpu);
    D3D12_SHADER_RESOURCE_VIEW_DESC sd{};
    sd.Format = DXGI_FORMAT_R32_FLOAT;
    sd.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
    sd.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    sd.Texture2D.MipLevels = 1;
    dev_->raw()->CreateShaderResourceView(shadow_.get(), &sd, shadow_srv_.cpu);
    return {};
}

gpu::Result<> Renderer::set_shadow_size(uint32_t size) {
    size = std::clamp(size, 256u, 4096u);
    if (size == shadow_size_ && shadow_.res) return {};
    shadow_size_ = size;
    return create_shadow_map();
}

gpu::Result<> Renderer::set_scale(double scale) {
    scale = std::clamp(scale, 0.5, 1.0);
    if (std::abs(scale - scale_) < 1e-3) return {};
    scale_ = scale;
    return create_targets(out_w_, out_h_);
}

gpu::Result<> Renderer::create_targets(uint32_t w, uint32_t h) {
    auto& d = *dev_;
    auto* dv = d.raw();
    out_w_ = std::max(w, 1u);
    out_h_ = std::max(h, 1u);
    w_ = std::max(1u, uint32_t(std::lround(out_w_ * scale_)));
    h_ = std::max(1u, uint32_t(std::lround(out_h_ * scale_)));
    auto hdr = d.texture2d(w_, h_, kHdr, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET, D3D12_RESOURCE_STATE_RENDER_TARGET, L"scene colour (linear)");
    auto what = d.texture2d(w_, h_, kWhat, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET, D3D12_RESOURCE_STATE_RENDER_TARGET, L"scene contents");
    // Depth is read by the composite (the outlines): typeless, a depth view and a float view.
    auto depth = d.texture2d(w_, h_, DXGI_FORMAT_R32_TYPELESS, D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL,
                             D3D12_RESOURCE_STATE_DEPTH_WRITE, L"scene depth");
    auto normals = d.texture2d(w_, h_, kNormal, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET, D3D12_RESOURCE_STATE_RENDER_TARGET,
                               L"scene normals and outline flags");
    if (!normals) return std::unexpected(normals.error());
    normals_ = std::move(*normals);
    if (!hdr) return std::unexpected(hdr.error());
    if (!what) return std::unexpected(what.error());
    if (!depth) return std::unexpected(depth.error());
    hdr_ = std::move(*hdr);
    what_ = std::move(*what);
    depth_ = std::move(*depth);
    dv->CreateRenderTargetView(hdr_.get(), nullptr, rtv_->at(0).cpu);
    dv->CreateRenderTargetView(what_.get(), nullptr, rtv_->at(1).cpu);
    dv->CreateRenderTargetView(normals_.get(), nullptr, rtv_->at(2).cpu);
    D3D12_DEPTH_STENCIL_VIEW_DESC dsd{};
    dsd.Format = kDepth;
    dsd.ViewDimension = D3D12_DSV_DIMENSION_TEXTURE2D;
    dv->CreateDepthStencilView(depth_.get(), &dsd, dsv_->at(0).cpu);
    auto srv_of = [&](gpu::Resource& t, DXGI_FORMAT f, const gpu::DescriptorHeap::Slot& s) {
        D3D12_SHADER_RESOURCE_VIEW_DESC sd{};
        sd.Format = f;
        sd.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
        sd.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        sd.Texture2D.MipLevels = 1;
        dv->CreateShaderResourceView(t.get(), &sd, s.cpu);
    };
    srv_of(hdr_, kHdr, hdr_srv_);
    srv_of(what_, kWhat, what_srv_);
    srv_of(normals_, kNormal, normals_srv_);
    srv_of(depth_, DXGI_FORMAT_R32_FLOAT, depth_srv_);
    auto post = [&](PostTex& t, uint32_t pw, uint32_t ph, DXGI_FORMAT f, const wchar_t* name) -> gpu::Result<> {
        t.w = std::max(pw, 1u);
        t.h = std::max(ph, 1u);
        auto r = d.texture2d(t.w, t.h, f, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, name);
        if (!r) return std::unexpected(r.error());
        t.tex = std::move(*r);
        srv_of(t.tex, f, t.srv);
        dv->CreateUnorderedAccessView(t.tex.get(), nullptr, nullptr, t.uav.cpu);
        return {};
    };
    if (auto r = post(ao_, (w_ + 1) / 2, (h_ + 1) / 2, DXGI_FORMAT_R16G16_FLOAT, L"ambient obscurance"); !r) return r;
    if (auto r = post(glow_a_, w_ / 8, h_ / 8, DXGI_FORMAT_R16G16B16A16_FLOAT, L"glow"); !r) return r;
    if (auto r = post(glow_b_, w_ / 8, h_ / 8, DXGI_FORMAT_R16G16B16A16_FLOAT, L"glow, blurred across"); !r) return r;
    if (auto r = post(ldr_, out_w_, out_h_, DXGI_FORMAT_R8G8B8A8_UNORM, L"picture before smoothing"); !r) return r;
    return {};
}

gpu::Result<> Renderer::resize(uint32_t w, uint32_t h) { return create_targets(w, h); }

void Renderer::chunk_bounds(int x0, int z0, int x1, int z1) {
    const auto& t = world_.terrain();
    const int c0x = std::max(0, x0 / render::kChunkCells), c1x = std::min(kChunks - 1, x1 / render::kChunkCells);
    const int c0z = std::max(0, z0 / render::kChunkCells), c1z = std::min(kChunks - 1, z1 / render::kChunkCells);
    for (int cz = c0z; cz <= c1z; ++cz)
        for (int cx = c0x; cx <= c1x; ++cx) {
            float lo = 1e30f, hi = -1e30f;
            for (int iz = cz * render::kChunkCells; iz <= (cz + 1) * render::kChunkCells; ++iz)
                for (int ix = cx * render::kChunkCells; ix <= (cx + 1) * render::kChunkCells; ++ix) {
                    const float y = float(t.height(size_t(iz) * Terrain::V + size_t(ix)));
                    lo = std::min(lo, y);
                    hi = std::max(hi, y);
                }
            chunk_y_[size_t(cz) * kChunks + size_t(cx)] = {lo, hi};
        }
}

gpu::Result<> Renderer::upload_colours(ID3D12GraphicsCommandList* cl, uint32_t slot, int x0, int z0, int x1, int z1) {
    constexpr int V = Terrain::V;
    const uint64_t w = uint64_t(x1 - x0 + 1), rows = uint64_t(z1 - z0 + 1), bytes = w * rows * 8;
    if (up_size_[slot] < bytes) {
        // This slot's previous frame is done (FrameRing::begin waited): free to replace.
        if (up_map_[slot]) up_[slot].res->Unmap(0, nullptr);
        up_map_[slot] = nullptr;
        const uint64_t size = std::max<uint64_t>(bytes, 1u << 20);
        auto b = dev_->buffer(size, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, L"ground colours rect upload");
        if (!b) return std::unexpected(b.error());
        up_[slot] = std::move(*b);
        D3D12_RANGE none{0, 0};
        if (auto c = gpu::check(up_[slot].res->Map(0, &none, &up_map_[slot]), "Map ground colours rect upload"); !c) return c;
        up_size_[slot] = size;
    }
    auto* dst = static_cast<uint8_t*>(up_map_[slot]);
    const auto* src = colours_cpu_->data();
    colours_.transition(cl, D3D12_RESOURCE_STATE_COPY_DEST);
    if (w == uint64_t(V)) {
        std::memcpy(dst, src + uint64_t(z0) * V, bytes);
        cl->CopyBufferRegion(colours_.get(), uint64_t(z0) * V * 8, up_[slot].get(), 0, bytes);
    } else {
        for (uint64_t z = 0; z < rows; ++z) {
            const uint64_t at = (uint64_t(z0) + z) * V + uint64_t(x0);
            std::memcpy(dst + z * w * 8, src + at, w * 8);
            cl->CopyBufferRegion(colours_.get(), at * 8, up_[slot].get(), z * w * 8, w * 8);
        }
    }
    stats_.uploaded_bytes += bytes;
    return {};
}

gpu::Result<> Renderer::record(ID3D12GraphicsCommandList* cl, uint32_t slot, gpu::GpuTimer& timer, gpu::WorldGpu& wg,
                               const std::optional<std::array<int, 4>>& changed, const View& v, gpu::Resource& out,
                               D3D12_GPU_DESCRIPTOR_HANDLE out_uav) {
    ZoneScopedN("Renderer record");
    using T = Terrain;
    // ---- Colours: a vertex's colour reads the ground up to 6 vertices away (its occlusion), and one more for
    // the slope; the changed rectangle (already 3 wider than the edit) is widened by 7.
    stats_.colour_ms = 0;
    if (changed) {
        const auto t0 = std::chrono::steady_clock::now();
        const int x0 = std::max((*changed)[0] - 7, 0), z0 = std::max((*changed)[1] - 7, 0);
        const int x1 = std::min((*changed)[2] + 7, T::V - 1), z1 = std::min((*changed)[3] + 7, T::V - 1);
        if (x0 <= x1 && z0 <= z1) {
            colours_cpu_->build(world_.terrain(), x0, z0, x1, z1, jobs_);
            stats_.recoloured += uint64_t(x1 - x0 + 1) * uint64_t(z1 - z0 + 1);
            if (auto r = upload_colours(cl, slot, x0, z0, x1, z1); !r) return r;
            chunk_bounds(x0, z0, x1, z1);
        }
        stats_.colour_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    }

    // ---- The machines where they are now, into this frame's region (its previous frame is done).
    // The moving meshes (track belts) whose vertices changed since this frame's region was written.
    if (dyn_map_)
        for (auto& dm : dyn_)
            if (dm.written[slot] != dm.mesh->version) write_dyn(slot, dm);
    if (machines_moved_ > 0 && machine_map_) {
        ZoneScopedN("Machine instances");
        const auto draws = fleet_->draws();
        if (draws.size() == stats_.machine_instances)
            write_machine_instances(draws, machine_map_ + size_t(slot) * machine_room_ * kMachineFloats);
        --machines_moved_;
    }

    // ---- The props and the crops where they are now, into this frame's regions.
    for (InstanceSet* set : {&props_set_, &crops_set_, &cover_set_})
        if (set->moved > 0 && set->map) {
            std::memcpy(set->map + size_t(slot) * set->count * kMachineFloats, set->cpu.data(), set->cpu.size() * 4);
            --set->moved;
        }

    // ---- The prints: what changed in the strips since the last frame, into every region; this frame's into its own.
    if (traces_ && prints_map_) {
        ZoneScopedN("Prints");
        constexpr int CAP = machines::traces_detail::CAP, VPS = machines::traces_detail::VPS;
        stats_.print_segments = 0;
        for (int k = 0; k < 2; ++k) {
            auto& st = traces_->strips[size_t(k)];
            stats_.print_segments += uint32_t(st.count);
            if (st.dirty_hi >= 0)
                for (auto& d : prints_dirty_) {
                    d[size_t(k) * 2] = std::min(d[size_t(k) * 2], st.dirty_lo);
                    d[size_t(k) * 2 + 1] = std::max(d[size_t(k) * 2 + 1], st.dirty_hi);
                }
            st.dirty_lo = CAP;
            st.dirty_hi = -1;
            auto& d = prints_dirty_[slot];
            const int lo = d[size_t(k) * 2], hi = d[size_t(k) * 2 + 1];
            for (int s = lo; s <= hi; ++s)
                for (int j = 0; j < VPS; ++j) {
                    const size_t vi = size_t(s * VPS + j);
                    float* o = prints_map_ + ((size_t(slot) * 2 + size_t(k)) * CAP * VPS + vi) * 9;
                    o[0] = st.pos[vi * 3];
                    o[1] = st.pos[vi * 3 + 1];
                    o[2] = st.pos[vi * 3 + 2];
                    o[3] = st.uv[vi * 2];
                    o[4] = st.uv[vi * 2 + 1];
                    o[5] = st.born[vi];
                    o[6] = o[7] = o[8] = 0;
                }
            d[size_t(k) * 2] = CAP;
            d[size_t(k) * 2 + 1] = -1;
        }
    }

    // ---- The rocks (the boulders where they are now), into this frame's region.
    ++rock_frame_;
    if (rocks_moved_ > 0 && rock_map_) {
        const size_t n = std::min<size_t>(rock_inst_cpu_.size(), size_t(kRockMax) * kRockFloats);
        std::memcpy(rock_map_ + size_t(slot) * kRockMax * kRockFloats, rock_inst_cpu_.data(), n * 4);
        --rocks_moved_;
    }

    // ---- This frame's constants and chunk list.
    uint8_t* region = frame_map_ + size_t(slot) * kSlotBytes;
    const auto& c = v.camera;
    const auto m = c.view_proj();
    const render::Vec3 sun_offset{-55, 48, 38};  // SUN_OFFSET (main.ts): the sun follows the camera's target
    // The shadow box moves by whole texels of its map, so the shadows' edges do not crawl as the camera follows.
    render::Vec3 box = v.lod_centre;
    {
        const auto l = render::normalize(sun_offset), side = render::normalize(render::cross(render::Vec3{0, 1, 0}, l)), top = render::cross(l, side);
        const double texel = 2 * kShadowHalf / double(shadow_size_);
        auto along = [&](const render::Vec3& a) { return box.x * a.x + box.y * a.y + box.z * a.z; };
        const double s = along(side), t = along(top);
        box = box + side * (std::round(s / texel) * texel - s) + top * (std::round(t / texel) * texel - t);
    }
    const auto lm = render::light_view_proj(box + sun_offset, box, kShadowHalf, kShadowNear, kShadowFar);
    {
        const auto sun = render::normalize(sun_offset);  // and the sky's sunDir
        FrameConstants k{};
        std::memcpy(k.view_proj, m.m.data(), sizeof k.view_proj);
        k.eye = f3(c.eye);
        k.time = float(v.time);
        k.cam_right = f3(c.right);
        k.tan_half = float(c.tan_half());
        k.cam_up = f3(c.up);
        k.aspect = float(c.aspect);
        k.cam_forward = f3(c.forward);
        k.cell = float(T::CELL);
        k.sun_dir = f3(sun);
        k.half_extent = float(T::HALF);
        k.sky_top = f3(hex(0x336bbd));
        k.sky_horizon = f3(hex(0xcfdee8));
        k.fog_colour = f3(hex(0xc9d9e3));
        k.fog_near = 80;
        k.fog_far = 950;
        k.hemi_sky = f3(hex(0xb9d3f2));
        k.hemi_ground = f3(hex(0x6a6744));
        k.hemi_intensity = 1.0f;
        k.sun_colour = f3(hex(0xffe7c2));
        k.sun_intensity = 3.5f;
        k.verts = uint32_t(T::V);
        k.grain_r = v.grain_r;
        k.chunks = uint32_t(kChunks);
        k.n_grains = v.n_grains;
        k.contour_on = v.contours ? 1.f : 0.f;
        k.contour_step = float(v.contour_step);  // the menu's spacing (1 m by default)
        std::memcpy(k.light_view_proj, lm.m.data(), sizeof k.light_view_proj);
        k.shadow_on = v.shadows ? 1.f : 0.f;
        k.shadow_texel = 1.f / float(shadow_size_);
        k.asphalt_on = mapgen::highland() ? 1.f : 0.f;
        std::memcpy(region, &k, sizeof k);
        std::memcpy(k.view_proj, lm.m.data(), sizeof k.view_proj);  // the shadow pass draws from the sun
        std::memcpy(region + kLightAt, &k, sizeof k);
    }
    std::array<uint32_t, 4> first{}, shadow_first{}, shadow_count{};
    {
        std::array<std::vector<uint32_t>, 4> by_lod, shadow_lod;
        const render::Frustum fr(m), lfr(lm);
        const double span = render::kChunkCells * T::CELL;
        stats_.culled = 0;
        for (int cz = 0; cz < kChunks; ++cz)
            for (int cx = 0; cx < kChunks; ++cx) {
                const auto& y = chunk_y_[size_t(cz) * kChunks + size_t(cx)];
                // Skirts hang up to 7.8 m below; water stands a few metres above at most.
                const render::Vec3 lo{-T::HALF + cx * span, double(y[0]) - 8, -T::HALF + cz * span};
                const render::Vec3 hi{lo.x + span, double(y[1]) + 4, lo.z + span};
                // Casters at the main view's level of detail, so the ground shades itself as it is drawn.
                const auto lod = size_t(render::chunk_lod(cx, cz, v.lod_centre.x, v.lod_centre.z, T::CELL, T::HALF));
                if (v.shadows && lfr.overlaps(lo, hi)) shadow_lod[lod].push_back(uint32_t(cz * kChunks + cx));
                if (!fr.overlaps(lo, hi)) {
                    ++stats_.culled;
                    continue;
                }
                by_lod[lod].push_back(uint32_t(cz * kChunks + cx));
            }
        auto* slist = reinterpret_cast<uint32_t*>(region + kShadowListAt);
        uint32_t sat = 0;
        for (size_t lod = 0; lod < 4; ++lod) {
            shadow_first[lod] = sat;
            shadow_count[lod] = uint32_t(shadow_lod[lod].size());
            std::memcpy(slist + sat, shadow_lod[lod].data(), shadow_lod[lod].size() * 4);
            sat += shadow_count[lod];
        }
        stats_.shadow_chunks = sat;
        auto* list = reinterpret_cast<uint32_t*>(region + kListAt);
        uint32_t at = 0;
        stats_.triangles = 0;
        for (size_t lod = 0; lod < 4; ++lod) {
            first[lod] = at;
            std::memcpy(list + at, by_lod[lod].data(), by_lod[lod].size() * 4);
            at += uint32_t(by_lod[lod].size());
            stats_.chunks[lod] = uint32_t(by_lod[lod].size());
            stats_.triangles += uint64_t(by_lod[lod].size()) * (index_count_[lod] / 3);
        }
    }
    // ---- Trees: tiers round the camera's target (Forest.relod), crowns between the camera and the target left
    // out (Forest.unblock), those outside the picture skipped; the nearest tier also into the shadow map.
    struct TreeDraw {
        Mesh mesh;
        uint32_t first, count, receive;
    };
    std::vector<TreeDraw> tree_draws, shadow_draws, rock_draws, rock_shadow_draws, fading_draws, cut_draws, cut_shadow_draws;
    uint32_t list_at = 0, shadow_list_at = 0;  // entries used in the two lists
    stats_.trees_drawn = {};
    stats_.trees_shadow = stats_.trees_hidden = stats_.tree_draws = 0;
    stats_.rocks_drawn = stats_.rocks_shadow = 0;
    if (!trees_cpu_.empty()) {
        const render::Frustum fr(m), lfr(lm);
        const auto view = v.lod_centre, cam = c.eye;
        const double dx = view.x - cam.x, dy = view.y - cam.y, dz = view.z - cam.z, len2 = dx * dx + dy * dy + dz * dz;
        std::array<std::vector<uint32_t>, 36> main_g;  // [species][variant][tier]
        std::array<std::vector<uint32_t>, 9> shadow_g;
        for (uint32_t i = 0; i < trees_cpu_.size(); ++i) {
            if (!tree_gone_.empty() && tree_gone_[i]) continue;  // fallen: its pieces stand in for it
            const auto& t = trees_cpu_[i];
            const auto& d = dims_[t.species];
            const int tier = scenery::tree_tier(t, view.x, view.z, v.tree_shadows);
            if (tier < 2 && len2 > 0) {
                const double px = t.x - cam.x, py = t.base + d.crownY * t.s - cam.y, pz = t.z - cam.z;
                const double u = (px * dx + py * dy + pz * dz) / len2;
                if (u >= -0.05 && u <= 0.9) {
                    const double qx = px - dx * u, qy = py - dy * u, qz = pz - dz * u, rr = d.crownR * t.s + 1.0;
                    if (qx * qx + qz * qz < rr * rr && std::fabs(qy) < d.crownH * t.s * 0.5 + 1.5) {
                        ++stats_.trees_hidden;
                        continue;
                    }
                }
            }
            const double rad = std::max(d.crownR, d.trunkR) * t.s * 1.3;
            const render::Vec3 lo{t.x - rad, t.base - 0.5, t.z - rad}, hi{t.x + rad, t.base + d.top * t.s + 0.5, t.z + rad};
            const size_t k = size_t(t.species) * 3 + t.variant;
            if (tier == 0 && v.shadows && lfr.overlaps(lo, hi)) shadow_g[k].push_back(i);
            if (fr.overlaps(lo, hi)) main_g[k * 4 + size_t(tier)].push_back(i);
        }
        auto write = [&](uint32_t at_bytes, auto& groups, int tiers, std::vector<TreeDraw>& draws, uint32_t& at) {
            auto* list = reinterpret_cast<uint32_t*>(region + at_bytes);
            for (size_t g = 0; g < groups.size(); ++g) {
                const uint32_t n = std::min<uint32_t>(uint32_t(groups[g].size()), kTreeListBytes / 4 - at);
                if (!n) continue;
                std::memcpy(list + at, groups[g].data(), n * 4);
                const size_t k = g / size_t(tiers);
                const int tier = tiers == 4 ? int(g % 4) : 0;
                const int lod = tier <= 1 ? 0 : tier - 1;  // detailed, far, coarsest
                draws.push_back({meshes_[k / 3][k % 3][size_t(lod)], at, n, tier < 3 ? 1u : 0u});
                if (tiers == 4) stats_.trees_drawn[size_t(tier)] += n;
                else stats_.trees_shadow += n;
                at += n;
            }
        };
        write(kTreeListAt, main_g, 4, tree_draws, list_at);
        write(kTreeShadowListAt, shadow_g, 1, shadow_draws, shadow_list_at);
        stats_.tree_draws = uint32_t(tree_draws.size() + shadow_draws.size());
    }
    // ---- Rocks: those in the picture, by shape, after the trees in the same lists; those in the sun's box cast.
    if (!rocks_cpu_.empty()) {
        const render::Frustum fr(m), lfr(lm);
        std::vector<uint32_t> cut_g, cut_shadow_g;
        std::vector<std::vector<uint32_t>> main_g(rock_meshes_.size()), shadow_g(rock_meshes_.size()), fading_g(rock_meshes_.size());
        for (uint32_t i = 0; i < std::min<uint32_t>(uint32_t(rocks_cpu_.size()), kRockMax); ++i) {
            const auto& k = rocks_cpu_[i];
            const render::Vec3 lo{double(k.x - k.r), double(k.y - k.r), double(k.z - k.r)}, hi{double(k.x + k.r), double(k.y + k.r), double(k.z + k.r)};
            if (k.cut >= 0) {
                if (v.shadows && lfr.overlaps(lo, hi)) cut_shadow_g.push_back(i);
                if (fr.overlaps(lo, hi)) cut_g.push_back(i);
                continue;
            }
            if (v.shadows && k.seen > 0.5f && lfr.overlaps(lo, hi)) shadow_g[k.variant].push_back(i);
            if (fr.overlaps(lo, hi)) (k.seen < 1 ? fading_g : main_g)[k.variant].push_back(i);
        }
        auto write = [&](uint32_t at_bytes, const std::vector<std::vector<uint32_t>>& groups, std::vector<TreeDraw>& draws, uint32_t& at,
                         uint32_t& count) {
            auto* list = reinterpret_cast<uint32_t*>(region + at_bytes);
            for (size_t g = 0; g < groups.size(); ++g) {
                const uint32_t n = std::min<uint32_t>(uint32_t(groups[g].size()), kTreeListBytes / 4 - at);
                if (!n) continue;
                std::memcpy(list + at, groups[g].data(), n * 4);
                draws.push_back({rock_meshes_[g], at, n, 1});
                count += n;
                at += n;
            }
        };
        write(kTreeListAt, main_g, rock_draws, list_at, stats_.rocks_drawn);
        write(kTreeListAt, fading_g, fading_draws, list_at, stats_.rocks_drawn);
        write(kTreeShadowListAt, shadow_g, rock_shadow_draws, shadow_list_at, stats_.rocks_shadow);
        // Those the breaker cut: a mesh each.
        auto write_cut = [&](uint32_t at_bytes, const std::vector<uint32_t>& which, std::vector<TreeDraw>& draws, uint32_t& at, uint32_t& count) {
            auto* list = reinterpret_cast<uint32_t*>(region + at_bytes);
            for (const uint32_t i : which) {
                if (at >= kTreeListBytes / 4) return;
                list[at] = i;
                draws.push_back({cut_now_[size_t(rocks_cpu_[i].cut)], at, 1, 1});
                ++count;
                ++at;
            }
        };
        write_cut(kTreeListAt, cut_g, cut_draws, list_at, stats_.rocks_drawn);
        write_cut(kTreeShadowListAt, cut_shadow_g, cut_shadow_draws, shadow_list_at, stats_.rocks_shadow);
    }
    const D3D12_GPU_VIRTUAL_ADDRESS base = frame_buf_.res->GetGPUVirtualAddress() + uint64_t(slot) * kSlotBytes;
    const uint64_t rock_region = uint64_t(slot) * kRockMax * sizeof(RockInstance);
    auto draw_models = [&](const gpu::Pipeline& p, const std::vector<TreeDraw>& draws, uint32_t list_bytes, const gpu::Resource& inst,
                           uint64_t offset = 0) {
        if (draws.empty()) return;
        cl->SetPipelineState(p.pso.Get());
        cl->SetGraphicsRootShaderResourceView(kTreeList, base + list_bytes);
        cl->SetGraphicsRootShaderResourceView(kTrees, inst.res->GetGPUVirtualAddress() + offset);
        for (const auto& dr : draws) {
            const DrawConstants dc{dr.first, dr.mesh.first, 1, dr.receive};  // the mesh's first vertex in place of the step
            cl->SetGraphicsRoot32BitConstants(kDraw, 4, &dc, 0);
            cl->DrawInstanced(dr.mesh.count, dr.count, 0, 0);
        }
    };
    auto draw_cut = [&](const gpu::Pipeline& p, const std::vector<TreeDraw>& draws, uint32_t list_bytes) {
        if (draws.empty()) return;
        cl->SetGraphicsRootShaderResourceView(kModel, cut_vb_.res->GetGPUVirtualAddress());
        draw_models(p, draws, list_bytes, rock_inst_, rock_region);
        cl->SetGraphicsRootShaderResourceView(kModel, model_vb_.res ? model_vb_.res->GetGPUVirtualAddress() : cut_vb_.res->GetGPUVirtualAddress());
    };

    // Machines: every placement drawn (a few hundred); the casters into the shadow map. Opaque first, the
    // glass after the grains.
    stats_.machine_draws = stats_.machine_shadow_draws = 0;
    // main.ts machineShadows: machines farther than the preset's distance from the view's centre cast none.
    std::vector<char> casts;
    if (fleet_) {
        const double r2 = v.machine_shadows * v.machine_shadows;
        for (const auto& p : fleet_->placed) {
            const double dx = p.root.e[12] - v.lod_centre.x, dz = p.root.e[14] - v.lod_centre.z;
            casts.push_back(dx * dx + dz * dz < r2);
        }
    }
    auto draw_machines = [&](bool shadow, bool glass) {
        if (machine_draws_.empty()) return;
        cl->SetGraphicsRootShaderResourceView(kTrees, machine_inst_.res->GetGPUVirtualAddress() + machine_region(slot));
        const gpu::Pipeline* set = nullptr;
        for (const auto& md : machine_draws_) {
            if (shadow ? !md.cast : (md.pass >= 2) != glass) continue;
            if (shadow && md.placed >= 0 && size_t(md.placed) < casts.size() && !casts[size_t(md.placed)]) continue;
            const gpu::Pipeline* p = shadow ? &machines_shadow_ : md.pass == 0 ? &machines_ : md.pass == 1 ? &machines_double_ : md.pass == 2 ? &glass_ : &glass_double_;
            if (p != set) cl->SetPipelineState((set = p)->pso.Get());
            const DrawConstants dc{md.first, md.mesh.first, 1, 0};
            cl->SetGraphicsRoot32BitConstants(kDraw, 4, &dc, 0);
            if (md.dyn >= 0) cl->SetGraphicsRootShaderResourceView(kModel, dyn_vb_.res->GetGPUVirtualAddress() + uint64_t(slot) * dyn_room_ * 9 * 4);
            cl->DrawInstanced(md.mesh.count, md.count, 0, 0);
            if (md.dyn >= 0) cl->SetGraphicsRootShaderResourceView(kModel, model_vb_.res ? model_vb_.res->GetGPUVirtualAddress() : dyn_vb_.res->GetGPUVirtualAddress());
            ++(shadow ? stats_.machine_shadow_draws : stats_.machine_draws);
        }
    };

    // Props and crops: their own vertex buffer and instance sets, drawn as the machines are.
    stats_.prop_draws = 0;
    auto draw_props = [&](bool shadow) {
        if (!props_vb_.res) return;
        cl->SetGraphicsRootShaderResourceView(kModel, props_vb_.res->GetGPUVirtualAddress());
        const gpu::Pipeline* set_p = nullptr;
        for (const InstanceSet* set : {&props_set_, &crops_set_, &cover_set_}) {
            if (!set->count || !set->buf.res) continue;
            cl->SetGraphicsRootShaderResourceView(kTrees, set->buf.res->GetGPUVirtualAddress() + set->region(slot));
            for (const auto& md : set->draws) {
                if ((shadow && !md.cast) || !md.count) continue;
                const gpu::Pipeline* p = shadow ? &machines_shadow_ : md.pass == 0 ? &machines_ : &machines_double_;
                if (p != set_p) cl->SetPipelineState((set_p = p)->pso.Get());
                const DrawConstants dc{md.first, md.mesh.first, 1, 0};
                cl->SetGraphicsRoot32BitConstants(kDraw, 4, &dc, 0);
                cl->DrawInstanced(md.mesh.count, md.count, 0, 0);
                ++stats_.prop_draws;
            }
        }
        cl->SetGraphicsRootShaderResourceView(kModel, model_vb_.res ? model_vb_.res->GetGPUVirtualAddress() : props_vb_.res->GetGPUVirtualAddress());
    };

    // ---- The scene.
    gpu::Marker mk(cl, L"Scene");
    timer.begin(cl, slot, "scene");
    auto gr = wg.ground();
    gpu::Resource* reads[6] = {gr.rock, gr.soil, gr.loose, &wg.water().state(), &wg.water().flux(), &wg.water().bed()};
    D3D12_RESOURCE_STATES was[6];
    for (int k = 0; k < 6; ++k) {
        was[k] = reads[k]->state;
        reads[k]->transition(cl, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    }
    colours_.transition(cl, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    cl->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    cl->SetGraphicsRootSignature(sky_.root.Get());
    cl->SetGraphicsRootShaderResourceView(kRock, gr.rock->res->GetGPUVirtualAddress());
    cl->SetGraphicsRootShaderResourceView(kSoil, gr.soil->res->GetGPUVirtualAddress());
    cl->SetGraphicsRootShaderResourceView(kLoose, gr.loose->res->GetGPUVirtualAddress());
    cl->SetGraphicsRootShaderResourceView(kColours, colours_.res->GetGPUVirtualAddress());
    cl->SetGraphicsRootShaderResourceView(kWater, wg.water().state().res->GetGPUVirtualAddress());
    cl->SetGraphicsRootShaderResourceView(kFlux, wg.water().flux().res->GetGPUVirtualAddress());
    cl->SetGraphicsRootShaderResourceView(kBed, wg.water().bed().res->GetGPUVirtualAddress());
    // With no grains, any valid address will do: the grain pass draws nothing. So for missing trees.
    cl->SetGraphicsRootShaderResourceView(kGrains, v.grains ? v.grains : base);
    cl->SetGraphicsRootShaderResourceView(kModel, model_vb_.res ? model_vb_.res->GetGPUVirtualAddress() : base);
    cl->SetGraphicsRootShaderResourceView(kTrees, tree_inst_.res ? tree_inst_.res->GetGPUVirtualAddress() : base);
    cl->SetGraphicsRootShaderResourceView(kTreeList, base + kTreeListAt);
    cl->SetGraphicsRootShaderResourceView(kFar, far_vb_.res ? far_vb_.res->GetGPUVirtualAddress() : base);
    auto chunks = [&](const gpu::Pipeline& p, uint32_t kind, const std::array<uint32_t, 4>& at, const std::array<uint32_t, 4>& n) {
        cl->SetPipelineState(p.pso.Get());
        for (size_t lod = 0; lod < 4; ++lod) {
            if (!n[lod]) continue;
            const uint32_t step = uint32_t(render::kLodSteps[lod]);
            const DrawConstants dc{at[lod], step, uint32_t(render::kChunkCells) / step, kind};
            cl->SetGraphicsRoot32BitConstants(kDraw, 4, &dc, 0);
            D3D12_INDEX_BUFFER_VIEW ib{index_[lod].res->GetGPUVirtualAddress(), index_count_[lod] * 2, DXGI_FORMAT_R16_UINT};
            cl->IASetIndexBuffer(&ib);
            cl->DrawIndexedInstanced(index_count_[lod], n[lod], 0, 0, 0);
        }
    };

    // ---- The sun's shadow map: the ground's chunks and the grains, as depth seen from the sun.
    {
        gpu::Marker ms(cl, L"Shadow map");
        shadow_.transition(cl, D3D12_RESOURCE_STATE_DEPTH_WRITE);
        const auto sdsv = dsv_->at(1).cpu;
        cl->OMSetRenderTargets(0, nullptr, FALSE, &sdsv);
        cl->ClearDepthStencilView(sdsv, D3D12_CLEAR_FLAG_DEPTH, 1.f, 0, 0, nullptr);
        if (v.shadows) {
            D3D12_VIEWPORT svp{0, 0, float(shadow_size_), float(shadow_size_), 0, 1};
            D3D12_RECT ssc{0, 0, LONG(shadow_size_), LONG(shadow_size_)};
            cl->RSSetViewports(1, &svp);
            cl->RSSetScissorRects(1, &ssc);
            cl->SetGraphicsRootConstantBufferView(kCbv, base + kLightAt);
            cl->SetGraphicsRootShaderResourceView(kList, base + kShadowListAt);
            chunks(ground_shadow_, 1, shadow_first, shadow_count);
            draw_models(trees_shadow_, shadow_draws, kTreeShadowListAt, tree_inst_);
            draw_models(rocks_shadow_, rock_shadow_draws, kTreeShadowListAt, rock_inst_, rock_region);
            draw_cut(rocks_shadow_, cut_shadow_draws, kTreeShadowListAt);
            draw_machines(true, false);
            draw_props(true);
            if (v.n_grains) {
                cl->SetPipelineState(grains_shadow_.pso.Get());
                cl->DrawInstanced(24, v.n_grains, 0, 0);
            }
        }
        shadow_.transition(cl, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
    }

    hdr_.transition(cl, D3D12_RESOURCE_STATE_RENDER_TARGET);
    what_.transition(cl, D3D12_RESOURCE_STATE_RENDER_TARGET);
    normals_.transition(cl, D3D12_RESOURCE_STATE_RENDER_TARGET);
    depth_.transition(cl, D3D12_RESOURCE_STATE_DEPTH_WRITE);
    const D3D12_CPU_DESCRIPTOR_HANDLE rtvs[3] = {rtv_->at(0).cpu, rtv_->at(1).cpu, rtv_->at(2).cpu};
    const auto dsv = dsv_->at(0).cpu;
    cl->OMSetRenderTargets(3, rtvs, FALSE, &dsv);
    cl->ClearDepthStencilView(dsv, D3D12_CLEAR_FLAG_DEPTH, 0.f, 0, 0, nullptr);  // reversed: 0 is far
    const float clear0[4] = {0, 0, 0, 0};
    cl->ClearRenderTargetView(rtvs[2], clear0, 0, nullptr);
    D3D12_VIEWPORT vp{0, 0, float(w_), float(h_), 0, 1};
    D3D12_RECT sc{0, 0, LONG(w_), LONG(h_)};
    cl->RSSetViewports(1, &vp);
    cl->RSSetScissorRects(1, &sc);
    cl->SetGraphicsRootConstantBufferView(kCbv, base);
    cl->SetGraphicsRootShaderResourceView(kList, base + kListAt);
    cl->SetGraphicsRootDescriptorTable(kShadowMap, shadow_srv_.gpu);
    DrawConstants none{0, 1, 1, 0};
    cl->SetGraphicsRoot32BitConstants(kDraw, 4, &none, 0);

    cl->SetPipelineState(sky_.pso.Get());
    cl->DrawInstanced(3, 1, 0, 0);

    chunks(ground_, 1, first, stats_.chunks);
    if (far_indices_) {
        // Whole: 180,000 triangles, most of them hidden under the map or behind the mountains.
        cl->SetPipelineState(far_.pso.Get());
        const DrawConstants dc{0, 1, 1, 3};
        cl->SetGraphicsRoot32BitConstants(kDraw, 4, &dc, 0);
        D3D12_INDEX_BUFFER_VIEW ib{far_ib_.res->GetGPUVirtualAddress(), far_indices_ * 4, DXGI_FORMAT_R32_UINT};
        cl->IASetIndexBuffer(&ib);
        cl->DrawIndexedInstanced(far_indices_, 1, 0, 0, 0);
    }
    draw_models(trees_, tree_draws, kTreeListAt, tree_inst_);
    draw_models(rocks_, rock_draws, kTreeListAt, rock_inst_, rock_region);
    draw_cut(rocks_, cut_draws, kTreeListAt);
    draw_machines(false, false);
    draw_props(false);
    if (v.n_grains) {
        cl->SetPipelineState(grains_.pso.Get());
        cl->DrawInstanced(24, v.n_grains, 0, 0);
    }
    draw_models(rocks_fading_, fading_draws, kTreeListAt, rock_inst_, rock_region);  // fallen trees on their way out
    if (traces_ && prints_map_ && tread_texels_.res) {
        // The prints, after everything opaque (three.js: transparent, renderOrder 1), before the glass and water.
        constexpr uint32_t CAP = uint32_t(machines::traces_detail::CAP), VPS = uint32_t(machines::traces_detail::VPS);
        cl->SetPipelineState(prints_.pso.Get());
        cl->SetGraphicsRootShaderResourceView(kModel, prints_vb_.res->GetGPUVirtualAddress() + uint64_t(slot) * 2 * CAP * VPS * 36);
        cl->SetGraphicsRootShaderResourceView(kTrees, tread_texels_.res->GetGPUVirtualAddress());
        const float clock = float(traces_->now());
        for (uint32_t k = 0; k < 2; ++k) {
            const uint32_t n = uint32_t(traces_->strips[k].count);
            if (!n) continue;
            uint32_t clock_bits;
            std::memcpy(&clock_bits, &clock, 4);
            const DrawConstants dc{k * CAP * VPS, 1, clock_bits, k};
            cl->SetGraphicsRoot32BitConstants(kDraw, 4, &dc, 0);
            cl->DrawInstanced(n * 12, 1, 0, 0);
        }
        cl->SetGraphicsRootShaderResourceView(kModel, model_vb_.res ? model_vb_.res->GetGPUVirtualAddress() : prints_vb_.res->GetGPUVirtualAddress());
    }
    draw_machines(false, true);
    chunks(water_, 2, first, stats_.chunks);
    if (fall_vertices_) {
        cl->SetPipelineState(fall_.pso.Get());
        const DrawConstants dc{0, 1, 1, 2};
        cl->SetGraphicsRoot32BitConstants(kDraw, 4, &dc, 0);
        cl->SetGraphicsRootShaderResourceView(kFar, fall_vb_.res->GetGPUVirtualAddress());
        cl->DrawInstanced(fall_vertices_, 1, 0, 0);
    }
    for (int k = 0; k < 6; ++k) reads[k]->transition(cl, was[k]);
    timer.end(cl, slot);

    // ---- The composite, into the app's frame texture.
    {
        gpu::Marker mc(cl, L"Composite");
        timer.begin(cl, slot, "composite");
        hdr_.transition(cl, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        what_.transition(cl, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        normals_.transition(cl, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        depth_.transition(cl, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        out.transition(cl, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        // One of post.hlsl's passes: `to` written from the texture seen through `from`.
        struct PostConstants {
            uint32_t w, h, from_w, from_h;
            float k[4];
        };
        static_assert(sizeof(PostConstants) == 32);
        auto pass = [&](const gpu::Pipeline& p, D3D12_GPU_DESCRIPTOR_HANDLE from, D3D12_GPU_DESCRIPTOR_HANDLE to, const PostConstants& pk) {
            cl->SetComputeRootSignature(ao_pass_.root.Get());
            cl->SetComputeRoot32BitConstants(0, 8, &pk, 0);
            cl->SetComputeRootDescriptorTable(1, from);
            cl->SetComputeRootDescriptorTable(2, to);
            cl->SetComputeRootDescriptorTable(3, normals_srv_.gpu);
            cl->SetPipelineState(p.pso.Get());
            cl->Dispatch((pk.w + 7) / 8, (pk.h + 7) / 8, 1);
        };
        constexpr auto READ = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
        constexpr auto WRITE = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
        if (v.ao > 0) {
            ao_.tex.transition(cl, WRITE);
            pass(ao_pass_, depth_srv_.gpu, ao_.uav.gpu, {ao_.w, ao_.h, w_, h_, {float(c.near_m), float(c.far_m), float(c.tan_half()), float(v.ao)}});
            ao_.tex.transition(cl, READ);
        }
        if (v.glow) {
            glow_a_.tex.transition(cl, WRITE);
            pass(glow_pass_, hdr_srv_.gpu, glow_a_.uav.gpu, {glow_a_.w, glow_a_.h, w_, h_, {0, 0, 0, 0}});
            glow_a_.tex.transition(cl, READ);
            glow_b_.tex.transition(cl, WRITE);
            pass(glow_pass_, glow_a_.srv.gpu, glow_b_.uav.gpu, {glow_b_.w, glow_b_.h, glow_a_.w, glow_a_.h, {1.f / float(glow_a_.w), 0, 0, 0}});
            glow_b_.tex.transition(cl, READ);
            glow_a_.tex.transition(cl, WRITE);
            pass(glow_pass_, glow_b_.srv.gpu, glow_a_.uav.gpu, {glow_a_.w, glow_a_.h, glow_b_.w, glow_b_.h, {0, 1.f / float(glow_b_.h), 0, 0}});
            glow_a_.tex.transition(cl, READ);
        }
        if (v.smooth) ldr_.tex.transition(cl, WRITE);
        // The output at the window's size; the scene at scale_ of it (filtered up in the composite).
        struct {
            uint32_t w, h;
            float near_m, far_m, outlines, line_width;
            uint32_t scene_w, scene_h;
            float ao_on, glow_on;
            uint32_t ao_w, ao_h;
        } k{out_w_, out_h_, float(c.near_m), float(c.far_m), v.outlines ? 1.f : 0.f, 1.f, w_, h_, v.ao > 0 ? 1.f : 0.f, v.glow ? 1.f : 0.f, ao_.w, ao_.h};
        static_assert(sizeof k == 48);
        cl->SetComputeRootSignature(composite_.root.Get());
        cl->SetComputeRoot32BitConstants(0, 12, &k, 0);
        cl->SetComputeRootDescriptorTable(1, hdr_srv_.gpu);
        cl->SetComputeRootDescriptorTable(2, what_srv_.gpu);
        cl->SetComputeRootDescriptorTable(3, v.smooth ? ldr_.uav.gpu : out_uav);
        cl->SetComputeRootDescriptorTable(4, normals_srv_.gpu);
        cl->SetComputeRootDescriptorTable(5, depth_srv_.gpu);
        cl->SetComputeRootDescriptorTable(6, ao_.srv.gpu);
        cl->SetComputeRootDescriptorTable(7, glow_a_.srv.gpu);
        cl->SetPipelineState(composite_.pso.Get());
        cl->Dispatch((out_w_ + 7) / 8, (out_h_ + 7) / 8, 1);
        if (v.smooth) {
            ldr_.tex.transition(cl, READ);
            pass(fxaa_pass_, ldr_.srv.gpu, out_uav, {out_w_, out_h_, out_w_, out_h_, {0, 0, 0, 0}});
        }
        timer.end(cl, slot);
    }
    return {};
}

gpu::Result<> Renderer::set_props(gpu::FrameRing& ring, const scenery::Props& props, const scenery::Crops& crops) {
    ZoneScopedN("Props meshes");
    namespace pg = scenery::props_geo;
    std::vector<float> verts;
    auto add_mesh = [&](const machines::Geo& g) {
        const Mesh m{uint32_t(verts.size() / 9), g.vertices()};
        for (uint32_t k = 0; k < g.vertices(); ++k) {
            for (int c = 0; c < 3; ++c) verts.push_back(g.position[k * 3 + c]);
            for (int c = 0; c < 3; ++c) verts.push_back(g.colour[k * 3 + c]);
            for (int c = 0; c < 3; ++c) verts.push_back(0.f);
        }
        return m;
    };
    prop_sources_.clear();
    props_set_.draws.clear();
    crops_set_.draws.clear();
    auto group = [&](const machines::Geo& g, uint32_t pass, bool cast, const std::vector<PropSource>& srcs) {
        if (srcs.empty() || g.position.empty()) return;
        props_set_.draws.push_back({add_mesh(g), uint32_t(prop_sources_.size()), uint32_t(srcs.size()), pass, cast});
        prop_sources_.insert(prop_sources_.end(), srcs.begin(), srcs.end());
    };
    // The models (the movers' and the sign's and poles'), each placed where its movers and parts are.
    std::vector<std::vector<PropSource>> by_model(props.models.size());
    for (size_t i = 0; i < props.movers.size(); ++i) by_model[size_t(props.movers[i].model)].push_back({PropSource::Mover, uint32_t(i)});
    std::vector<PropSource> boxes;
    for (size_t b = 0; b < props.breakables.size(); ++b)
        for (size_t k = 0; k < props.breakables[b].parts.size(); ++k) {
            const auto& part = props.breakables[b].parts[k];
            if (part.model >= 0) by_model[size_t(part.model)].push_back({PropSource::Part, uint32_t(b), uint32_t(k)});
            else {
                const scenery::Paint c = props.boxes[size_t(part.slot)].col;
                boxes.push_back({PropSource::Part, uint32_t(b), uint32_t(k), {c.r, c.g, c.b}, 0.85f});
            }
        }
    for (size_t m = 0; m < props.models.size(); ++m) group(pg::model(props.models[m]), 0, true, by_model[m]);
    group(pg::model(props.fixed_parts), 0, true, {{PropSource::Fixed}});
    // The loose things by kind, the instanced boxes (posts and rails, tinted), the power line's spans.
    using LK = scenery::Props::LooseKind;
    const std::pair<LK, machines::Geo> kinds[4] = {{LK::Block, pg::block()}, {LK::Cone, pg::cone()}, {LK::Barrier, pg::barrier()}, {LK::Bale, pg::bale()}};
    for (const auto& [kind, geo] : kinds) {
        std::vector<PropSource> srcs;
        for (size_t i = 0; i < props.loose.size(); ++i)
            if (props.loose[i].kind == kind) srcs.push_back({PropSource::Loose, uint32_t(i), 0, {1, 1, 1}, 0.75f});
        group(geo, 0, true, srcs);
    }
    group(pg::unit_box(), 0, true, boxes);
    for (size_t i = 0; i + 1 < props.tips.size(); ++i) group(pg::span(props.tips[i], props.tips[i + 1]), 0, false, {{PropSource::Span, uint32_t(i), 0, {1, 1, 1}, 0.6f}});
    stats_.prop_meshes = uint32_t(props_set_.draws.size());
    // The crops: corn (casting shadows) and wheat, drawn from both sides.
    crop_first_ = {0, uint32_t(crops.matrices[0].size())};
    const machines::Geo crop_geo[2] = {pg::corn(), pg::wheat()};
    for (int k = 0; k < 2; ++k)
        if (!crops.matrices[size_t(k)].empty())
            crops_set_.draws.push_back({add_mesh(crop_geo[k]), crop_first_[size_t(k)], uint32_t(crops.matrices[size_t(k)].size()), 1, k == 0});
    stats_.crops = uint32_t(crops.matrices[0].size() + crops.matrices[1].size());
    // The ground cover (scenery.ts Grass and Bushes) from the vegetation pack: the tuft scaled (1.5, 0.85, 1.5)
    // with its normals straight up (the blades light like the ground they grow from); the two flowers side by
    // side; the bush scaled (1.45, 0.8, 1.45). Instances: the tufts, the flowers, the bushes, each at its cap.
    cover_set_.draws.clear();
    if (veg_pack_ && veg_pack_->geo.count("grass") && veg_pack_->geo.count("flower0") && veg_pack_->geo.count("flower1") &&
        veg_pack_->geo.count("bush")) {
        auto add_lit = [&](const render::PackGeometry& g, double sx, double sy, double sz, double tx, double tz, bool up) {
            for (uint32_t k = 0; k < g.vertices(); ++k) {
                verts.push_back(float(g.position[k * 3] * sx + tx));
                verts.push_back(float(g.position[k * 3 + 1] * sy));
                verts.push_back(float(g.position[k * 3 + 2] * sz + tz));
                for (int c = 0; c < 3; ++c) verts.push_back(g.colour.size() == g.position.size() ? g.colour[k * 3 + c] : 1.f);
                for (int c = 0; c < 3; ++c) verts.push_back(up ? (c == 1 ? 1.f : 0.f) : 0.f);
            }
        };
        using GC = scenery::GroundCover;
        Mesh m{uint32_t(verts.size() / 9), veg_pack_->geo.at("grass").vertices()};
        add_lit(veg_pack_->geo.at("grass"), 1.5, 0.85, 1.5, 0, 0, true);
        cover_set_.draws.push_back({m, 0, 0, 0, false});
        m = {uint32_t(verts.size() / 9), veg_pack_->geo.at("flower0").vertices() + veg_pack_->geo.at("flower1").vertices()};
        add_lit(veg_pack_->geo.at("flower0"), 1, 1, 1, 0, 0, false);
        add_lit(veg_pack_->geo.at("flower1"), 1, 1, 1, 0.16, 0.05, false);
        cover_set_.draws.push_back({m, uint32_t(GC::CAP), 0, 0, false});
        m = {uint32_t(verts.size() / 9), veg_pack_->geo.at("bush").vertices()};
        add_lit(veg_pack_->geo.at("bush"), 1.45, 0.8, 1.45, 0, 0, false);
        cover_set_.draws.push_back({m, uint32_t(GC::CAP + GC::FLOWER_CAP), 0, 0, true});
    }
    if (verts.empty()) return {};
    auto vb = static_buffer(*dev_, ring, verts.data(), verts.size() * 4, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, L"prop vertices");
    if (!vb) return std::unexpected(vb.error());
    props_vb_ = std::move(*vb);
    auto make_set = [&](InstanceSet& set, uint32_t count, const wchar_t* name) -> gpu::Result<> {
        set.count = count;
        set.cpu.assign(size_t(count) * kMachineFloats, 0.f);
        set.moved = 0;
        if (!count) return {};
        auto b = dev_->buffer(uint64_t(count) * kMachineFloats * 4 * gpu::FrameRing::kFrames, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ,
                              D3D12_RESOURCE_FLAG_NONE, name);
        if (!b) return std::unexpected(b.error());
        set.buf = std::move(*b);
        void* p = nullptr;
        D3D12_RANGE none{0, 0};
        if (auto c = gpu::check(set.buf.res->Map(0, &none, &p), "Map prop instances"); !c) return std::unexpected(c.error());
        set.map = static_cast<float*>(p);
        return {};
    };
    if (auto r = make_set(props_set_, uint32_t(prop_sources_.size()), L"prop instances"); !r) return r;
    if (auto r = make_set(crops_set_, stats_.crops, L"crop instances"); !r) return r;
    if (!cover_set_.draws.empty())
        if (auto r = make_set(cover_set_, uint32_t(scenery::GroundCover::CAP + scenery::GroundCover::FLOWER_CAP + scenery::GroundCover::BUSH_CAP),
                              L"ground cover instances");
            !r)
            return r;
    stats_.prop_instances = props_set_.count;
    set_crops(crops);
    return {};
}

void Renderer::set_prop_poses(const scenery::Props& props, std::span<const float> movers, std::span<const float> loose, std::span<const float> debris) {
    if (!props_set_.count) return;
    auto at = [](std::span<const float> a, size_t i, const three::Vec3& scale) {
        three::Mat4 m;
        if ((i + 1) * 7 > a.size()) return m;
        const float* p = a.data() + i * 7;
        m.compose(three::Vec3{p[0], p[1], p[2]}, three::Quat{p[3], p[4], p[5], p[6]}, scale);
        return m;
    };
    std::map<std::pair<int, int>, size_t> pieces;
    for (size_t i = 0; i < props.debris.size(); ++i) pieces[{props.debris[i].breakable, props.debris[i].part}] = i;
    constexpr uint32_t kFlags = 1u | 4u;  // flat, shadowed
    float* out = props_set_.cpu.data();
    for (const auto& src : prop_sources_) {
        three::Mat4 world;
        bool hidden = false;
        switch (src.kind) {
        case PropSource::Mover: world = at(movers, src.index, {1, 1, 1}); break;
        case PropSource::Loose: world = at(loose, src.index, {1, 1, 1}); break;
        case PropSource::Part: {
            const auto& b = props.breakables[src.index];
            const auto& part = b.parts[src.part];
            const three::Vec3 size = part.slot >= 0 ? part.size : three::Vec3{1, 1, 1};
            const auto d = pieces.find({int(src.index), int(src.part)});
            if (b.broken && d != pieces.end()) world = at(debris, d->second, size);
            else {
                world = part.pose;
                three::Mat4 sc;
                world.multiply(sc.make_scale(size.x, size.y, size.z));
            }
            break;
        }
        case PropSource::Fixed: break;
        case PropSource::Span: hidden = src.index >= props.span_up.size() || !props.span_up[src.index]; break;
        }
        out = write_instance(out, world, src.tint, 1, src.roughness, 0, kFlags, hidden);
    }
    props_set_.moved = gpu::FrameRing::kFrames;
}

void Renderer::set_crops(const scenery::Crops& crops) {
    if (!crops_set_.count) return;
    float* out = crops_set_.cpu.data();
    for (int k = 0; k < 2; ++k)
        for (const auto& e : crops.matrices[size_t(k)]) {
            three::Mat4 m;
            for (int i = 0; i < 16; ++i) m.e[size_t(i)] = e[size_t(i)];
            out = write_instance(out, m, {1, 1, 1}, 1, 0.9, 0, 1u | 4u, e[0] == 0 && e[5] == 0 && e[10] == 0 && e[1] == 0 && e[2] == 0);
        }
    crops_set_.moved = gpu::FrameRing::kFrames;
}

void Renderer::set_cover(const scenery::GroundCover& cover, bool grass) {
    if (!cover_set_.count || cover_set_.draws.size() < 3) return;
    using GC = scenery::GroundCover;
    // Flags (scene.hlsl machines_ps): 1 flat, 4 receives shadows, 8 ground-like (not outlined), 16 sways,
    // 32 drawn as vegetation. The tufts: MeshStandardMaterial roughness 1, receiving shadows, swaying (the
    // grass shader's wind); the flowers: roughness 0.8, flat; neither outlined nor casting shadows. The bushes:
    // roughness 0.9, flat, casting and receiving shadows, outlined.
    auto write = [&](const std::vector<GC::Item>& items, size_t first, size_t cap, double rough, uint32_t flags) {
        float* out = cover_set_.cpu.data() + first * kMachineFloats;
        const size_t n = std::min(items.size(), cap);
        for (size_t k = 0; k < n; ++k)
            out = write_instance(out, items[k].m, {items[k].r, items[k].g, items[k].b}, 1, rough, 0, flags, items[k].hidden);
        return uint32_t(n);
    };
    cover_set_.draws[0].count = grass ? write(cover.grass, 0, GC::CAP, 1.0, 4u | 8u | 16u | 32u) : 0;
    cover_set_.draws[1].count = grass ? write(cover.flowers, GC::CAP, GC::FLOWER_CAP, 0.8, 1u | 8u | 32u) : 0;
    cover_set_.draws[2].count = write(cover.bushes, GC::CAP + GC::FLOWER_CAP, GC::BUSH_CAP, 0.9, 1u | 4u | 32u);
    stats_.grass = cover_set_.draws[0].count;
    stats_.flowers = cover_set_.draws[1].count;
    stats_.bushes = cover_set_.draws[2].count;
    cover_set_.moved = gpu::FrameRing::kFrames;
}

uint64_t Renderer::bytes() const {
    auto alloc = [&](const gpu::Resource& r) -> uint64_t {
        if (!r.res) return 0;
        const auto desc = r.res->GetDesc();
        return dev_->raw()->GetResourceAllocationInfo(0, 1, &desc).SizeInBytes;
    };
    uint64_t b = alloc(colours_) + alloc(hdr_) + alloc(what_) + alloc(depth_) + alloc(shadow_) + alloc(normals_) + alloc(frame_buf_) + alloc(model_vb_) + alloc(tree_inst_) + alloc(machine_inst_) +
                 alloc(rock_inst_) + alloc(cut_vb_) + alloc(far_vb_) + alloc(fall_vb_) + alloc(far_ib_) + alloc(props_vb_) + alloc(props_set_.buf) + alloc(crops_set_.buf) + alloc(cover_set_.buf) + alloc(prints_vb_) + alloc(tread_texels_);
    for (const auto& i : index_) b += alloc(i);
    for (auto s : up_size_) b += s;
    return b;
}

gpu::Result<> Renderer::set_traces(gpu::FrameRing& ring, machines::Traces& traces) {
    using namespace machines;
    constexpr int CAP = traces_detail::CAP, VPS = traces_detail::VPS, T = traces_detail::TEX;
    // The tread textures with their mip levels (2 x 2 means, the colour in linear light), colour then normal map
    // per kind: float4 texels, as the prints' pixel shader reads them.
    std::vector<float> texels;
    const auto srgb = [](uint8_t c) {
        const double v = c / 255.0;
        return float(v <= 0.04045 ? v / 12.92 : std::pow((v + 0.055) / 1.055, 2.4));
    };
    for (const TraceKind kind : {TraceKind::Tyre, TraceKind::Track}) {
        const TreadTexels tt = tread_texels(kind);
        for (int map = 0; map < 2; ++map) {
            const auto& b = map == 0 ? tt.colour : tt.normal;
            std::vector<float> level(size_t(T * T * 4));
            for (size_t i = 0; i < level.size(); ++i)
                level[i] = map == 0 && i % 4 != 3 ? srgb(b[i]) : float(b[i]) / 255.f;
            for (int s = T;;) {
                texels.insert(texels.end(), level.begin(), level.end());
                if (s == 1) break;
                const int h = s / 2;
                std::vector<float> next(size_t(h * h * 4));
                for (int y = 0; y < h; ++y)
                    for (int x = 0; x < h; ++x)
                        for (int c = 0; c < 4; ++c)
                            next[size_t((y * h + x) * 4 + c)] = 0.25f * (level[size_t(((2 * y) * s + 2 * x) * 4 + c)] + level[size_t(((2 * y) * s + 2 * x + 1) * 4 + c)] +
                                                                          level[size_t(((2 * y + 1) * s + 2 * x) * 4 + c)] + level[size_t(((2 * y + 1) * s + 2 * x + 1) * 4 + c)]);
                level = std::move(next);
                s = h;
            }
        }
    }
    if (texels.size() != size_t(2 * 2 * 5461 * 4)) return std::unexpected(gpu::Error{E_FAIL, "tread texels: unexpected size"});
    auto tb = static_buffer(*dev_, ring, texels.data(), texels.size() * 4, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, L"tread texels");
    if (!tb) return std::unexpected(tb.error());
    tread_texels_ = std::move(*tb);
    const uint64_t bytes = uint64_t(gpu::FrameRing::kFrames) * 2 * CAP * VPS * 36;
    auto b = dev_->buffer(bytes, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, L"prints");
    if (!b) return std::unexpected(b.error());
    prints_vb_ = std::move(*b);
    void* p = nullptr;
    D3D12_RANGE none{0, 0};
    if (auto c = gpu::check(prints_vb_.res->Map(0, &none, &p), "Map prints"); !c) return std::unexpected(c.error());
    prints_map_ = static_cast<float*>(p);
    std::memset(prints_map_, 0, size_t(bytes));
    // Every region starts with the whole ring to write (its segments all gone until laid).
    for (auto& d : prints_dirty_) d = {0, CAP - 1, 0, CAP - 1};
    traces_ = &traces;
    return {};
}

}  // namespace app
