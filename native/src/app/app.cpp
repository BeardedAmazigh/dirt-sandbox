#include "app/app.hpp"
#include "app/hud.hpp"
#include "app/image_file.hpp"
#include "app/screens.hpp"

#include "profile.hpp"
#include "terrain/mapgen.hpp"

#include <SDL3/SDL.h>
#include <imgui.h>
#include <imgui_impl_dx12.h>
#include <imgui_impl_sdl3.h>

#include <algorithm>
#include <atomic>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <format>
#include <fstream>
#include <thread>
#include <numbers>

namespace app {
namespace {
constexpr uint32_t kFrames = gpu::FrameRing::kFrames;
constexpr uint32_t kMaxBodies = 64;
constexpr double kStep = 1.0 / 60;
constexpr int kMaxStepsPerFrame = 4;
constexpr float kViewCentreX = 4.f, kViewCentreZ = 0.f;  // between the Rapier tile (0, 0) and the grains (8, 0)
constexpr uint32_t kMaxViewGrains = 32768;  // sim::grain::MAX

std::string err(const gpu::Error& e) { return gpu::describe(e); }
std::string err(const dirt::Error& e) { return std::format("{} ({})", e.message, dirt::status_name(e.status)); }

struct DiagConstants {
    uint32_t width, height, n_bodies, cells;
    float extent, metres_per_px, centre_x, centre_z;
    uint32_t n_grains;
    float grain_r, pad[2];
};
static_assert(sizeof(DiagConstants) == 12 * 4);

float metres_per_px(uint32_t w, uint32_t h) { return std::max(19.f / float(w), 10.f / float(h)); }

// ImGui allocates its textures' descriptors from the app's shader-visible heap.
void imgui_alloc(ImGui_ImplDX12_InitInfo* info, D3D12_CPU_DESCRIPTOR_HANDLE* cpu, D3D12_GPU_DESCRIPTOR_HANDLE* gpu) {
    auto* heap = static_cast<gpu::DescriptorHeap*>(info->UserData);
    auto s = heap->alloc();
    *cpu = s ? s->cpu : D3D12_CPU_DESCRIPTOR_HANDLE{};
    *gpu = s ? s->gpu : D3D12_GPU_DESCRIPTOR_HANDLE{};
}
void imgui_free(ImGui_ImplDX12_InitInfo* info, D3D12_CPU_DESCRIPTOR_HANDLE cpu, D3D12_GPU_DESCRIPTOR_HANDLE) {
    auto* heap = static_cast<gpu::DescriptorHeap*>(info->UserData);
    const auto first = heap->at(0).cpu.ptr;
    const auto stride = heap->at(1).cpu.ptr - first;
    heap->free(static_cast<uint32_t>((cpu.ptr - first) / stride));
}

std::string json_escape(std::string_view s) {
    std::string o;
    for (char c : s) {
        if (c == '"' || c == '\\') o += '\\';
        if (static_cast<unsigned char>(c) < 0x20) continue;
        o += c;
    }
    return o;
}
}  // namespace

std::expected<std::unique_ptr<App>, std::string> App::create(const Options& o) {
    // The game's map has the highland lake (docs/NATIVE_MISSION.md); --browser-map and the Phase 2 scene keep
    // the browser's, bit for bit.
    mapgen::use_highland(!o.browser_map && !o.diag);
    std::unique_ptr<App> a(new App());
    if (auto r = a->init(o); !r) return std::unexpected(r.error());
    return a;
}

std::expected<void, std::string> App::init(const Options& o) {
    ZoneScoped;
    opt_ = o;

    // ---- The Rust libraries first: nothing else matters if the boundary is wrong.
    if (auto r = dirt::check_abi(); !r) return std::unexpected("Rust library: " + err(r.error()));
    versions_ = std::string(dirt::versions());
    if (o.diag) {
        auto w = DiagWorld::create(o.grains);
        if (!w) return std::unexpected("diagnostic world: " + err(w.error()));
        world_.emplace(std::move(*w));
    }

    // ---- Window
    if (!SDL_Init(SDL_INIT_VIDEO)) return std::unexpected(std::string("SDL_Init: ") + SDL_GetError());
    window_ = SDL_CreateWindow(o.diag ? "Dirt Sandbox (native, Phase 2 diagnostics)" : "Dirt Sandbox (native, Phase 6 view)",
                               int(o.width), int(o.height),
                               SDL_WINDOW_RESIZABLE | SDL_WINDOW_HIGH_PIXEL_DENSITY |
                                   (o.fullscreen || (!o.smoke_frames && !o.windowed && !o.diag && o.bench.empty() && Settings::load().fullscreen) ? SDL_WINDOW_FULLSCREEN : 0));
    if (!window_) return std::unexpected(std::string("SDL_CreateWindow: ") + SDL_GetError());
    if (o.window_at) SDL_SetWindowPosition(window_, o.window_at->first, o.window_at->second);
    if (o.maximized) SDL_MaximizeWindow(window_);
    auto hwnd = static_cast<HWND>(
        SDL_GetPointerProperty(SDL_GetWindowProperties(window_), SDL_PROP_WINDOW_WIN32_HWND_POINTER, nullptr));
    if (!hwnd) return std::unexpected("the window has no HWND");
    int pw = 0, ph = 0;
    SDL_GetWindowSizeInPixels(window_, &pw, &ph);

    // ---- GPU
    auto dev = gpu::Device::create({o.warp, o.debug, o.adapter});
    if (!dev) return std::unexpected("Direct3D 12: " + err(dev.error()));
    dev_.emplace(std::move(*dev));
    auto& d = *dev_;
    gpu_warnings_ = gpu::req::check(gpu::caps_of(d.info(), true)).warnings;
    integrated_ = gpu::req::integrated(gpu::caps_of(d.info(), true));
    for (const auto& w : gpu_warnings_) std::fprintf(stderr, "graphics: %s\n", w.c_str());
    auto ring = gpu::FrameRing::create(d.raw());
    if (!ring) return std::unexpected(err(ring.error()));
    ring_.emplace(std::move(*ring));
    auto swap = gpu::Swapchain::create(d, hwnd, uint32_t(std::max(pw, 1)), uint32_t(std::max(ph, 1)));
    if (!swap) return std::unexpected(err(swap.error()));
    swap_.emplace(std::move(*swap));
    auto srv = gpu::DescriptorHeap::create(d.raw(), D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV, 64, true);
    if (!srv) return std::unexpected(err(srv.error()));
    srv_.emplace(std::move(*srv));
    auto timer = gpu::GpuTimer::create(d);
    if (!timer) return std::unexpected(err(timer.error()));
    timer_.emplace(std::move(*timer));

    auto blit = gpu::fullscreen_pipeline(d.raw(), gpu::shaders::blit_vs(), gpu::shaders::blit_ps(),
                                         gpu::Swapchain::kFormat, L"blit");
    if (!blit) return std::unexpected(err(blit.error()));
    blit_ = std::move(*blit);

    auto uav = srv_->alloc();
    auto srv_slot = srv_->alloc();
    if (!uav || !srv_slot) return std::unexpected("descriptor heap");
    scene_uav_ = *uav;
    scene_srv_ = *srv_slot;
    if (auto r = create_scene_texture(swap_->width(), swap_->height()); !r) return std::unexpected(err(r.error()));

    gpu_usage_ = std::make_unique<GpuUsage>();
    if (!o.trace.empty()) {
        trace_.open(o.trace);
        if (!trace_) return std::unexpected("cannot write the trace file " + o.trace);
        trace_ << "frame,wall_ms,cpu_ms,world_ms,steps,gpu_ms,gpu_busy_percent,grains\n";
    }
    if (o.diag) {
        auto diag = gpu::compute_pipeline(d.raw(), gpu::shaders::diagnostic_cs(), L"diagnostic view");
        auto grains = gpu::compute_pipeline(d.raw(), gpu::shaders::diagnostic_grains_cs(), L"diagnostic grains");
        if (!diag) return std::unexpected(err(diag.error()));
        if (!grains) return std::unexpected(err(grains.error()));
        diag_ = std::move(*diag);
        grains_ = std::move(*grains);
        // Upload buffers. The heights never change: written once.
        auto hs = world_->heights();
        auto heights = d.buffer(hs.size_bytes(), D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ,
                                D3D12_RESOURCE_FLAG_NONE, L"heights");
        auto bodies = d.buffer(kFrames * kMaxBodies * 16, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ,
                               D3D12_RESOURCE_FLAG_NONE, L"bodies");
        auto gbuf = d.buffer(uint64_t(kFrames) * std::max(o.grains, 1u) * 16, D3D12_HEAP_TYPE_UPLOAD,
                             D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, L"grains");
        if (!heights) return std::unexpected(err(heights.error()));
        if (!bodies) return std::unexpected(err(bodies.error()));
        if (!gbuf) return std::unexpected(err(gbuf.error()));
        heights_ = std::move(*heights);
        bodies_ = std::move(*bodies);
        grains_buf_ = std::move(*gbuf);
        void* p = nullptr;
        D3D12_RANGE none{0, 0};
        if (auto r = gpu::check(heights_.res->Map(0, &none, &p), "Map heights"); !r) return std::unexpected(err(r.error()));
        std::memcpy(p, hs.data(), hs.size_bytes());
        heights_.res->Unmap(0, nullptr);
        if (auto r = gpu::check(bodies_.res->Map(0, &none, &p), "Map bodies"); !r) return std::unexpected(err(r.error()));
        bodies_map_ = static_cast<float*>(p);
        if (auto r = gpu::check(grains_buf_.res->Map(0, &none, &p), "Map grains"); !r) return std::unexpected(err(r.error()));
        grains_map_ = static_cast<float*>(p);
    }

    // ---- Dear ImGui
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::GetIO().IniFilename = nullptr;
    ImGui::StyleColorsDark();
    fonts_ = hud::load_fonts();
    if (!ImGui_ImplSDL3_InitForD3D(window_)) return std::unexpected("ImGui SDL3 backend");
    ImGui_ImplDX12_InitInfo ii;
    ii.Device = d.raw();
    ii.CommandQueue = d.queue();
    ii.NumFramesInFlight = int(kFrames);
    ii.RTVFormat = gpu::Swapchain::kFormat;
    ii.DSVFormat = DXGI_FORMAT_UNKNOWN;
    ii.UserData = &*srv_;
    ii.SrvDescriptorHeap = srv_->raw();
    ii.SrvDescriptorAllocFn = imgui_alloc;
    ii.SrvDescriptorFreeFn = imgui_free;
    if (!ImGui_ImplDX12_Init(&ii)) return std::unexpected("ImGui Direct3D 12 backend");
    imgui_ = true;
    return o.diag ? std::expected<void, std::string>{} : load_game();
}

// ---- The start: the game is made on a thread of its own while this one draws the loading screen.

std::optional<ImTextureID> App::picture(const Image& im, gpu::Resource& tex, const wchar_t* name) {
    auto t = dev_->texture2d(im.w, im.h, DXGI_FORMAT_R8G8B8A8_UNORM, D3D12_RESOURCE_FLAG_NONE, D3D12_RESOURCE_STATE_COPY_DEST, name);
    if (!t) return {};
    const D3D12_RESOURCE_DESC desc = t->res->GetDesc();
    D3D12_PLACED_SUBRESOURCE_FOOTPRINT fp{};
    UINT64 total = 0;
    dev_->raw()->GetCopyableFootprints(&desc, 0, 1, 0, &fp, nullptr, nullptr, &total);
    auto up = dev_->buffer(total, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ, D3D12_RESOURCE_FLAG_NONE, L"picture upload");
    if (!up) return {};
    void* p = nullptr;
    if (FAILED(up->res->Map(0, nullptr, &p))) return {};
    for (uint32_t y = 0; y < im.h; ++y)
        std::memcpy(static_cast<uint8_t*>(p) + size_t(y) * fp.Footprint.RowPitch, &im.rgba[size_t(y) * im.w * 4], size_t(im.w) * 4);
    up->res->Unmap(0, nullptr);
    auto cl = ring_->begin(*dev_);
    if (!cl) return {};
    D3D12_TEXTURE_COPY_LOCATION dst{}, src{};
    dst.pResource = t->get();
    dst.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
    src.pResource = up->get();
    src.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
    src.PlacedFootprint = fp;
    (*cl)->CopyTextureRegion(&dst, 0, 0, 0, &src, nullptr);
    t->transition(*cl, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
    if (!ring_->end(*dev_) || !dev_->wait_idle()) return {};
    auto slot = srv_->alloc();
    if (!slot) return {};
    tex = std::move(*t);
    dev_->raw()->CreateShaderResourceView(tex.get(), nullptr, slot->cpu);
    return ImTextureID(slot->gpu.ptr);
}

std::expected<void, std::string> App::load_game() {
    // The artwork, in splash/ beside the program (without it, the game's name is written instead).
    {
        const char* base = SDL_GetBasePath();
        const std::string dir = std::string(base ? base : "") + "splash/";
        auto path = [&](const char* f) { return std::filesystem::path(reinterpret_cast<const char8_t*>((dir + f).c_str())); };
        if (auto im = load_image(path("splash.jpg")))
            if (auto id = picture(*im, splash_bg_, L"splash artwork")) {
                art_.background = *id;
                art_.aspect = float(im->w) / float(im->h);
            }
        if (auto im = load_image(path("icons.png")))
            if (auto id = picture(*im, splash_icons_, L"splash icons")) art_.icons = *id;
        if (opt_.smoke_frames && (!art_.background || !art_.icons)) failures_.push_back("splash/: the loading screen's artwork did not load");
    }
    // Audio is started here, on the main thread; the loader opens the device.
    if (!opt_.smoke_frames) (void)SDL_InitSubSystem(SDL_INIT_AUDIO);
    auto ring = gpu::FrameRing::create(dev_->raw());
    if (!ring) return std::unexpected(err(ring.error()));
    load_ring_.emplace(std::move(*ring));
    load_w_ = swap_->width();
    load_h_ = swap_->height();

    std::expected<void, std::string> result;
    std::atomic<bool> finished{false};
    const uint64_t t0 = SDL_GetPerformanceCounter();
    const double freq = double(SDL_GetPerformanceFrequency());
    std::thread loader([&] {
        SDL_SetCurrentThreadPriority(SDL_THREAD_PRIORITY_LOW);  // the loading screen's frames first
        try {
            result = init_world();
        } catch (const std::exception& e) {
            result = std::unexpected(std::string("loading: ") + e.what());
        }
        finished = true;
    });
    gpu::Result<> drawn;
    uint64_t last = t0;
    while (!finished) {
        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            ImGui_ImplSDL3_ProcessEvent(&e);
            if (fullscreen_key(e)) {
                set_fullscreen(!is_fullscreen());
                if (!opt_.smoke_frames) {  // the settings are read at the end of the loading: kept there
                    auto s = Settings::load();
                    s.fullscreen = is_fullscreen();
                    s.save();
                }
            } else if (e.type == SDL_EVENT_QUIT || e.type == SDL_EVENT_WINDOW_CLOSE_REQUESTED) {
                quit_ = true;
                load_.cancel();
                SDL_HideWindow(window_);  // gone at once; the loader stops at its next stage
            } else if (e.type == SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED && drawn) {
                const uint32_t w = uint32_t(std::max(e.window.data1, 1)), h = uint32_t(std::max(e.window.data2, 1));
                drawn = swap_->resize(*dev_, w, h);
                if (drawn) drawn = create_scene_texture(w, h);
            }
        }
        if (quit_ || !drawn || (SDL_GetWindowFlags(window_) & SDL_WINDOW_MINIMIZED)) {
            SDL_Delay(10);
            last = SDL_GetPerformanceCounter();
            continue;
        }
        const uint64_t now = SDL_GetPerformanceCounter();
        const double ms = double(now - last) * 1000 / freq;
        last = now;
        if (load_stats_.frames++) load_stats_.longest_ms = std::max(load_stats_.longest_ms, ms);
        drawn = splash_frame(ms / 1000);
        // The software GPU of the smoke runs draws on the processor the loader needs.
        if (opt_.smoke_frames) SDL_Delay(30);
    }
    loader.join();
    load_stats_.seconds = double(SDL_GetPerformanceCounter() - t0) / freq;
    load_ring_.reset();  // every upload waited for the GPU
    if (quit_) return {};
    if (!drawn) return std::unexpected("loading screen: " + err(drawn.error()));
    if (!result) return result;
    return finish_world();
}

gpu::Result<> App::splash_frame(double dt) {
    ZoneScopedN("Loading screen");
    splash_.update(dt, load_.fraction(), false);
    auto cl_r = ring_->begin(*dev_);
    if (!cl_r) return std::unexpected(cl_r.error());
    ID3D12GraphicsCommandList* cl = *cl_r;
    ImGui_ImplDX12_NewFrame();
    ImGui_ImplSDL3_NewFrame();
    ImGui::NewFrame();
    draw_splash(fonts_, art_, splash_, load_.label());
    ImGui::Render();
    ID3D12DescriptorHeap* heaps[] = {srv_->raw()};
    cl->SetDescriptorHeaps(1, heaps);
    auto& back = swap_->back();
    back.transition(cl, D3D12_RESOURCE_STATE_RENDER_TARGET);
    const auto rtv = swap_->rtv();
    const float black[4] = {0.047f, 0.047f, 0.047f, 1};
    cl->OMSetRenderTargets(1, &rtv, FALSE, nullptr);
    cl->ClearRenderTargetView(rtv, black, 0, nullptr);
    ImGui_ImplDX12_RenderDrawData(ImGui::GetDrawData(), cl);
    // A smoke run keeps the loading screen's picture too, well on its way.
    if (opt_.smoke_frames && !opt_.report.empty() && !splash_rb_.res && splash_.shown > 0.55 && splash_.age > 0.7)
        if (auto r = capture_back(cl, splash_rb_, splash_fp_); !r) return r;
    back.transition(cl, D3D12_RESOURCE_STATE_PRESENT);
    if (auto r = ring_->end(*dev_); !r) return r;
    return swap_->present(true);
}

gpu::Result<> App::capture_back(ID3D12GraphicsCommandList* cl, gpu::Resource& to, D3D12_PLACED_SUBRESOURCE_FOOTPRINT& fp) {
    auto& back = swap_->back();
    D3D12_RESOURCE_DESC desc = back.res->GetDesc();
    UINT64 total = 0;
    dev_->raw()->GetCopyableFootprints(&desc, 0, 1, 0, &fp, nullptr, nullptr, &total);
    auto rb = dev_->buffer(total, D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_FLAG_NONE, L"screen capture");
    if (!rb) return std::unexpected(rb.error());
    to = std::move(*rb);
    back.transition(cl, D3D12_RESOURCE_STATE_COPY_SOURCE);
    D3D12_TEXTURE_COPY_LOCATION dst{}, src{};
    dst.pResource = to.get();
    dst.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
    dst.PlacedFootprint = fp;
    src.pResource = back.get();
    src.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
    cl->CopyTextureRegion(&dst, 0, 0, 0, &src, nullptr);
    return {};
}

// What a machine is joined up with, at the start and when a further one comes out (multiplayer).
void App::wire_traces(const machines::Driven::Entry& e) { e.machine->traces = &traces_; }
void App::wire_breaker(const machines::Driven::Entry& e) {
    if (auto* x = e.excavator; x && x->spec.hammer && breaking_)
        x->on_blow = [this, x](const three::Vec3& p, const three::Vec3& way) {
            const double before = breaking_->broken;
            const bool hit = breaking_->strike(sim_->terrain(), p, way);
            x->moved += breaking_->broken - before;
            return hit;
        };
}
/// What fells trees and breaks props: a machine's tools,
void App::wire_tools(const machines::Driven::Entry& e) {
    sim::World& W = *sim_;
    for (sim::Bucket* bk : e.machine->tools())
        tree_hitters_.push_back({e.machine->body,
                                 [&W, bk](double x, double z, double r, double y0, double y1) { return W.grains().bucket_touches(*bk, x, z, r, y0, y1); },
                                 [bk] { return machines::world_pos(bk->world); }, [m = e.machine.get()] { return m->swing_speed(); }});
}
/// or the machine itself, if it has none.
void App::wire_body(const machines::Driven::Entry& e) {
    if (!e.machine->tools().empty()) return;
    tree_hitters_.push_back({e.machine->body, [](double, double, double, double, double) { return false; },
                             [m = e.machine.get(), &W = *sim_] {
                                 float p[7];
                                 (void)W.physics().read_poses(std::span(&m->body, 1), p);
                                 return three::Vec3{p[0], p[1], p[2]};
                             },
                             [m = e.machine.get()] { return m->swing_speed(); }});
}
/// A further machine has come out: the picture, the sound (by itself), the prints, the trees and rocks know it from now on.
/// The further ones of each type a room asked for, while the world is being made: nothing is added to a game that runs.
std::expected<void, std::string> App::make_copies(const std::string& models) {
    if (!opt_.fleet || !mapgen::highland()) return {};
    struct Level { double height_at(double, double) const { return 0; } };  // (its machine sets it down on the ground)
    for (size_t t = 0; t < opt_.fleet->size(); ++t)
        for (int k = 1; k < (*opt_.fleet)[t]; ++k) {
            const std::string name(machines::HANGAR_LINE[t].name);
            size_t like = 0;
            while (like < driven_->originals() && driven_->at(like).name != name) ++like;
            if (like == driven_->originals()) break;  // its model did not load
            const auto i = driven_->add_copy(*sim_, machines::build_fleet(Level{}, models, models, name));
            if (!i || !renderer_->machines_added(driven_->at(*i).placed, driven_->at(like).placed)) return std::unexpected("one more " + name + " could not be made");
        }
    return {};
}

std::expected<void, std::string> App::update_props() {
    // The props' bodies where they are: the renderer places the movers, the loose things and the broken pieces.
    auto poses = [this](auto& list, std::vector<float>& out) -> dirt::Result<> {
        prop_bodies_.clear();
        for (const auto& e : list) prop_bodies_.push_back(e.body);
        out.resize(prop_bodies_.size() * 7);
        return sim_->physics().read_poses(prop_bodies_, out);
    };
    if (auto r = poses(props_->movers, mover_poses_); !r) return std::unexpected("props: " + r.error().message);
    if (auto r = poses(props_->loose, loose_poses_); !r) return std::unexpected("props: " + r.error().message);
    if (auto r = poses(props_->debris, debris_poses_); !r) return std::unexpected("props: " + r.error().message);
    renderer_->set_prop_poses(*props_, mover_poses_, loose_poses_, debris_poses_);
    return {};
}

// On the loader's thread: everything here belongs to it until it ends, but the device and the descriptor heap,
// which both threads may use. No window, no ImGui, no net: those are the main thread's (finish_world).
std::expected<void, std::string> App::init_world() {
    ZoneScopedN("World init");
    auto& d = *dev_;
    auto t_stage = std::chrono::steady_clock::now();
    auto stage = [&](LoadStage s) {
        const auto now = std::chrono::steady_clock::now();
        if (s != LoadStage::map) load_stats_.stage_ms[size_t(load_.stage())] += std::chrono::duration<double, std::milli>(now - t_stage).count();
        t_stage = now;
        load_.begin(s);
        return !load_.cancelled();
    };
    const auto stopped = std::unexpected(std::string("the window was closed"));
    if (!stage(LoadStage::map)) return stopped;
    jobs_ = std::make_unique<core::Jobs>();
    sim::World::Options wo{jobs_.get(), 4, {}};
    if (!opt_.cpu_grains)
        wo.backend = [this](sim::GrainGround g) -> dirt::Result<std::unique_ptr<sim::GrainBackend>> {
            auto r = gpu::GpuGrains::create(*dev_, sim::grain::params(), std::move(g));
            if (!r) return std::unexpected(dirt::Error{DIRT_ERR_INVALID, "GPU grain solver: " + gpu::describe(r.error())});
            gpu_grains_ = r->get();
            return std::unique_ptr<sim::GrainBackend>(std::move(*r));
        };
    auto map = mapgen::build_map(jobs_.get());
    if (!stage(LoadStage::world)) return stopped;
    auto w = sim::World::create(std::move(map), std::move(wo));
    if (!w) return std::unexpected("world: " + err(w.error()));
    sim_ = std::move(*w);
    if (!stage(LoadStage::water)) return stopped;
    // A saved game's ground and water are put in first (below, once everything in it is made).
    auto make_water = [&]() -> std::expected<void, std::string> {
        auto wg = gpu::WorldGpu::create(d, *load_ring_, *sim_);
        if (!wg) return std::unexpected("world (GPU): " + err(wg.error()));
        wgpu_ = std::move(*wg);
        return {};
    };
    if (opt_.load.empty())
        if (auto r = make_water(); !r) return r;
    // The model packs, in models/ beside the program.
    const char* base = SDL_GetBasePath();
    const std::string models = std::string(base ? base : "") + "models";
    auto rd = Renderer::create(d, *load_ring_, *srv_, *sim_, jobs_.get(), load_w_, load_h_, models,
                               [&](LoadStage s) { (void)stage(s); }, opt_.fleet.value_or(machines::one_of_each()));
    if (!rd) return std::unexpected("3D view: " + err(rd.error()));
    renderer_ = std::move(*rd);
    if (!stage(LoadStage::nature)) return stopped;
    // As main.ts: the forest first (its trunks on one fixed body), on the trees the renderer placed.
    if (const auto* veg = renderer_->vegetation(); veg && !renderer_->trees().empty()) {
        try {
            forest_ = std::make_unique<scenery::Forest>(sim_->physics(), sim_->terrain(), renderer_->trees(), *veg, [this] {
                return std::uniform_real_distribution<double>(0, 1)(random_);
            });
            if (mapgen::highland()) forest_->linger = 6;
            if (opt_.look && opt_.fell > 0) {
                forest_->linger = 1;
                bool other = false;
                for (size_t i = 0; i < forest_->trees.size(); ++i) {
                    const auto& t = forest_->trees[i];
                    if (std::hypot(t.x - opt_.look->first, t.z - opt_.look->second) < opt_.fell && (other = !other)) forest_->topple(int(i), 1, 0.4);
                }
            }
        } catch (const std::exception& e) {
            return std::unexpected(std::string("forest: ") + e.what());
        }
    }
    // As main.ts: the boulders (bodies, asleep where they are seated) and the bedded rocks before the machines;
    // the boulders surface after each physics step.
    if (const auto shapes = renderer_->rock_shapes(); !shapes.empty()) {
        try {
            boulders_ = std::make_unique<scenery::Boulders>(sim_->physics(), sim_->terrain(), shapes, false,
                                                             mapgen::highland() ? scenery::Boulders::GAME_MAX : scenery::Boulders::DUG_MAX);
            boulders_->dug_groups = scenery::Boulders::DUG_DEBRIS;
            rocks_ = std::make_unique<scenery::Rocks>(sim_->physics(), sim_->terrain(), shapes);
        } catch (const std::exception& e) {
            return std::unexpected(std::string("boulders: ") + e.what());
        }
    }
    // As main.ts: the props (the yard, the farm, the fences, the power line, the bridge) before the machines.
    if (!stage(LoadStage::props)) return stopped;
    try {
        props_ = std::make_unique<scenery::Props>(sim_->physics(), sim_->terrain());
        crops_ = std::make_unique<scenery::Crops>(sim_->terrain());
    } catch (const std::exception& e) {
        return std::unexpected(std::string("props: ") + e.what());
    }
    if (auto r = renderer_->set_props(*load_ring_, *props_, *crops_); !r) return std::unexpected("props (meshes): " + err(r.error()));
    // As main.ts: the grass and flowers round the view, the bushes over the map.
    cover_ = std::make_unique<scenery::GroundCover>(sim_->terrain());
    if (auto r = update_props(); !r) return std::unexpected(r.error());
    // After each physics step, as main.ts: the boulders surface, then the forest (trees smashed, struck, dug
    // out; logs bent and broken), then the props (what the machines broke).
    sim_->after_physics = [this](sim::World& world) {
        if (guest()) {  // the host's game moves and breaks everything (net/scene_sync.hpp); the logs still lie here
            static const std::vector<scenery::TreeHitter> nobody;
            if (forest_) forest_->step(sim::World::STEP, nobody);
            return;
        }
        if (boulders_) boulders_->surface(world.terrain(), sim::World::STEP);
        if (breaking_) breaking_->hold(sim::World::STEP);
        if (forest_) forest_->step(sim::World::STEP, tree_hitters_);
        if (props_ && driven_) driven_->hanging(props_->hanging);
        if (props_) props_->step(sim::World::STEP, tree_hitters_);
    };
    // The driving machines on the fleet's rigs, stepped where the browser steps its machines.
    if (!stage(LoadStage::engines)) return stopped;
    if (auto* fleet = renderer_->fleet()) {
        try {
            driven_ = std::make_unique<machines::Driven>(*sim_, *fleet);
            if (auto r = make_copies(models); !r) return r;
        } catch (const std::exception& e) {
            return std::unexpected(std::string("machines: ") + e.what());
        }
        if (driven_->empty()) driven_.reset();
    }
    // The prints (traces.ts): one set on this ground, touched by every machine's tyres and tracks, drawn from now on.
    traces_.attach([this](double x, double z) { return sim_->terrain().height_at(x, z); });
    if (driven_)
        for (const auto& e : driven_->entries()) wire_traces(e);
    if (auto r = renderer_->set_traces(*load_ring_, traces_); !r) return std::unexpected("prints: " + err(r.error()));
    // The rock breaker's blows.
    bedded_gone_ = 0;
    chips_.clear();
    if (driven_ && boulders_) {
        breaking_ = std::make_unique<scenery::Breaking>(sim_->physics(), *boulders_, rocks_.get());
        breaking_->on_break = [this](const three::Vec3& at, double volume) { throw_chips(at, volume); };
        for (const auto& e : driven_->entries()) wire_breaker(e);
        if (opt_.drive && opt_.machine == "breaker") driven_->put("breaker", -187, -235, 0, sim_->terrain());  // before a wall of rock
        if (opt_.drive && opt_.machine == "walker") driven_->put("walker", 32, 144, std::numbers::pi / 2, sim_->terrain(), machines::walker2::GROUND + 0.1);  // a meadow, to be heaped
    }
    // The stones the machines turn up come out as boulders; the grains report the native soil buckets cut.
    if (driven_ && boulders_) {
        driven_->stones().spawn_boulder = [this](double x, double y, double z, double s, double vx, double vy, double vz) {
            return boulders_->spawn(x, y, z, s, vx, vy, vz) != nullptr;
        };
        sim_->grains().on_native_cut = [this](double x, double y, double z, double vol, double spread) {
            driven_->stones().from_bucket(x, y, z, vol, spread);
        };
    }
    // What fells trees and breaks props (main.ts treeHitters): every machine's tools, then the machines that have none.
    if (driven_) {
        for (const auto& e : driven_->entries()) wire_tools(e);
        for (const auto& e : driven_->entries()) wire_body(e);
    }
    if (forest_) sim_->before_physics = [this](sim::World&) { if (!guest()) forest_->before_step(tree_hitters_); };
    // --bench: the browser's scenarios drive the machines (their controls follow the fixed steps, bench.ts).
    if (!opt_.bench.empty()) {
        if (!driven_) return std::unexpected("--bench needs the machines (models/ beside dirt_native.exe)");
        bench_ = std::make_unique<bench::Bench>(*sim_, *driven_, opt_.bench, opt_.bench_scale);
        if (!bench_->unknown().empty()) return std::unexpected("--bench: no scenario called " + bench_->unknown()[0]);
        sim_->after_step = [this](sim::World&) { bench_->after_step(); };
    }
    sim_->before_step = [this](sim::World& world) {
        // The scripted trench (a test scene, not gameplay) runs only in the smoke runs, which check it.
        if (opt_.smoke_frames && opt_.load.empty()) demo_(world, world.stats().steps);
        if (bench_ && driven_) {
            // main.ts: the benchmark's controls replace the player's, then the active machine's gear applies.
            controls_ = bench_->before_step();
            hud::apply_gear(driven_->active(), gears_[driven_->active_index()], controls_);
        }
        if (net_) net_->drive();  // the host: each guest's controls into its machine
        if (driven_ && !guest()) driven_->step(sim::World::STEP, controls_);  // a guest's machines are the host's
    };
    if (!opt_.machine.empty()) {
        size_t i = 0;
        while (driven_ && i < driven_->size() && driven_->at(i).name != opt_.machine) ++i;
        if (!driven_ || i == driven_->size()) return std::unexpected("--machine: no machine called " + opt_.machine);
        driven_->select(i);
    }
    follow_ = opt_.drive && driven_;
    if (driven_) gears_.assign(driven_->size(), {});
    // The sound: sounds/ beside the program; a device unless this is a smoke run (which renders it into nothing).
    if (!stage(LoadStage::sound)) return stopped;
    if (driven_) {
        const char* sb = SDL_GetBasePath();
        sound_ = GameSound::create(std::string(sb ? sb : "") + "sounds", *driven_, !opt_.smoke_frames, sound_error_);
        if (!sound_error_.empty()) SDL_Log("sound: %s", sound_error_.c_str());
    }
    show_overlay_ = !driven_;  // the engine's diagnostics on F1 once there is a game HUD
    // The player's settings (smoke runs keep the defaults, and save nothing).
    if (!opt_.smoke_frames && !bench_) settings_ = Settings::load();  // a benchmark runs on the defaults, as every run
    if (!opt_.graphics.empty()) settings_.quality = opt_.graphics;
    if (!stage(LoadStage::pictures)) return stopped;
    if (!opt_.load.empty()) {
        auto file = save::read_file(opt_.load);
        if (!file) return std::unexpected(file.error());
        const auto open = save::open(*file);
        if (!open) return std::unexpected(open.error());
        auto to = parts();
        if (auto r = save::apply(*open, to); !r) return r;
        loaded_ = open->info;
        played_s_ = loaded_.played;
        for (size_t i = 0; i < gears_.size() && i < loaded_.gears.size(); ++i) gears_[i].gear = std::clamp(int(loaded_.gears[i]), 1, 4);
        if (auto r = make_water(); !r) return r;
        if (auto r = update_props(); !r) return r;
    }
    // The garage at the start, behind the loading screen while the machines' pictures are taken (not in smoke
    // runs, unless --garage).
    // (A room's smoke runs take them too, as a player's game does.)
    if (driven_ && !bench_ && (!opt_.smoke_frames || opt_.garage || opt_.host || !opt_.join.empty())) {
        for (size_t i = 0; i < driven_->originals(); ++i) {  // one picture a type
            auto& e = driven_->at(i);
            screens::Card c;
            c.info = hud::info_of(e);
            if (auto mp = sim_->physics().read_mass_props(e.machine->body)) c.mass_t = (*mp)[0] / 1000.0;
            cards_.push_back(c);
        }
        constexpr uint32_t kW = 156 * 2, kH = 96 * 2;
        auto t = d.texture2d(kW, kH * uint32_t(cards_.size()), DXGI_FORMAT_R8G8B8A8_UNORM, D3D12_RESOURCE_FLAG_NONE,
                             D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, L"machine pictures");
        auto slot = srv_->alloc();
        if (t && slot && load_w_ >= kW && load_h_ >= kH) {
            thumbs_ = std::move(*t);
            D3D12_SHADER_RESOURCE_VIEW_DESC sv{};
            sv.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
            sv.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
            // The view's alpha says what each pixel shows (scene.hlsl): the pictures are opaque.
            sv.Shader4ComponentMapping = D3D12_ENCODE_SHADER_4_COMPONENT_MAPPING(0, 1, 2, D3D12_SHADER_COMPONENT_MAPPING_FORCE_VALUE_1);
            sv.Texture2D.MipLevels = 1;
            d.raw()->CreateShaderResourceView(thumbs_.get(), &sv, slot->cpu);
            for (size_t i = 0; i < cards_.size(); ++i) {
                cards_[i].picture = ImTextureID(slot->gpu.ptr);
                cards_[i].uv0 = {0, float(i) / float(cards_.size())};
                cards_[i].uv1 = {1, float(i + 1) / float(cards_.size())};
            }
            shooting_ = true;
        }
        garage_.open = true;
        garage_.selected = driven_->active_index();
        radii_.assign(driven_->size(), 0);
    }
    if (driven_ && !bench_) {  // the map view (not in benchmarks: the browser has none)
        map_ = std::make_unique<MapView>();
        if (auto r = map_->create(d, *srv_); !r) return std::unexpected(err(r.error()));
        map_->update(0, sim_->terrain(), sim_->depths(), true);
        map_->full = opt_.map_open;
        if (mapgen::highland() && (!opt_.smoke_frames || opt_.mission)) {
            mission_ = std::make_unique<mission::Mission>();
            map_->path = mission_->route();
            if (loaded_.mission) {
                const auto& l = loaded_;
                mission_->adopt({l.progress, l.best, l.held, l.elapsed, l.front_x, l.front_z, l.canal, l.joined, l.won});
                mission_ui_.briefing = false;
            }
        }
    }
    auto gb = d.buffer(uint64_t(kFrames) * kMaxViewGrains * 16, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ,
                       D3D12_RESOURCE_FLAG_NONE, L"view grains");
    if (!gb) return std::unexpected(err(gb.error()));
    view_grains_buf_ = std::move(*gb);
    void* p = nullptr;
    D3D12_RANGE none{0, 0};
    if (auto r = gpu::check(view_grains_buf_.res->Map(0, &none, &p), "Map view grains"); !r) return std::unexpected(err(r.error()));
    view_grains_map_ = static_cast<float*>(p);
    return {};
}

/// Back on the main thread, the game made: what touches the window, the interface, the render targets or the network.
std::expected<void, std::string> App::finish_world() {
    if (swap_->width() != load_w_ || swap_->height() != load_h_)  // the window changed size meanwhile
        if (auto r = renderer_->resize(swap_->width(), swap_->height()); !r) return std::unexpected("3D view: " + err(r.error()));
    settings_.fullscreen = is_fullscreen();
    apply_settings();
    if (opt_.fleet) menu_.room = *opt_.fleet;
    else if (machines::Counts c{}; settings_.room.size() == c.size()) {  // the last room's
        for (size_t i = 0; i < c.size(); ++i) c[i] = uint8_t(settings_.room[i] - '0');
        if (machines::fits(c)) menu_.room = c;
    }
    if (driven_ && !bench_ && (opt_.host || !opt_.join.empty())) {
        if (garage_.open) drive_selected();  // straight into the game
        net_later_ = true;  // once the vehicles' pictures are taken: from then on a guest's machines stand where the host has them
    }
    if (!opt_.load.empty() && driven_) {  // straight back into the saved game
        garage_.selected = driven_->active_index();
        drive_selected();
        cam_.yaw = loaded_.yaw;
        cam_.pitch = std::clamp(double(loaded_.pitch), 0.05, 1.35);
        cam_.dist = std::clamp(double(loaded_.dist), 5.0, 70.0);
        help_ = false;
        tell("Game loaded");
    }
    if (!opt_.notice.empty()) SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_WARNING, "Dirt Sandbox", opt_.notice.c_str(), window_);
    opt_.notice.clear();
    for (int i = 0; i < save::kSlots && !opt_.smoke_frames; ++i) {
        std::error_code ec;
        garage_.saves = garage_.saves || std::filesystem::exists(save::file_path(slot_file(i)), ec);
    }
    // The camera starts on the demo's trench, as the browser's starts on the excavator (--look: elsewhere, from
    // farther away).
    if (opt_.look) cam_.dist = opt_.look_dist > 0 ? opt_.look_dist : 28;
    if (opt_.look_yaw) cam_.yaw = *opt_.look_yaw * std::numbers::pi / 180;
    if (opt_.look_pitch) cam_.pitch = *opt_.look_pitch * std::numbers::pi / 180;
    {
        const auto [ax, az] = look_at_xz();
        cam_.target = {ax, sim_->terrain().height_at(ax, az) + 2.2, az};
    }
    if (!opt_.load.empty() && driven_) {
        const auto t = machine_pos(driven_->active_index());
        cam_.target = {t[0], t[1] + 2.2, t[2]};
    }
    return {};
}

App::~App() {
    if (dev_) (void)dev_->wait_idle();
    if (imgui_) {
        ImGui_ImplDX12_Shutdown();
        ImGui_ImplSDL3_Shutdown();
        ImGui::DestroyContext();
    }
    if (bodies_map_) bodies_.res->Unmap(0, nullptr);
    if (grains_map_) grains_buf_.res->Unmap(0, nullptr);
    if (view_grains_map_) view_grains_buf_.res->Unmap(0, nullptr);
    sound_.reset();  // before SDL_Quit
    // The world's GPU half and its grain solver go before the device.
    renderer_.reset();
    wgpu_.reset();
    sim_.reset();
    // GPU objects go before the window they present to.
    swap_.reset();
    if (window_) SDL_DestroyWindow(window_);
    SDL_Quit();
}

gpu::Result<> App::create_scene_texture(uint32_t w, uint32_t h) {
    auto t = dev_->texture2d(w, h, DXGI_FORMAT_R8G8B8A8_UNORM, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS,
                             D3D12_RESOURCE_STATE_UNORDERED_ACCESS, L"diagnostic view");
    if (!t) return std::unexpected(t.error());
    scene_ = std::move(*t);
    D3D12_UNORDERED_ACCESS_VIEW_DESC u{};
    u.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    u.ViewDimension = D3D12_UAV_DIMENSION_TEXTURE2D;
    dev_->raw()->CreateUnorderedAccessView(scene_.get(), nullptr, &u, scene_uav_.cpu);
    D3D12_SHADER_RESOURCE_VIEW_DESC s{};
    s.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    s.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
    s.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    s.Texture2D.MipLevels = 1;
    dev_->raw()->CreateShaderResourceView(scene_.get(), &s, scene_srv_.cpu);
    return {};
}

/// FULL SCREEN: the window without borders over its whole screen, at the desktop's own resolution (no mode switch, so
/// Alt+Tab is instant). F11 or Alt+Enter, or the settings.
bool App::is_fullscreen() const { return (SDL_GetWindowFlags(window_) & SDL_WINDOW_FULLSCREEN) != 0; }
void App::set_fullscreen(bool on) {
    if (!SDL_SetWindowFullscreen(window_, on)) SDL_Log("full screen: %s", SDL_GetError());
    SDL_SyncWindow(window_);  // its new size comes as an event, as any resize
}
bool App::fullscreen_key(const SDL_Event& e) {
    if (e.type != SDL_EVENT_KEY_DOWN || e.key.repeat) return false;
    return e.key.key == SDLK_F11 || (e.key.scancode == SDL_SCANCODE_RETURN && (e.key.mod & SDL_KMOD_ALT));
}

int App::run() {
    if (quit_ && !sim_ready()) return 0;  // closed while it was loading
    uint64_t last = SDL_GetPerformanceCounter();
    const double freq = double(SDL_GetPerformanceFrequency());
    while (!quit_) {
        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            {
                // The interface is laid out in a smaller window (INTERFACE SIZE): the pointer in its units.
                SDL_Event u = e;
                const float k = float(1 / ui_scale_);
                if (u.type == SDL_EVENT_MOUSE_MOTION) {
                    u.motion.x *= k, u.motion.y *= k, u.motion.xrel *= k, u.motion.yrel *= k;
                } else if (u.type == SDL_EVENT_MOUSE_BUTTON_DOWN || u.type == SDL_EVENT_MOUSE_BUTTON_UP) {
                    u.button.x *= k, u.button.y *= k;
                } else if (u.type == SDL_EVENT_MOUSE_WHEEL) {
                    u.wheel.mouse_x *= k, u.wheel.mouse_y *= k;
                }
                ImGui_ImplSDL3_ProcessEvent(&u);
            }
            switch (e.type) {
                case SDL_EVENT_QUIT:
                case SDL_EVENT_WINDOW_CLOSE_REQUESTED: quit_ = true; break;
                case SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED: {
                    const uint32_t w = uint32_t(std::max(e.window.data1, 1)), h = uint32_t(std::max(e.window.data2, 1));
                    if (auto r = swap_->resize(*dev_, w, h); !r) {
                        failures_.push_back("resize: " + err(r.error()));
                        quit_ = true;
                    } else if (auto r2 = create_scene_texture(w, h); !r2) {
                        failures_.push_back("resize: " + err(r2.error()));
                        quit_ = true;
                    } else if (renderer_) {
                        if (auto r3 = renderer_->resize(w, h); !r3) {
                            failures_.push_back("resize: " + err(r3.error()));
                            quit_ = true;
                        }
                    }
                    break;
                }
                case SDL_EVENT_MOUSE_MOTION:
                    // Orbit with either button held, as the browser (input.ts).
                    if ((e.motion.state & (SDL_BUTTON_LMASK | SDL_BUTTON_RMASK)) && !loading() && !ImGui::GetIO().WantCaptureMouse)
                        cam_.orbit(e.motion.xrel * settings_.sensitivity,
                                   e.motion.yrel * settings_.sensitivity * (settings_.invert_y ? -1 : 1), 0);
                    break;
                case SDL_EVENT_MOUSE_WHEEL:
                    // A wheel notch is about 100 pixels of the browser's deltaY (positive away from the user).
                    if (!ImGui::GetIO().WantCaptureMouse) cam_.orbit(0, 0, -e.wheel.y * 100.0);
                    break;
                case SDL_EVENT_KEY_DOWN:
                    if (fullscreen_key(e)) {
                        settings_.fullscreen = !is_fullscreen();
                        settings_changed();
                    } else if (e.key.key == SDLK_ESCAPE) escape();
                    else if (e.key.key == SDLK_F1) show_overlay_ = !show_overlay_;
                    else if (driven_ && !world_ && (loading() || menu_.open)) {
                        // The menu takes its own keys; the loading screen none.
                    } else if (driven_ && !world_ && garage_.open) {
                        // welcome.ts: arrows browse the fleet, Enter drives the one chosen.
                        const auto sc = e.key.scancode;
                        const size_t n = cards_.size();
                        if ((sc == SDL_SCANCODE_RIGHT || sc == SDL_SCANCODE_LEFT) && n) {
                            garage_.selected = (garage_.selected + (sc == SDL_SCANCODE_RIGHT ? 1 : n - 1)) % n;
                            garage_.scroll = true;
                            driven_->select(garage_.selected);
                        } else if (sc == SDL_SCANCODE_RETURN || sc == SDL_SCANCODE_KP_ENTER) drive_selected();
                    }
                    else if (e.key.key == SDLK_R && world_) (void)world_->reset();
                    else if (e.key.scancode == SDL_SCANCODE_RETURN && mission_ && mission_ui_.card_open()) mission_ui_.enter();
                    else if ((e.key.scancode == SDL_SCANCODE_V || e.key.scancode == SDL_SCANCODE_TAB) && driven_) {
                        next_machine();  // the browser's machine switch (input.ts: KeyV, Tab)
                        follow_ = true;
                    } else if (e.key.key == SDLK_F2 || (e.key.key == SDLK_V && !driven_)) opt_.vsync = !opt_.vsync;
                    else if (e.key.scancode == SDL_SCANCODE_X && !e.key.repeat) {  // input.ts: KeyX
                        settings_.contours = !settings_.contours;
                        settings_changed();
                    }
                    else if (e.key.scancode == SDL_SCANCODE_C && driven_ && (driven_->active().backhoe || driven_->active().excavator) && !e.key.repeat) {
                        // input.ts: KeyC turns the backhoe's seat round; the rock handler changes its grapple. A control like the
                        // others (Input::aux3), held long enough to reach a host; a guest's own copy only shows the seat.
                        change_until_ = SDL_GetTicks() + 250;
                        if (guest() && driven_->active().backhoe) driven_->active().backhoe->toggle_seat();
                    }
                    else if (driven_ && !e.key.repeat) {
                        // input.ts: Digit1-4 gears, KeyF cruise, KeyR reset, KeyH help, KeyM mute (by key position).
                        auto& g = gears_[driven_->active_index()];
                        const auto sc = e.key.scancode;
                        if (sc >= SDL_SCANCODE_1 && sc <= SDL_SCANCODE_4) g.gear = int(sc - SDL_SCANCODE_1) + 1;
                        else if (sc == SDL_SCANCODE_F) g.cruise = !g.cruise;
                        else if (sc == SDL_SCANCODE_R) (e.key.mod & SDL_KMOD_SHIFT) ? hangar_mine() : reset_mine();
                        else if (sc == SDL_SCANCODE_H) help_ = !help_;
                        else if (sc == SDL_SCANCODE_P && map_) map_->full = !map_->full;
                        else if (sc == SDL_SCANCODE_M) {
                            settings_.muted = !settings_.muted;
                            settings_changed();
                        }
                    }
                    break;
                default: break;
            }
        }
        if (SDL_GetWindowFlags(window_) & SDL_WINDOW_MINIMIZED) {
            SDL_Delay(16);
            last = SDL_GetPerformanceCounter();
            continue;
        }
        const uint64_t now = SDL_GetPerformanceCounter();
        const double wall_ms = double(now - last) * 1000.0 / freq;                // measured, in every mode
        wall_s_ = wall_ms / 1000.0;
        // Smoke runs are deterministic; the menu holds the game still (main.ts: nothing simulated, still drawn).
        const double dt = menu_.open ? 0.0 : opt_.smoke_frames ? kStep : double(now - last) / freq;
        last = now;
        const uint64_t steps_before = steps_;
        if (auto r = frame(dt); !r) {
            failures_.push_back("frame: " + err(r.error()));
            // A lost device (driver reset, hang, card removed) says why, in words, rather than closing silently.
            if (const HRESULT why = dev_->removed_reason(); why != S_OK) {
                device_lost_ = gpu::req::removed_reason(uint32_t(why));
                failures_.push_back("device lost: " + device_lost_);
                const auto msg = gpu::req::removed_message(uint32_t(why), dev_->info().vendor_id);
                std::fprintf(stderr, "%s\n", msg.c_str());
                if (!opt_.smoke_frames) SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_ERROR, "Dirt Sandbox", msg.c_str(), window_);
            }
            break;
        }
        // A multiplayer smoke run (docs/NATIVE_MULTIPLAYER.md) counts its frames once the other player is there,
        // and ends when that player has gone.
        if (opt_.smoke_frames && (opt_.host || !opt_.join.empty()) &&
            !(net_ && net_->phase() == NetSession::Phase::playing && net_->players().size() >= 2)) {
            if (net_seen_peer_) break;
            net_wait_s_ += wall_ms / 1000.0;
            if (net_wait_s_ > 300) {
                failures_.push_back(std::format("multiplayer: nobody to play with after {:.0f} s ({})", net_wait_s_, net_ ? net_->status() : "no session"));
                break;
            }
            continue;
        }
        // Both games drawn by one processor: Windows gave the guest nearly all of it (its window is in front), and the host,
        // whose world it is, a frame in seven seconds. So the guest leaves it alone half of the time.
        if (opt_.smoke_frames && guest() && dev_->info().software) SDL_Delay(uint32_t(std::min(wall_ms, 3000.0)));
        // A slow host's world has hardly moved in as many frames (two fixed steps each at most): the guest's last frames wait
        // until its machine has had the time to drive there, 5 minutes at most.
        if (opt_.smoke_frames > 60 && guest() && frames_ + 30 == opt_.smoke_frames && net_stats_.mine_moved <= 2.5 && net_wait_s_ < 300) net_wait_s_ += wall_ms / 1000.0;
        else ++frames_;
        if (opt_.smoke_frames && frames_ % 100 == 0) {  // how far a run came that is stopped for its time
            std::printf("frame %llu of %llu, %.0f s\n", static_cast<unsigned long long>(frames_), static_cast<unsigned long long>(opt_.smoke_frames), double(SDL_GetTicks()) / 1000);
            std::fflush(stdout);
        }
        if (opt_.smoke_frames && net_ && frames_ % 20 == 0) {  // where a two-player run spends its time
            std::printf("frame %llu, %.0f s: a frame %.0f ms, the world %.0f, waiting for the GPU %.0f, its work %.0f\n", static_cast<unsigned long long>(frames_),
                        double(SDL_GetTicks()) / 1000, wall_ms, last_world_ms_, wait_ms_, gpu_ms_);
            std::fflush(stdout);
        }
        if (opt_.smoke_frames && guest() && frames_ == 20) {  // the host's machine is taken: the other one of its type
            for (const auto& p : net_->players())
                if (p.id == 0 && p.machine >= 0) (void)take_machine(size_t(p.machine));
        }
        if (opt_.smoke_frames && opt_.drive && opt_.machine == "breaker" && boulders_ && breaking_) {  // two boulders beside it, chiselled
            static std::vector<uint32_t> beside;
            if (frames_ == 10)
                for (const double x : {-191.5, -182.5})
                    if (const auto* it = boulders_->spawn(x, sim_->terrain().height_at(x, -233) + 1.2, -233, 1, 0, 0, 0, 2.5)) beside.push_back(it->id);
            if (frames_ == 60)
                for (const uint32_t id : beside)
                    for (const double dx : {-0.45, 0.4, 0.0}) {
                        size_t k = 0;
                        while (k < boulders_->items.size() && boulders_->items[k].id != id) ++k;
                        if (k == boulders_->items.size()) break;
                        const auto p = boulders_->read_poses();
                        const double px = p[k * 7], py = p[k * 7 + 1], pz = p[k * 7 + 2];
                        int blows = 0;
                        for (double y = py + 1.6; y > py && blows < 6; y -= blows ? 0 : 0.04) {
                            if (breaking_->strike(sim_->terrain(), {px + dx, y, pz}, {0, -1, 0})) ++blows;
                            else if (blows) break;
                        }
                    }
        }
        if (opt_.smoke_frames && opt_.drive && opt_.machine == "walker" && frames_ == 5) {  // heaps before it, each under one side
            for (int k = 0; k < 7; ++k)
                for (int i = 0; i < 40; ++i) {
                    const double a = i * 2.399963, r = 0.9 * std::sqrt((i + 0.5) / 40);
                    sim_->terrain().deposit_at(38.6 + k * 2.6 + r * std::cos(a), 144 + (k % 2 ? 2.6 : -2.6) + r * std::sin(a), 0.035);
                }
        }
        if (opt_.smoke_frames && opt_.drive && opt_.machine == "rock handler" && boulders_ && frames_ >= 120 && frames_ < 134) {  // what it is to take
            const auto& x = *driven_->active().excavator;
            const auto& at = x.rig.rig.at(x.rig.tool_node()).world;
            const double gx = at.e[12], gz = at.e[14], y = sim_->terrain().height_at(gx, gz);
            const int k = int(frames_) - 120;
            if (opt_.sorting) (void)boulders_->chip(gx + ((k * 7) % 5 - 2) * 0.22, y + 0.3 + 0.12 * k, gz + ((k * 3) % 5 - 2) * 0.22, 0.12 + 0.03 * (k % 6), 0, 0, 0);
            else if (k == 0) (void)boulders_->spawn(gx, y + 0.9, gz, 1.05);
        }
        if (!garage_.open && !loading()) played_s_ += dt;
        const double ms = double(SDL_GetPerformanceCounter() - now) * 1000.0 / freq;
        cpu_frame_ms_ += (ms - cpu_frame_ms_) * 0.05;
        frame_ms_ += (wall_ms - frame_ms_) * 0.05;
        measure(wall_ms, ms, steps_before);
        // Automatic resolution (main.ts): not while a menu, the garage or the loading screen is up (their frames
        // say little), nor in smoke runs and benchmarks (held, as bench.ts holds it).
        if (auto_scale_ && renderer_ && !bench_ && !opt_.smoke_frames && !menu_.open && !garage_.open && !loading() && wall_ms < 500 &&
            auto_scale_->update(wall_ms / 1000, std::max(0.0, ms - wait_ms_))) {
            set_render_scale(auto_scale_->scale);
            menu_.auto_level = quality::auto_label(*preset_, auto_scale_->scale);
        }
        if (bench_) {
            bench_frame(wall_ms, ms);
            if (bench_->done()) break;
        }
        if (opt_.smoke_frames && frames_ >= opt_.smoke_frames) break;
        FrameMark;
    }

    if (opt_.smoke_frames && !reload_) {  // (a guest off to make the room's vehicles has checked nothing yet)
        if (auto r = capture_check(); !r) failures_.push_back("capture: " + err(r.error()));
        smoke_checks();
        if (!opt_.save_load.empty() && opt_.load.empty() && failures_.empty()) {
            if (auto r = save_game(opt_.save_load); !r) failures_.push_back("save: " + r.error());
            else if (auto l = load_game_file(opt_.save_load); !l) failures_.push_back("load: " + l.error());
        }
    }
    for (const auto& f : failures_) std::fprintf(stderr, "smoke check failed: %s\n", f.c_str());
    const int code = failures_.empty() ? 0 : 1;
    write_report(code);
    return code;
}

void App::read_controls() {
    // input.ts: W/S throttle, A/D steer, E/Q swing, I/K the boom (a dump truck's body), J/L the stick, U/O
    // the bucket, by key position (event.code), so the same keys on AZERTY. With --drive, the first machine drives itself.
    controls_ = {};
    if (!driven_) return;
    // In the garage and while loading the machines stand idle (main.ts: idle input while not playing).
    if (garage_.open || loading()) return;
    read_keys();
    if (guest()) {
        // The host drives this player's machine: the sticks as pressed, the gear and cruise as chosen (S still
        // ends cruise here, as it does there).
        machines::Input geared = controls_;
        auto& g = gears_[driven_->active_index()];
        hud::apply_gear(driven_->active(), g, geared);
        net_->set_controls(controls_, g);
        controls_ = {};
        return;
    }
    // main.ts applyGear: the active machine's gear and cruise control.
    hud::apply_gear(driven_->active(), gears_[driven_->active_index()], controls_);
}

/// Splinters flying off where the chisel strikes.
void App::throw_chips(const three::Vec3& at, double volume) {
    auto r = [this] { return std::uniform_real_distribution<double>(0, 1)(random_); };
    const int n = std::min(14, 3 + int(volume * 60));
    for (int k = 0; k < n && chips_.size() < 160; ++k) {
        const double a = r() * 6.2832, out = 0.8 + r() * 2.2;
        chips_.push_back({{at.x + std::cos(a) * 0.15, at.y + 0.25, at.z + std::sin(a) * 0.15},
                          {std::cos(a) * out, 1.5 + r() * 2.8, std::sin(a) * out},
                          scenery::quat_from_euler(r() * 3, r() * 3, r() * 3),
                          0.02 + 0.05 * r() * r(),
                          0,
                          uint32_t(r() * 3.99)});
    }
}

void App::read_keys() {
    if (bench_) return;  // the benchmark's controls, set each step
    if (opt_.drive && driven_->active().trencher) {  // it digs: the boom down, then backing away
        controls_.boom = -1;
        controls_.throttle = driven_->active().trencher->boom > 20 * std::numbers::pi / 180 ? -1 : 0;
        return;
    }
    if (opt_.drive && driven_->active().name == "excavator90") {  // it digs: out, down, in, rolled up and lifted (deg, till frame)
        constexpr double POSES[5][4] = {{20, -65, -60, 270}, {9, -70, -55, 400}, {13, -100, -75, 520}, {16, -105, -89, 580}, {35, -105, -108, 1e9}};
        const auto& x = *driven_->active().excavator;
        size_t p = 0;
        while (double(frames_) > POSES[p][3]) ++p;
        auto lever = [](double to, double rad) { return std::clamp((to - rad * 180 / std::numbers::pi) / 4, -1.0, 1.0); };
        controls_.boom = lever(POSES[p][0], x.boom_j.angle);
        controls_.stick = lever(POSES[p][1], x.stick_j.angle);
        controls_.bucket = lever(POSES[p][2], x.bucket_j.angle);
        return;
    }
    if (opt_.drive && driven_->active().name == "breaker") {  // it works: the hammer on, the chisel down on the rock, along it
        const auto& x = *driven_->active().excavator;
        controls_.aux1 = frames_ > 30 && !x.hammering ? 1 : 0;
        const int turn = int(frames_) % 178;
        const bool back = int(frames_) / 178 % 2;
        controls_.boom = turn < 100 ? -0.6 : turn < 136 ? 0.8 : 0;
        controls_.swing = turn < 136 ? 0 : back ? -0.6 : 0.6;
        controls_.stick = turn >= 136 && back ? 0.5 : 0;
        return;
    }
    if (opt_.drive && driven_->active().name == "rock handler") {
        help_ = false;  // (it would cover the grapple)
        // It works: over the rocks laid out before it, jaws shut, up and round
        auto& x = *driven_->active().excavator;
        const bool sort = opt_.sorting;
        auto lever = [](double to, double rad) { return std::clamp((to - rad * 180 / std::numbers::pi) / 4, -1.0, 1.0); };
        const auto& at = x.rig.rig.at(x.rig.tool_node()).world;
        const double over = at.e[13] - sim_->terrain().height_at(at.e[12], at.e[14]);
        controls_ = {};
        controls_.aux3 = sort && frames_ < 20 ? 1 : 0;
        const bool have = !x.grip->held.empty();
        if (have || frames_ < 200) {
            controls_.boom = lever(50, x.boom_j.angle);
            controls_.stick = lever(have ? -62 : -80, x.stick_j.angle);
            controls_.aux1 = have ? 0 : -1;
            controls_.swing = have && over > 3.4 ? std::clamp((0.7 - x.swing.angle) * 2, -1.0, 1.0) : 0;
        } else if (over > (sort ? 2.0 : 2.2) && !handling_) controls_.boom = -std::clamp(over - 2, 0.2, 1.0);
        else {
            handling_ = true;
            controls_.aux1 = 1;
        }
        return;
    }
    if (opt_.drive && driven_->active().name == "walker") {  // over the heaps, its arm lifted clear of them
        help_ = false;
        const auto& x = *driven_->active().excavator;
        auto lever = [](double to, double rad) { return std::clamp((to - rad * 180 / std::numbers::pi) / 4, -1.0, 1.0); };
        controls_ = {};
        controls_.boom = lever(35, x.boom_j.angle);
        controls_.throttle = frames_ > 10 ? 1 : 0;
        return;
    }
    if (opt_.drive && driven_->active().name == "dozer BZ-72") {  // it works: ripper and blade into the ground, then ahead
        const auto& x = *driven_->active().dozer;
        controls_.aux2 = x.rip_depth < 0.5 && frames_ < 300 ? -1 : 0;
        controls_.boom = x.j[0] > -0.035 && frames_ < 120 ? -1 : 0;
        controls_.throttle = frames_ > 60 ? 0.7 : 0;
        return;
    }
    if (opt_.drive) {
        controls_.throttle = 1;
        controls_.steer = 0.25;  // D a quarter: a gentle turn, clear of the HT-30
        return;
    }
    if (ImGui::GetIO().WantCaptureKeyboard) return;
    const bool* k = SDL_GetKeyboardState(nullptr);
    auto axis = [&](SDL_Scancode neg, SDL_Scancode pos) { return (k[pos] ? 1.0 : 0.0) - (k[neg] ? 1.0 : 0.0); };
    controls_.throttle = axis(SDL_SCANCODE_S, SDL_SCANCODE_W);
    controls_.steer = axis(SDL_SCANCODE_A, SDL_SCANCODE_D);
    controls_.swing = axis(SDL_SCANCODE_E, SDL_SCANCODE_Q);
    controls_.boom = axis(SDL_SCANCODE_K, SDL_SCANCODE_I);
    controls_.stick = axis(SDL_SCANCODE_J, SDL_SCANCODE_L);
    controls_.bucket = axis(SDL_SCANCODE_U, SDL_SCANCODE_O);
    controls_.aux1 = axis(SDL_SCANCODE_G, SDL_SCANCODE_T);  // input.ts: blade push, stabilisers
    controls_.aux2 = axis(SDL_SCANCODE_N, SDL_SCANCODE_B);  // input.ts: ripper
    controls_.aux3 = SDL_GetTicks() < change_until_ ? 1 : 0;
    if (controls_.throttle != 0 || controls_.steer != 0 || controls_.swing != 0 || controls_.boom != 0 || controls_.stick != 0 ||
        controls_.bucket != 0 || controls_.aux1 != 0 || controls_.aux2 != 0)
        follow_ = true;
}

gpu::Result<> App::frame(double dt) {
    ZoneScopedN("Frame");
    const uint64_t t0 = SDL_GetPerformanceCounter();
    std::optional<std::array<int, 4>> surface;
    if (world_) {
        // Fixed 60 Hz simulation steps, at most 4 per frame (slower machines run slower, not unstable).
        accumulator_ = std::min(accumulator_ + dt, kStep * kMaxStepsPerFrame);
        while (accumulator_ >= kStep - 1e-9) {
            if (auto r = world_->step(); !r) return std::unexpected(gpu::Error{E_FAIL, "diagnostic world: " + err(r.error())});
            accumulator_ -= kStep;
            ++steps_;
        }
    } else {
        // The game's loop: its fixed steps (at most two a frame, as the browser), then the terrain's frame half.
        if (opt_.room && !room_shown_ && !loading()) {  // over the garage, its pictures taken (the menu holds the game)
            room_shown_ = true;
            menu_.show(screens::Page::room);
            menu_.playing = false;
        }
        if (net_later_ && !loading()) {
            net_later_ = false;
            start_net(opt_.host, opt_.host ? opt_.host_code : opt_.join, opt_.load.empty());
        }
        if (net_) net_frame();
        read_controls();
        dirt::Result<sim::World::Frame> fr;
        try {
            fr = sim_->frame(dt);
        } catch (const std::exception& e) {  // a machine's physics call failed (chassis.hpp must)
            return std::unexpected(gpu::Error{E_FAIL, std::string("machines: ") + e.what()});
        }
        if (!fr) return std::unexpected(gpu::Error{E_FAIL, "world: " + err(fr.error())});
        if (map_) map_->update(dt, sim_->terrain(), sim_->depths());
        if (mission_ && guest()) {
            for (const auto& ev : net_->take_events()) mission_ui_.push(ev);  // the host's mission
        } else if (mission_ && !mission_ui_.briefing && !garage_.open && !loading()) {
            const auto events = mission_->update(dt, sim_->depths());
            for (const auto& ev : events) mission_ui_.push(ev);
            if (net_) net_->mission_events(events);
        }
        if (driven_) {
            try {
                if (!guest()) driven_->sync();
                if (net_) net_->send(dt);  // the host: what moved; a guest: the machines posed as the host has them
            } catch (const std::exception& e) {
                return std::unexpected(gpu::Error{E_FAIL, std::string("machines: ") + e.what()});
            }
            smooth_machines(fr->steps);
            renderer_->machines_moved();
        }
        if (forest_) {
            try {
                // Per frame, as main.ts: where the ground changed (Terrain.update, the rect widened by 3), the chips.
                if (fr->surface) {
                    const auto& sr = *fr->surface;
                    forest_->on_surface_changed(sim_->terrain(), sr[0], sr[1], sr[2], sr[3]);
                }
                const auto& T = sim_->terrain();
                forest_->update(dt, [&T](double x, double z) { return T.height_at(x, z); });
                if (fr->steps > 0 || !forest_->chips.parts.empty()) renderer_->set_forest(*forest_);
            } catch (const std::exception& e) {
                return std::unexpected(gpu::Error{E_FAIL, std::string("forest: ") + e.what()});
            }
        }
        if (cover_ && fr->surface) {
            const auto& sr = *fr->surface;
            if (cover_->on_surface_changed(sim_->terrain(), sr[0], sr[1], sr[2], sr[3])) cover_dirty_ = true;
        }
        if (props_ && fr->surface) {
            try {
                const auto& sr = *fr->surface;
                props_->on_surface_changed(sim_->terrain(), sr[0], sr[1], sr[2], sr[3]);
                if (crops_->on_surface_changed(sim_->terrain(), sr[0], sr[1], sr[2], sr[3])) renderer_->set_crops(*crops_);
            } catch (const std::exception& e) {
                return std::unexpected(gpu::Error{E_FAIL, std::string("props: ") + e.what()});
            }
        }
        if (props_ && (fr->steps > 0 || guest()))
            if (auto r = update_props(); !r) return std::unexpected(gpu::Error{E_FAIL, r.error()});
        traces_.update(std::min(0.1, dt));  // per frame, as main.ts (its frame time, at most 0.1 s)
        if (boulders_ && (fr->steps > 0 || guest())) {
            try {
                if (rocks_) {
                    const size_t gone = size_t(std::count(rocks_->gone.begin(), rocks_->gone.end(), uint8_t(1)));
                    if (gone != bedded_gone_) renderer_->set_bedded_gone(rocks_->gone);
                    bedded_gone_ = gone;
                }
                if (chips_.empty()) renderer_->set_boulders(boulders_->items, boulders_->read_poses());
                else {
                    auto items = boulders_->items;
                    auto poses = boulders_->read_poses();
                    const double by = std::min(0.1, dt);
                    for (auto& c : chips_) {
                        c.age += by;
                        c.v.y -= 9.81 * by;
                        c.at.add(three::Vec3{c.v.x * by, c.v.y * by, c.v.z * by});
                        scenery::Boulders::Item it{};
                        it.variant = c.variant;
                        it.size = c.size * std::min(1.0, (1.6 - c.age) * 4);
                        it.colour = {1, 1, 1};
                        items.push_back(it);
                        for (double k : {c.at.x, c.at.y, c.at.z, c.q.x, c.q.y, c.q.z, c.q.w}) poses.push_back(float(k));
                    }
                    std::erase_if(chips_, [this](const Chip& c) { return c.age > 1.5 || c.at.y < sim_->terrain().height_at(c.at.x, c.at.z) - 0.1; });
                    renderer_->set_boulders(items, poses);
                }
            } catch (const std::exception& e) {
                return std::unexpected(gpu::Error{E_FAIL, std::string("boulders: ") + e.what()});
            }
        }
        steps_ += uint64_t(fr->steps);
        surface = fr->surface;
        if (sim_->grains().backend().lost())
            return std::unexpected(gpu::Error{E_FAIL, "the grain solver was lost" + (gpu_grains_ ? ": " + gpu_grains_->error() : std::string())});
    }
    const double wms = double(SDL_GetPerformanceCounter() - t0) * 1000.0 / double(SDL_GetPerformanceFrequency());
    world_ms_ += (wms - world_ms_) * 0.05;
    last_world_ms_ = wms;

    const uint32_t slot = ring_->slot();
    const uint64_t w0 = SDL_GetPerformanceCounter();
    auto cl_r = ring_->begin(*dev_);  // waits for this slot's previous frame on the GPU
    wait_ms_ = double(SDL_GetPerformanceCounter() - w0) * 1000.0 / double(SDL_GetPerformanceFrequency());
    if (!cl_r) return std::unexpected(cl_r.error());
    ID3D12GraphicsCommandList* cl = *cl_r;
    timer_->collect(slot);
    if (map_) map_->record(cl, slot);
    if (timer_->total_ms() > 0) gpu_ms_ += (timer_->total_ms() - gpu_ms_) * 0.05;

    ImGui_ImplDX12_NewFrame();
    ImGui_ImplSDL3_NewFrame();
    {
        // INTERFACE SIZE: ImGui lays the interface out in a window `ui_scale_` times smaller and draws it up to
        // the real one; its fonts are rasterised at the drawn size (ImGui 1.92+), so the text stays sharp.
        ImGuiIO& io = ImGui::GetIO();
        menu_.auto_ui = Settings::ui_scale_auto(io.DisplaySize.y);
        ui_scale_ = opt_.ui_scale > 0 ? opt_.ui_scale : settings_.ui_auto ? menu_.auto_ui : settings_.ui_scale;
        io.DisplaySize.x /= float(ui_scale_);
        io.DisplaySize.y /= float(ui_scale_);
        io.DisplayFramebufferScale.x *= float(ui_scale_);
        io.DisplayFramebufferScale.y *= float(ui_scale_);
        // The backend reads the pointer itself when it is off the window, in window pixels: off the window it is
        // off the interface, whatever the size.
        if (ui_scale_ != 1 && !SDL_GetMouseFocus()) io.AddMousePosEvent(-FLT_MAX, -FLT_MAX);
    }
    ImGui::NewFrame();
    if (!world_ && driven_) draw_screens();
    if (splash_on_ && !world_) {
        // The loading screen over the game until the garage's pictures are taken; then it fades away. A smoke run's
        // pictures are of the game: there it goes at once.
        const double done = loading() ? double(next_shot_) / double(cards_.size()) : 1;
        load_.part(done);
        if (!loading() && load_.stage() != LoadStage::done) load_.begin(LoadStage::done);
        splash_.update(wall_s_, load_.fraction(), !loading());
        if (splash_.gone() || ((opt_.smoke_frames || bench_) && !loading())) splash_on_ = false;
        else draw_splash(fonts_, art_, splash_, load_.label());
    }
    if (bench_) bench_panel();
    if (show_overlay_) {
        if (world_) overlay();
        else world_overlay();
    }
    ImGui::Render();

    ID3D12DescriptorHeap* heaps[] = {srv_->raw()};
    cl->SetDescriptorHeaps(1, heaps);
    if (auto r = world_ ? diag_view(cl, slot) : world_view(cl, slot, surface, dt); !r) return r;
    if (sound_ && !world_) {
        // audio.ts: quiet while the menu holds the game; the camera listens.
        ZoneScopedN("Sound");
        sound_->set_paused(menu_.open);
        GameSound::Listen l;
        l.dt = dt;
        l.wall = opt_.smoke_frames ? std::max(wall_s_, kStep) : wall_s_;  // (a fast screen's 60 frames are a second of sound too)
        l.eye[0] = listen_eye_.x; l.eye[1] = listen_eye_.y; l.eye[2] = listen_eye_.z;
        l.at[0] = listen_at_.x; l.at[1] = listen_at_.y; l.at[2] = listen_at_.z;
        l.driving = !garage_.open && !loading();
        l.controls = controls_;
        sound_->update(*sim_, l);
    }

    const uint32_t w = swap_->width(), h = swap_->height();
    scene_.transition(cl, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
    auto& back = swap_->back();
    back.transition(cl, D3D12_RESOURCE_STATE_RENDER_TARGET);
    {
        gpu::Marker m(cl, L"Blit and overlay");
        timer_->begin(cl, slot, "blit + overlay");
        const auto rtv = swap_->rtv();
        cl->OMSetRenderTargets(1, &rtv, FALSE, nullptr);
        D3D12_VIEWPORT vp{0, 0, float(w), float(h), 0, 1};
        D3D12_RECT sc{0, 0, LONG(w), LONG(h)};
        cl->RSSetViewports(1, &vp);
        cl->RSSetScissorRects(1, &sc);
        cl->SetGraphicsRootSignature(blit_.root.Get());
        cl->SetGraphicsRootDescriptorTable(0, scene_srv_.gpu);
        cl->SetPipelineState(blit_.pso.Get());
        cl->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        cl->DrawInstanced(3, 1, 0, 0);
        ImGui_ImplDX12_RenderDrawData(ImGui::GetDrawData(), cl);
        timer_->end(cl, slot);
    }
    // The last frame of a smoke run, HUD and all, for the report's second picture.
    if (opt_.smoke_frames && frames_ + 1 == opt_.smoke_frames && !opt_.report.empty() && !world_) {
        if (auto r = capture_back(cl, ui_rb_, ui_fp_); !r) return r;
    }
    back.transition(cl, D3D12_RESOURCE_STATE_PRESENT);
    scene_.transition(cl, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
    timer_->resolve(cl, slot);
    if (auto r = ring_->end(*dev_); !r) return r;
    const uint64_t p0 = SDL_GetPerformanceCounter();
    auto pr = swap_->present(opt_.vsync);  // may wait for a free back buffer (the GPU, or vsync)
    wait_ms_ += double(SDL_GetPerformanceCounter() - p0) * 1000.0 / double(SDL_GetPerformanceFrequency());
    return pr;
}

gpu::Result<> App::diag_view(ID3D12GraphicsCommandList* cl, uint32_t slot) {
    // This frame's data, straight into its region of the upload buffers.
    float* bodies = bodies_map_ + size_t(slot) * kMaxBodies * 4;
    if (auto r = world_->body_spheres(std::span(bodies, kMaxBodies * 4)); !r)
        return std::unexpected(gpu::Error{E_FAIL, err(r.error())});
    auto grains = world_->grains();
    if (!grains) return std::unexpected(gpu::Error{E_FAIL, err(grains.error())});
    float* gdst = grains_map_ + size_t(slot) * opt_.grains * 4;
    std::memcpy(gdst, grains->data(), grains->size_bytes());

    const uint32_t w = swap_->width(), h = swap_->height();
    DiagConstants c{w, h, DiagWorld::kBodies, DiagWorld::kCells, DiagWorld::kExtent, metres_per_px(w, h),
                    kViewCentreX, kViewCentreZ, world_->grain_count(), DiagWorld::kGrainR, {0, 0}};
    gpu::Marker m(cl, L"Diagnostic view");
    timer_->begin(cl, slot, "diagnostic view");
    cl->SetComputeRootSignature(diag_.root.Get());
    cl->SetComputeRoot32BitConstants(0, 12, &c, 0);
    cl->SetComputeRootShaderResourceView(1, heights_.res->GetGPUVirtualAddress());
    cl->SetComputeRootShaderResourceView(2, bodies_.res->GetGPUVirtualAddress() + uint64_t(slot) * kMaxBodies * 16);
    cl->SetComputeRootShaderResourceView(3, grains_buf_.res->GetGPUVirtualAddress() + uint64_t(slot) * opt_.grains * 16);
    cl->SetComputeRootDescriptorTable(4, scene_uav_.gpu);
    cl->SetPipelineState(diag_.pso.Get());
    cl->Dispatch((w + 7) / 8, (h + 7) / 8, 1);
    D3D12_RESOURCE_BARRIER uavb{};
    uavb.Type = D3D12_RESOURCE_BARRIER_TYPE_UAV;
    uavb.UAV.pResource = scene_.get();
    cl->ResourceBarrier(1, &uavb);
    cl->SetPipelineState(grains_.pso.Get());  // same root signature: bindings stay
    cl->Dispatch((world_->grain_count() + 63) / 64, 1, 1);
    timer_->end(cl, slot);
    return {};
}

/// The eye, brought in along its line to the target where the hangar (or its canopy) would stand between them.
static render::Vec3 clear_of_hangar(const render::Vec3& target, const render::Vec3& eye) {
    using H = mapgen::HangarSite;
    if (!mapgen::highland()) return eye;
    double y0 = 0;
    for (const auto& p : mapgen::pads())
        if (p.kind == mapgen::Pad::Hangar) y0 = p.y;
    const double x0 = H::X0 - 0.8, x1 = H::X0 + H::BAYS * H::BAY + 0.8;
    const double boxes[2][6] = {{x0, y0 - 5, H::BACK - 0.8, x1, y0 + H::RIDGE + 0.8, H::DOORS + 0.6},
                                {x0, y0 + 7.4, H::DOORS, x1, y0 + 9.2, H::DOORS + 5.7}};
    const render::Vec3 d = eye - target;
    const double from[3] = {target.x, target.y, target.z}, dir[3] = {d.x, d.y, d.z};
    double t = 1;
    for (const auto& b : boxes) {
        double in = 0, out = 1;
        bool inside = true;
        for (int a = 0; a < 3; ++a) {
            inside = inside && from[a] > b[a] && from[a] < b[a + 3];
            if (std::abs(dir[a]) < 1e-9) {
                if (from[a] < b[a] || from[a] > b[a + 3]) out = -1;
                continue;
            }
            const double p = (b[a] - from[a]) / dir[a], q = (b[a + 3] - from[a]) / dir[a];
            in = std::max(in, std::min(p, q));
            out = std::min(out, std::max(p, q));
        }
        if (!inside && in <= out) t = std::min(t, in);
    }
    return target + d * t;
}

gpu::Result<> App::world_view(ID3D12GraphicsCommandList* cl, uint32_t slot, const std::optional<std::array<int, 4>>& surface,
                              double dt) {
    // The world's GPU half: read-back depths in, the changed ground up, the water's ticks.
    {
        timer_->begin(cl, slot, "water + ground");
        auto r = wgpu_->record(cl, slot, dt, surface);
        timer_->end(cl, slot);
        if (!r) return r;
    }
    // The grains as the game side has them now, into this frame's region (x, y, z, 0); between the last two steps as the
    // machines are, so a load stays still in its bucket. A place taken by another grain meanwhile shows as a jump: not
    // smoothed.
    const auto& x = sim_->grains().positions();
    view_count_ = std::min(sim_->grains().count(), kMaxViewGrains);
    float* g = view_grains_map_ + size_t(slot) * kMaxViewGrains * 4;
    const bool smooth = smoothing() && !pose_now_.empty();
    if (smooth && grain_step_ != sim_->stats().steps) {
        grain_step_ = sim_->stats().steps;
        grains_was_.swap(grains_now_);
        grains_now_.assign(x.begin(), x.begin() + std::ptrdiff_t(size_t(view_count_) * 3));
    }
    for (uint32_t i = 0; i < view_count_; ++i) {
        const float* now = &x[size_t(i) * 3];
        float p[3] = {now[0], now[1], now[2]};
        if (smooth && size_t(i) * 3 + 2 < grains_was_.size()) {
            const float* was = &grains_was_[size_t(i) * 3];
            const float d[3] = {now[0] - was[0], now[1] - was[1], now[2] - was[2]};
            if (d[0] * d[0] + d[1] * d[1] + d[2] * d[2] < 0.09f)
                for (int k = 0; k < 3; ++k) p[k] = was[k] + d[k] * float(smooth_t_);
        }
        g[i * 4] = p[0];
        g[i * 4 + 1] = p[1];
        g[i * 4 + 2] = p[2];
        g[i * 4 + 3] = 0;
    }
    // The camera (main.ts): its target eases towards the trench, the eye orbits it, clear of the ground.
    using T = sim::World::Terrain;
    auto& t = sim_->terrain();
    auto ground = [&](double gx, double gz) {
        return std::abs(gx) < T::HALF - T::CELL && std::abs(gz) < T::HALF - T::CELL ? t.height_at(gx, gz) : -1e9;
    };
    const auto [ax, az] = look_at_xz();
    render::Vec3 aim{ax, ground(ax, az) + 2.2, az};
    if (garage_.open && driven_) {
        // welcome.ts: in the garage the camera circles the chosen machine slowly.
        const double k = 1 - std::exp(-dt * 1.5);
        if (mapgen::highland() && std::abs(cam_.target.x - mapgen::HangarSite::CX) < mapgen::HangarSite::HX &&
            cam_.target.z > mapgen::HangarSite::DOORS && cam_.target.z < mapgen::HangarSite::DOORS + 45) {
            // Before the hangar it swings to and fro on the apron's side, the doors behind the machine.
            garage_swing_ += dt * 0.12;
            const double to = std::sin(garage_swing_) * 1.05;
            cam_.yaw += std::remainder(to - cam_.yaw, 2 * std::numbers::pi) * k;
        } else {
            cam_.yaw += dt * 0.12;
        }
        cam_.dist += (std::clamp(radius_of(driven_->active_index()) * 2.3, 9.0, 45.0) - cam_.dist) * k;
        cam_.pitch += (0.3 - cam_.pitch) * k;
        follow_ = true;
    }
    if (bench_) follow_ = !bench_->focus();  // bench.ts setFocus: a point, else the machine being driven
    if (follow_ && driven_) {
        const auto p = machine_pos(driven_->active_index());
        aim = {p[0], p[1] + 2.2, p[2]};
        if (smoothing() && !pose_now_.empty()) {  // on the machine as drawn
            const size_t k = driven_->entries()[driven_->active_index()].placed;
            const auto &drawn = renderer_->fleet()->placed[k].root.e, &real = pose_now_[k].e;
            aim = aim + render::Vec3{drawn[12] - real[12], drawn[13] - real[13], drawn[14] - real[14]};
        }
    } else if (bench_ && bench_->focus()) {
        const auto& f = *bench_->focus();
        aim = {f[0], f[1] + 2.2, f[2]};
    }
    cam_.target = cam_.target + (aim - cam_.target) * (1 - std::exp(-dt * 6));
    view_time_ += dt;
    // Grass.update: the tufts re-seeded round the view once it has moved 12 m.
    if (cover_) {
        if (cover_->update(sim_->terrain(), cam_.target.x, cam_.target.z)) cover_dirty_ = true;
        if (cover_grass_ != settings_.grass) cover_dirty_ = true;
        if (cover_dirty_) {
            renderer_->set_cover(*cover_, settings_.grass);
            cover_grass_ = settings_.grass;
            cover_dirty_ = false;
        }
    }
    Renderer::View v;
    listen_eye_ = clear_of_hangar(cam_.target, cam_.eye(ground));
    listen_at_ = cam_.target;
    v.camera = render::Camera::look_at(listen_eye_, cam_.target, double(swap_->width()) / double(std::max(swap_->height(), 1u)));
    view_cam_ = v.camera;
    v.lod_centre = cam_.target;
    v.time = view_time_;
    v.grains = view_count_ ? view_grains_buf_.res->GetGPUVirtualAddress() + uint64_t(slot) * kMaxViewGrains * 16 : 0;
    v.n_grains = view_count_;
    v.grain_r = float(sim::grain::R);
    v.contours = settings_.contours;
    v.contour_step = settings_.contour_step;
    v.shadows = settings_.shadows;
    v.outlines = preset_->outlines;
    v.ao = preset_->ao;
    v.glow = preset_->glow;
    v.smooth = preset_->smooth;
    v.tree_shadows = preset_->tree_shadows;
    v.machine_shadows = preset_->machine_shadows;
    // A machine's picture for the garage (main.ts shoot): this frame drawn from its front quarter with the other
    // machines out of sight, the middle of it kept (the loading screen covers the frame).
    std::vector<std::pair<size_t, machines::Mat4>> hidden;
    std::optional<size_t> shot;
    auto* fleet = renderer_->fleet();
    if (shooting_ && fleet && shot_wait_++ >= 20 && next_shot_ < cards_.size()) {
        shot = next_shot_;
        auto& e = driven_->at(*shot);
        std::vector<bool> mine(fleet->placed.size(), false);
        mine[e.placed] = true;
        for (const auto& [k, w] : e.parts) mine[k] = true;
        for (size_t k = 0; k < fleet->placed.size(); ++k)
            if (!mine[k]) {
                hidden.push_back({k, fleet->placed[k].root});
                fleet->placed[k].root.e[13] -= 10000;
            }
        renderer_->machines_moved();
        const auto [c, r] = bounds_of(*shot);
        const auto q = machines::world_quat(e.machine->root);
        const double yaw = std::atan2(2 * (q.x * q.z + q.w * q.y), 1 - 2 * (q.x * q.x + q.y * q.y)) + 0.75, pitch = 0.42;
        const double half_v = 13 * std::numbers::pi / 180, dist = r * 0.72 / std::sin(half_v);
        const render::Vec3 eye{c.x + std::sin(yaw) * std::cos(pitch) * dist, c.y + std::sin(pitch) * dist, c.z + std::cos(yaw) * std::cos(pitch) * dist};
        v.camera = render::Camera::look_at(eye, c, double(swap_->width()) / double(std::max(swap_->height(), 1u)));
        // The picture's height spans the snapshot camera's 26 degrees.
        v.camera.fov_y = 2 * std::atan(std::tan(half_v) * double(swap_->height()) / 192.0);
        v.lod_centre = c;
    }
    auto rec = renderer_->record(cl, slot, *timer_, *wgpu_, surface, v, scene_, scene_uav_.gpu);
    for (const auto& [k, m] : hidden) fleet->placed[k].root = m;
    unsmooth_machines();
    if (shot) {
        renderer_->machines_moved();
        if (rec) {
            const uint32_t w = swap_->width(), h = swap_->height(), x0 = (w - 312) / 2, y0 = (h - 192) / 2;
            scene_.transition(cl, D3D12_RESOURCE_STATE_COPY_SOURCE);
            thumbs_.transition(cl, D3D12_RESOURCE_STATE_COPY_DEST);
            D3D12_TEXTURE_COPY_LOCATION dst{}, src{};
            dst.pResource = thumbs_.get();
            dst.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
            src.pResource = scene_.get();
            src.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
            const D3D12_BOX box{x0, y0, 0, x0 + 312, y0 + 192, 1};
            cl->CopyTextureRegion(&dst, 0, UINT(*shot) * 192, 0, &src, &box);
            thumbs_.transition(cl, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
            scene_.transition(cl, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        }
        ++next_shot_;
    }
    return rec;
}

void App::overlay() {
    const auto& info = dev_->info();
    const auto mem = dev_->memory();
    const auto& s = world_->stats();
    ImGui::SetNextWindowPos({10, 10}, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowBgAlpha(0.8f);
    ImGui::Begin("Native engine: Phase 2 diagnostics", nullptr, ImGuiWindowFlags_AlwaysAutoResize);
    ImGui::Text("%.0f FPS  frame %.2f ms  CPU %.2f ms  GPU %.3f ms", frame_ms_ > 0 ? 1000.0 / frame_ms_ : 0.0, frame_ms_,
                cpu_frame_ms_, gpu_ms_);
    for (auto& sp : timer_->last()) ImGui::Text("  GPU %-16s %.3f ms", sp.name, sp.ms);
    ImGui::Separator();
    ImGui::Text("Adapter: %s%s", info.name.c_str(), info.software ? " (software)" : "");
    for (const auto& w : gpu_warnings_) ImGui::TextColored({1.0f, 0.8f, 0.3f, 1.0f}, "  %s", w.c_str());
    ImGui::Text("Feature level %d_%d, shader model %d.%d, binding tier %d, waves %u-%u", (info.feature_level >> 12) & 0x1F,
                (info.feature_level >> 8) & 0xF, info.shader_model >> 4, info.shader_model & 0xF, int(info.binding_tier),
                info.wave_lanes_min, info.wave_lanes_max);
    ImGui::Text("VRAM: %.0f MB used of %.0f MB budget (dedicated %.0f MB)", mem.local_usage / 1048576.0,
                mem.local_budget / 1048576.0, info.dedicated_vram / 1048576.0);
    ImGui::Text("Present: %s%s", opt_.vsync ? "vsync" : "no vsync", info.tearing ? ", tearing allowed" : "");
    ImGui::Text("Graphics: %s -> %s, render scale %.0f%%, shadow map %u%s", settings_.quality.c_str(), preset_->name,
                renderer_ ? renderer_->scale() * 100 : 100.0, renderer_ ? renderer_->shadow_size() : 0u, integrated_ ? " (integrated GPU)" : "");
    ImGui::Separator();
    ImGui::TextUnformatted(versions_.c_str());
    ImGui::Text("Rapier: %u bodies, %u colliders, %u awake; step %.3f ms", s.rapier.bodies, s.rapier.colliders,
                s.rapier.awake, s.rapier_ms);
    ImGui::Text("Ray casts: %u of %u hit the heightfield", s.rays_hit, s.rays);
    ImGui::Text("Grain solver (dirt_core): %u grains, 2 x 4 substeps %.3f ms; heap %.2f m high; ground misses %u",
                world_->grain_count(), s.grains_ms, s.heap_top, s.ground_misses);
    ImGui::Text("Fixed steps: %llu (60 Hz), world %.2f ms per frame", static_cast<unsigned long long>(steps_), world_ms_);
    ImGui::Separator();
    ImGui::TextDisabled("F1 overlay  R drop again  V vsync  Esc quit");
    ImGui::End();
}

void App::world_overlay() {
    const auto& info = dev_->info();
    const auto mem = dev_->memory();
    const auto& s = sim_->stats();
    const auto& gs = wgpu_->stats();
    ImGui::SetNextWindowPos({10, 10}, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowBgAlpha(0.8f);
    ImGui::Begin("Native engine: Phase 6 view", nullptr, ImGuiWindowFlags_AlwaysAutoResize);
    ImGui::Text("%.0f FPS  frame %.2f ms  CPU %.2f ms  GPU %.3f ms", frame_ms_ > 0 ? 1000.0 / frame_ms_ : 0.0, frame_ms_,
                cpu_frame_ms_, gpu_ms_);
    for (auto& sp : timer_->last()) ImGui::Text("  GPU %-16s %.3f ms", sp.name, sp.ms);
    {
        const auto& u = run_.usage;
        const auto f = run_.wall_ms.summary();
        if (run_.measured)
            ImGui::Text("Run: %.0f FPS average, %.0f FPS 1%% low; CPU %.0f%% of %u threads; RAM %.0f MB (peak %.0f MB); GPU busy %s",
                        core::fps_of(f.mean), core::fps_of(f.worst_1pct), u.cpu_percent(), u.cores, u.working_set / 1048576.0,
                        u.peak_working_set / 1048576.0,
                        run_.gpu_busy_now ? std::format("{:.0f}%", *run_.gpu_busy_now).c_str() : "unavailable");
        else
            ImGui::TextDisabled("Run measurements start after %u warm-up frames", opt_.warmup);
    }
    ImGui::Separator();
    ImGui::Text("Adapter: %s%s", info.name.c_str(), info.software ? " (software)" : "");
    for (const auto& w : gpu_warnings_) ImGui::TextColored({1.0f, 0.8f, 0.3f, 1.0f}, "  %s", w.c_str());
    ImGui::Text("VRAM: %.0f MB used of %.0f MB budget; ground mirror and water %.0f MB, grains %.1f MB", mem.local_usage / 1048576.0,
                mem.local_budget / 1048576.0, wgpu_->bytes() / 1048576.0, gpu_grains_ ? gpu_grains_->bytes() / 1048576.0 : 0.0);
    ImGui::Text("Present: %s%s", opt_.vsync ? "vsync" : "no vsync", info.tearing ? ", tearing allowed" : "");
    ImGui::Text("Graphics: %s -> %s, render scale %.0f%%, shadow map %u%s", settings_.quality.c_str(), preset_->name,
                renderer_ ? renderer_->scale() * 100 : 100.0, renderer_ ? renderer_->shadow_size() : 0u, integrated_ ? " (integrated GPU)" : "");
    ImGui::Separator();
    ImGui::Text("Fixed steps: %llu (60 Hz, at most 2 a frame); world %.2f ms a frame (CPU)", static_cast<unsigned long long>(s.steps), world_ms_);
    ImGui::Text("  last step: scene %.2f  grains %.2f  Rapier %.2f  slumping %.2f ms; colliders %.2f ms (%llu tiles rebuilt)",
                s.actors_ms, s.grains_ms, s.rapier_ms, s.relax_ms, s.colliders_ms, static_cast<unsigned long long>(s.tiles_rebuilt));
    ImGui::Text("Grains: %u in play on the %s solver (%u poured)", sim_->grains().count(), gpu_grains_ ? "GPU" : "CPU", demo_.spilled);
    ImGui::Text("Water (GPU): %llu ticks at 30 Hz, %llu bands read back; ground uploads %llu (%.2f MB)",
                static_cast<unsigned long long>(gs.ticks), static_cast<unsigned long long>(gs.bands),
                static_cast<unsigned long long>(gs.uploads), gs.uploaded_bytes / 1048576.0);
    ImGui::Text("  tiles worked: %lld of %u (16 x 16 cells; dry, still tiles are skipped)",
                static_cast<long long>(wgpu_->water().active_tiles()), gpu::GpuWater::kTiles);
    ImGui::Text("Trench water depth: %.2f m", double(sim_->depth_at(demo_.x, demo_.z + demo_.dir * 5)));
    {
        const auto& r = renderer_->stats();
        ImGui::Text("View: chunks %u / %u / %u / %u by detail, %u outside the picture; %.2f M ground triangles; %u chunks cast shadows",
                    r.chunks[0], r.chunks[1], r.chunks[2], r.chunks[3], r.culled, r.triangles / 1e6, r.shadow_chunks);
        if (!r.models_error.empty()) ImGui::TextColored(ImVec4(1, 0.5f, 0.4f, 1), "  models: %s", r.models_error.c_str());
        ImGui::Text("  trees: %u on the map, %u beyond; drawn %u / %u / %u / %u by tier, %u casting shadows, %u left out for the view; %u draws",
                    r.trees, r.trees_far, r.trees_drawn[0], r.trees_drawn[1], r.trees_drawn[2], r.trees_drawn[3], r.trees_shadow,
                    r.trees_hidden, r.tree_draws);
        ImGui::Text("  rocks: %u boulders, %u bedded; %u drawn, %u casting shadows; far terrain %u triangles", r.boulders, r.rocks,
                    r.rocks_drawn, r.rocks_shadow, r.far_triangles);
        ImGui::Text("  machines: %u (%u meshes, %u placed); %u draws, %u into the shadow map", r.machines, r.machine_meshes, r.machine_instances,
                    r.machine_draws, r.machine_shadow_draws);
        ImGui::Text("  ground colours: whole map in %.0f ms at start; %.2f ms this frame; %.1f M vertices recoloured, %.1f MB up",
                    r.startup_colour_ms, r.colour_ms, r.recoloured / 1e6, r.uploaded_bytes / 1048576.0);
    }
    if (driven_) {
        const auto& a = driven_->active();
        const size_t n = [&] {
            size_t i = 0;
            while (&driven_->entries()[i] != &a) ++i;
            return i + 1;
        }();
        ImGui::Separator();
        constexpr double RAD = 180 / std::numbers::pi;
        if (a.crane) {
            auto& x = *a.crane;
            ImGui::Text("Driving: %s (%zu of %zu)  %.1f km/h  slew %.0f  boom %.0f  radius %.1f m  rope %.1f m  hook %.1f of %.1f t%s  %s  "
                        "lifted %.1f t",
                        a.name.c_str(), n, driven_->size(), x.speed() * 3.6, x.slew * RAD, x.luff * RAD, x.radius(), x.hoist, x.load(),
                        x.bucket_capacity(), x.overload ? "  LIMIT" : "", x.on_outriggers() ? "on outriggers" : "outriggers in (T/G)", x.moved());
        } else if (a.recovery) {
            auto& x = *a.recovery;
            ImGui::Text("Driving: %s (%zu of %zu)  %.1f km/h  slew %.0f  boom %.0f  radius %.1f m  rope %.1f m  hooks %.1f of %.1f t%s  lifted %.1f t",
                        a.name.c_str(), n, driven_->size(), x.speed() * 3.6, x.slew * RAD, x.luff * RAD, x.radius(), x.hoist, x.load(),
                        x.bucket_capacity(), x.overload ? "  LIMIT" : "", x.moved());
        } else if (a.transporter) {
            auto& x = *a.transporter;
            ImGui::Text("Driving: %s (%zu of %zu)  %.1f km/h  gear %s  ramps %s (K/I)  deck %.1f of %.0f t  hauled %.1f t", a.name.c_str(), n,
                        driven_->size(), x.speed() * 3.6, x.gear() >= 0 ? "D" : "R", x.ramps_down ? "down" : "up", x.load(), x.bucket_capacity(),
                        x.moved());
        } else if (a.excavator && a.excavator->modules) {
            const auto& x = *a.excavator;
            const auto& m = x.modules->modules;
            ImGui::Text("Driving: %s (%zu of %zu)  %.1f km/h  modules up FL %.0f FR %.0f RL %.0f RR %.0f cm, bearing %.0f %.0f %.0f %.0f t  swing %.0f  boom %.0f  "
                        "stick %.0f  bucket %.0f  load %.2f of %.2f m3%s",
                        a.name.c_str(), n, driven_->size(), x.speed() * 3.6, m[0].h * 100, m[1].h * 100, m[2].h * 100, m[3].h * 100, m[0].load / 9810,
                        m[1].load / 9810, m[2].load / 9810, m[3].load / 9810, x.swing.angle * RAD, x.boom_j.angle * RAD, x.stick_j.angle * RAD,
                        x.bucket_j.angle * RAD, x.load(), x.bucket_capacity(), x.cutting ? "  cutting" : "");
        } else if (a.chassis) {
            const auto& c = *a.chassis;
            ImGui::Text("Driving: %s (%zu of %zu)  %.1f km/h  gear %s  %s%s", a.name.c_str(), n, driven_->size(), c.speed() * 3.6,
                        c.gear() >= 0 ? "D" : "R", c.brake_pedal() > 0 ? "braking" : "", follow_ ? "" : "  (W/S A/D to drive)");
        } else if (a.excavator) {
            const auto& x = *a.excavator;
            constexpr double DEG = 180 / std::numbers::pi;
            ImGui::Text("Driving: %s (%zu of %zu)  %.1f km/h  swing %.0f  boom %.0f  stick %.0f  bucket %.0f  load %.2f of %.2f m3%s",
                        a.name.c_str(), n, driven_->size(), x.speed() * 3.6, x.swing.angle * DEG, x.boom_j.angle * DEG,
                        x.stick_j.angle * DEG, x.bucket_j.angle * DEG, x.load(), x.bucket_capacity(), x.cutting ? "  cutting" : "");
        } else if (a.dozer) {
            const auto& x = *a.dozer;
            constexpr double DEG = 180 / std::numbers::pi;
            ImGui::Text("Driving: %s (%zu of %zu)  %.1f km/h  blade lift %.0f  pitch %.0f  tilt %.0f  heap %.1f of %.1f m3  dug %.1f m3%s",
                        a.name.c_str(), n, driven_->size(), x.speed() * 3.6, x.j[0] * DEG, x.j[1] * DEG, x.j[2] * DEG, x.load,
                        x.bucket_capacity(), x.moved, x.cutting ? "  cutting" : "");
            if (x.spec.ripper) ImGui::Text("Ripper: %.0f of %.0f, %.2f m deep, teeth %.0f  ripped %.1f m3", x.rip_j[0] * DEG, x.spec.ripper->min - x.spec.ripper->max, x.rip_depth, x.rip_j[1] * DEG, x.ripped);
        } else if (a.trencher) {
            const auto& x = *a.trencher;
            ImGui::Text("Driving: %s (%zu of %zu)  %.1f km/h  boom %.0f  crumber %.0f, %.2f m out  chain %.1f m/s  trench %.2f m deep  dug %.1f m3%s",
                        a.name.c_str(), n, driven_->size(), x.speed() * 3.6, x.boom * RAD, x.crumb * RAD, x.slide, x.chain, x.depth, x.moved,
                        x.cutting ? "  cutting" : "");
        } else if (a.loader) {
            const auto& x = *a.loader;
            constexpr double DEG = 180 / std::numbers::pi;
            ImGui::Text("Driving: %s (%zu of %zu)  %.1f km/h  steer %.0f  arm %.0f  bucket %.0f  load %.2f of %.2f m3  dug %.1f m3", a.name.c_str(), n,
                        driven_->size(), x.speed() * 3.6, x.steer * DEG, x.arm * DEG, x.tilt * DEG, x.load(), x.bucket_capacity(), x.moved);
        } else if (a.backhoe) {
            const auto& x = *a.backhoe;
            constexpr double DEG = 180 / std::numbers::pi;
            if (x.seat == machines::BackhoeLoader::Seat::loader)
                ImGui::Text("Driving: %s (%zu of %zu)  facing the loader (C turns round)  %.1f km/h  arm %.0f  bucket %.0f  load %.2f of %.2f m3%s",
                            a.name.c_str(), n, driven_->size(), x.speed() * 3.6, x.arm * DEG, x.tilt() * DEG, x.load(), x.bucket_capacity(),
                            x.cutting() ? "  cutting" : "");
            else
                ImGui::Text("Driving: %s (%zu of %zu)  facing the backhoe, braked (C turns round)  swing %.0f  boom %.0f  dipper %.0f  bucket %.0f  "
                            "stabilisers %.2f/%.2f m (T/G)  load %.2f of %.2f m3%s",
                            a.name.c_str(), n, driven_->size(), x.swing * DEG, x.boom * DEG, x.dipper * DEG, x.bucket * DEG, x.stab[0], x.stab[1],
                            x.load(), x.bucket_capacity(), x.cutting() ? "  cutting" : "");
        } else if (a.grader) {
            const auto& x = *a.grader;
            constexpr double DEG = 180 / std::numbers::pi;
            ImGui::Text("Driving: %s (%zu of %zu)  %.1f km/h  blade lift %.2f  bank %.0f  circle %.0f  shift %.2f  push %.0f (T/G)  ripper %.0f (B/N)  "
                        "dug %.1f m3",
                        a.name.c_str(), n, driven_->size(), x.speed() * 3.6, x.j[0], x.j[1] * DEG, x.j[2] * DEG, x.j[3], x.j[4] * DEG, x.j[5] * DEG,
                        x.moved);
        }
    }
    ImGui::Separator();
    ImGui::TextDisabled("Scripted scene: a trench dug into the river, its spoil heaped, grains poured; every machine drives: excavators, loaders, dozers, grader, trucks, cars, cranes, transporter, walker, trencher, heavy excavator, heavy bulldozer");
    ImGui::TextDisabled("W/S throttle  A/D steer  E/Q swing/slew/tilt  I/K boom/blade/tip/ramps  J/L stick/hoist  U/O bucket/pitch/grab  T/G push/stabilisers/outriggers  B/N ripper  C seat  V/Tab next machine  Mouse drag orbit  wheel zoom  X contours  F1 overlay  F2 vsync  Esc quit");
    ImGui::End();
}

void App::smoke_checks() {
    // What the run must show: the window, the GPU and the simulation all worked.
    auto expect = [&](bool ok, std::string what) { if (!ok) failures_.push_back(std::move(what)); };
    const bool net_run = opt_.host || !opt_.join.empty();
    if (net_run) expect(frames_ >= std::min<uint64_t>(opt_.smoke_frames, 60), std::format("played {} frames together", frames_));
    else expect(frames_ == opt_.smoke_frames, std::format("ran {} of {} frames", frames_, opt_.smoke_frames));
    // The loading screen went on drawing while the game was made on the other thread.
    if (!opt_.diag) expect(load_stats_.frames >= 3, std::format("the loading screen drew {} frames in {:.1f} s", load_stats_.frames, load_stats_.seconds));
    // Multiplayer: the two games met, and the guest's took the host's machines and ground.
    if (net_run) {
        expect(net_seen_peer_, "multiplayer: the other player never came");
        expect(net_stats_.bytes_out > 0 && net_stats_.bytes_in > 0, std::format("multiplayer: {} bytes sent, {} received", net_stats_.bytes_out, net_stats_.bytes_in));
        if (!opt_.join.empty()) {
            expect(net_stats_.poses > 20, std::format("multiplayer: {} machine poses received", net_stats_.poses));
            expect(net_stats_.blocks > 0, std::format("multiplayer: {} ground blocks received", net_stats_.blocks));
            expect(net_stats_.scene, "multiplayer: the host never told how the loose things stand");
            // The host's room (relay/duo.js): two excavators, a loader and a heavy bulldozer.
            expect(driven_->size() == 4 && driven_->originals() == 3 && net_stats_.mine == 3 && driven_->at(3).name == driven_->at(0).name,
                   std::format("multiplayer: this player took the host's type and drives machine {} of {}", net_stats_.mine, driven_->size()));
            expect(net_stats_.mine >= 0 && net_stats_.mine_moved > 2, std::format("multiplayer: this player's machine ({}) moved {:.1f} m on the host", net_stats_.mine, net_stats_.mine_moved));
        }
    }
    expect(gpu_ms_ > 0, "no GPU timestamps");
    if (opt_.fullscreen) {
        int sw = 0, sh = 0;
        SDL_GetWindowSizeInPixels(window_, &sw, &sh);
        const auto* mode = SDL_GetDesktopDisplayMode(SDL_GetDisplayForWindow(window_));
        const int dw = mode ? int(std::lround(mode->w * mode->pixel_density)) : 0, dh = mode ? int(std::lround(mode->h * mode->pixel_density)) : 0;
        expect(is_fullscreen() && sw == dw && sh == dh && swap_->width() == uint32_t(sw) && swap_->height() == uint32_t(sh),
               std::format("full screen: {} x {} drawn at {} x {} on a {} x {} desktop", sw, sh, swap_->width(), swap_->height(), dw, dh));
    }
    expect(capture_.terrain_pixels > 1000, std::format("{} terrain pixels in the frame", capture_.terrain_pixels));
    // --graphics: that level applied (its render scale and shadow map size).
    if (!opt_.graphics.empty() && renderer_) {
        expect(std::abs(renderer_->scale() - preset_->max_scale) < 1e-3 && renderer_->shadow_size() == preset_->shadow_map,
               std::format("GRAPHICS {}: render scale {} and shadow map {}, not {} and {}", opt_.graphics, renderer_->scale(),
                           renderer_->shadow_size(), preset_->max_scale, preset_->shadow_map));
    }
    // --drive: the first machine drove off under its own power, and the camera went with it.
    if (opt_.drive && !net_run) {
        expect(driven_ && driven_->size() == (mapgen::highland() ? 18u : 20u), std::format("{} driving machines", driven_ ? driven_->size() : 0));
        if (driven_) {
            const double d = machines::Driven::travelled(driven_->active());
            if (const auto* x = driven_->active().trencher)
                expect(d > 0.5 && x->moved > 1 && x->depth > 0.8, std::format("the trencher went {:.1f} m, {:.2f} m deep, {:.1f} m3 dug", d, x->depth, x->moved));
            else if (driven_->active().name == "excavator90")
                expect(driven_->active().excavator->load() > 2, std::format("the heavy excavator lifted {:.2f} m3", driven_->active().excavator->load()));
            else if (driven_->active().name == "breaker") {
                expect(driven_->active().excavator->blows > 20 && breaking_ && breaking_->broken > 0.3 && breaking_->pieces > 2,
                       std::format("the rock breaker struck {} blows, broke {:.2f} m3 into {} pieces", driven_->active().excavator->blows, breaking_ ? breaking_->broken : 0.0,
                                   breaking_ ? breaking_->pieces : 0));
                expect(renderer_->stats().cut_rocks >= 4, std::format("{} cut rocks in the picture", renderer_->stats().cut_rocks));
            } else if (driven_->active().name == "rock handler") {
                const auto& x = *driven_->active().excavator;
                expect(x.grip->load() > (opt_.sorting ? 200 : 3000) && x.grip->held.size() >= (opt_.sorting ? 4u : 1u),
                       std::format("the rock handler holds {} rocks, {:.2f} t", x.grip->held.size(), x.grip->load() / 1000));
            } else if (driven_->active().name == "walker") {
                const auto& x = *driven_->active().excavator;
                double low = 1e9, high = -1e9;
                for (const auto& m : x.modules->modules) { low = std::min(low, m.h); high = std::max(high, m.h); }
                expect(d > 5 && high - low > 0.03, std::format("the walker went {:.1f} m over the heaps, its modules {:.2f} m apart", d, high - low));
            } else if (driven_->active().name == "dozer BZ-72") {
                const auto& z = *driven_->active().dozer;
                expect(d > 4 && z.moved > 2 && z.ripped > 1, std::format("the heavy bulldozer went {:.1f} m, cut {:.1f} m3, ripped {:.1f} m3", d, z.moved, z.ripped));
            } else expect(d > (driven_->active().excavator ? 3 : 5), std::format("the {} drove {:.1f} m", driven_->active().name, d));  // tracks: 1.5 m/s at most
            for (const auto& e : driven_->entries())
                if (&e != &driven_->active())
                    expect(machines::Driven::travelled(e) < 1, std::format("the idle {} moved {:.1f} m", e.name, machines::Driven::travelled(e)));
        }
        // Its tyres or tracks printed the ground it drove over (traces.ts).
        expect(renderer_->stats().print_segments > 0, std::format("{} print segments laid", renderer_->stats().print_segments));
    }
    // The run's measurements were taken (their values are only meaningful on real hardware).
    if (opt_.smoke_frames > opt_.warmup && !net_run) {
        const auto f = run_.wall_ms.summary();
        expect(run_.measured == opt_.smoke_frames - opt_.warmup, std::format("{} frames measured", run_.measured));
        expect(f.mean > 0 && f.worst_1pct >= f.p50, "frame-time summary");
        expect(run_.gpu_ms.count() > 0, "no GPU times measured");
        expect(run_.usage.wall_s > 0 && run_.usage.user_s + run_.usage.kernel_s > 0, "no process CPU time measured");
        expect(run_.usage.working_set > (64u << 20), std::format("working set {} bytes", run_.usage.working_set));
        expect(!sim_ || run_.step_grains.count() > 0, "no step times measured");
    }
    if (world_) {
        const auto& s = world_->stats();
        expect(steps_ >= opt_.smoke_frames, std::format("only {} fixed steps", steps_));
        expect(s.rapier.bodies == DiagWorld::kBodies + 1, std::format("Rapier has {} bodies", s.rapier.bodies));
        expect(s.rays == 16 && s.rays_hit == 16, std::format("{} of {} rays hit the heightfield", s.rays_hit, s.rays));
        expect(s.ground_misses == 0, std::format("{} grain ground misses", s.ground_misses));
        expect(s.heap_top > 0.f && s.heap_top < 4.5f, std::format("grain column did not collapse ({} m)", s.heap_top));
        expect(capture_.grain_pixels > 50, std::format("{} grain pixels in the frame", capture_.grain_pixels));
        return;
    }
    // The game's loop: every frame's steps ran (smoke frames are 1/60 s), the demo poured its grains,
    // the water ran and came back, and the frame shows ground, water and grains.
    const auto& s = sim_->stats();
    // A multiplayer run plays fewer frames than asked when the other player leaves first.
    // --room: until the menu opened over it.
    const uint64_t ran = net_run ? std::min<uint64_t>(frames_, opt_.smoke_frames) : opt_.room ? 20 : opt_.smoke_frames;
    expect(s.steps + 2 >= ran, std::format("only {} fixed steps", s.steps));
    expect(!opt_.load.empty() || s.steps < sim::RiverbankDemo::STEPS || demo_.spilled == sim::RiverbankDemo::GRAINS,
           std::format("{} grains poured", demo_.spilled));
    expect(wgpu_->stats().ticks * 2 + 2 >= ran, std::format("{} water ticks", wgpu_->stats().ticks));
    expect(wgpu_->stats().bands > 0, "no water bands read back");
    const int64_t tiles = wgpu_->water().active_tiles();
    expect(tiles > 0 && tiles < int64_t(gpu::GpuWater::kTiles), std::format("{} water tiles worked", tiles));
    expect(wgpu_->stats().uploads > 0, "the ground mirror was never updated");
    expect(s.tiles_rebuilt > 1024, std::format("{} collider tiles rebuilt", s.tiles_rebuilt));
    // The 3D view: mostly ground, some water in and by the trench, grains, and every pixel drawn by something.
    const uint64_t px = uint64_t(swap_->width()) * swap_->height();
    expect(capture_.terrain_pixels > px / 10, std::format("{} ground pixels of {}", capture_.terrain_pixels, px));
    if (opt_.drive)  // the camera on the driving truck: the machine fills the middle of the picture
        expect(capture_.machine_pixels > 2000, std::format("{} machine pixels following the truck", capture_.machine_pixels));
    if (driven_)
        for (const auto& e : driven_->entries())
            if (const int t = machines::type_of(e.name); t >= 0) {
                const std::string is = hud::info_of(driven_->at(size_t(&e - driven_->entries().data()))).name;
                expect(is == machines::TYPE_NAMES[t].name, std::format("the {} is called {} in the room's list", is, machines::TYPE_NAMES[t].name));
            }
    if (opt_.garage) {  // the garage: every machine's picture taken behind the loading screen, the garage open
        expect(shooting_ && driven_ && next_shot_ == cards_.size() && cards_.size() == driven_->originals(),
               std::format("{} of {} machine pictures taken", next_shot_, driven_ ? driven_->size() : 0));
        expect(garage_.open && !loading(), "the garage is not open");
        expect(capture_.machine_pixels > 2000, std::format("{} machine pixels in the garage", capture_.machine_pixels));
    }
    if (!opt_.load.empty()) {  // a saved game: its machine where it was left, and standing still
        const auto& e = driven_->active();
        expect(e.name == loaded_.machine, std::format("driving the {}, not the saved {}", e.name, loaded_.machine));
        for (const auto& x : driven_->entries())
            expect(machines::Driven::travelled(x) < 1, std::format("the loaded {} moved {:.1f} m", x.name, machines::Driven::travelled(x)));
        const double d = std::hypot(e.start.x - e.home.x, e.start.z - e.home.z);
        expect(d > 3, std::format("the {} was loaded {:.1f} m from where a new game has it", e.name, d));
        expect(played_s_ > loaded_.played && loaded_.played > 1, std::format("{:.1f} s played, {:.1f} when saved", played_s_, loaded_.played));
        expect(capture_.machine_pixels > 2000, std::format("{} machine pixels in the loaded game", capture_.machine_pixels));
    }
    if (!opt_.look && !opt_.drive && !opt_.garage && opt_.load.empty()) {  // the trench: water and grains in the picture
        expect(capture_.water_pixels > 1000, std::format("{} water pixels in the frame", capture_.water_pixels));
        // A grain is about 0.1 m across: a pixel or two at the camera's distance, so ask for a quarter of a pixel each.
        expect(view_count_ == 0 || (capture_.grain_pixels > 0 && capture_.grain_pixels * 4 >= view_count_),
               std::format("{} grain pixels for {} grains", capture_.grain_pixels, view_count_));
    }
    if (map_) expect(map_->uploads() > 0, "the map view was never uploaded");
    if (opt_.mission) expect(mission_ && mission_->route().size() > 20, "the mission has no suggested route");
    expect(capture_.background_pixels == 0, std::format("{} pixels drawn by nothing", capture_.background_pixels));
    if (driven_) {  // the sound: every recording decoded, and what it played finite and in range
        expect(sound_ && sound_->sounds() == 36, std::format("{} recordings loaded ({})", sound_ ? sound_->sounds() : 0, sound_error_));
        if (sound_) {
            expect(!sound_->bad() && sound_->peak() <= 1.0f, std::format("sound peak {:.3f}, finite {}", sound_->peak(), !sound_->bad()));
            expect(sound_->rendered_s() > 0.5 && sound_->peak() > 0.001f, std::format("{:.2f} s of sound rendered, peak {:.4f}", sound_->rendered_s(), sound_->peak()));
        }
    }
    const auto& rs = renderer_->stats();
    expect(rs.chunks[0] > 0 && rs.culled > 0, std::format("chunks {} {} {} {}, {} culled", rs.chunks[0], rs.chunks[1], rs.chunks[2], rs.chunks[3], rs.culled));
    expect(rs.recoloured > 0, "the ground was never recoloured");
    expect(rs.shadow_chunks > 0, "no chunk was drawn into the shadow map");
    expect(rs.models_error.empty(), "models: " + rs.models_error);
    // (Two players' machines stand before the hangar: its doors may fill the picture.)
    expect(rs.trees > 1000 && (net_run || capture_.tree_pixels > 100), std::format("{} trees on the map, {} tree pixels", rs.trees, capture_.tree_pixels));
    // On the hangar's asphalt (--look 56 26) nothing grows but round its edges.
    const bool on_apron = mapgen::highland() && opt_.look && std::abs(opt_.look->first - mapgen::HangarSite::CX) < mapgen::HangarSite::HX &&
                          std::abs(opt_.look->second - mapgen::HangarSite::CZ) < mapgen::HangarSite::HZ;
    expect(rs.grass > (on_apron ? 100u : 1000u) && rs.flowers > 0 && rs.bushes > 100, std::format("ground cover: {} tufts, {} flowers, {} bushes", rs.grass, rs.flowers, rs.bushes));
    expect(rs.trees_far > 1000, std::format("{} trees beyond the map", rs.trees_far));
    const bool landscape = opt_.look && opt_.look_dist > 0;  // a far view of somewhere: no machines or rocks asked for
    if (landscape)
        expect(capture_.water_pixels > 1000, std::format("{} water pixels in the landscape view", capture_.water_pixels));
    // The highland map (docs/NATIVE_MISSION.md) has fewer boulder spots (185) than the browser's.
    expect(rs.boulders >= (mapgen::highland() ? 180u : 190u) && rs.rocks == 85 && (landscape || opt_.look || opt_.drive || opt_.garage || !opt_.load.empty() || (rs.rocks_drawn > 0 && capture_.rock_pixels > 50)),
           std::format("{} boulders, {} rocks, {} drawn, {} rock pixels", rs.boulders, rs.rocks, rs.rocks_drawn, capture_.rock_pixels));
    expect(rs.far_triangles == 180000, std::format("far terrain: {} triangles", rs.far_triangles));
    // Every type, or those the room was given.
    const auto types = opt_.fleet ? uint32_t(std::ranges::count_if(*opt_.fleet, [](uint8_t n) { return n > 0; })) : mapgen::highland() ? 18u : 20u;
    expect(rs.machines == types && rs.machine_instances > (opt_.fleet ? 20 * types : 300u) && rs.machine_meshes > (opt_.fleet ? 10 * types : 200u),
           std::format("{} machines, {} meshes, {} placed", rs.machines, rs.machine_meshes, rs.machine_instances));
    expect(!opt_.look || landscape || (rs.machine_draws > 0 && rs.machine_shadow_draws > 0 && capture_.machine_pixels > 2000),
           std::format("looking at the machines: {} draws, {} into the shadow map, {} machine pixels", rs.machine_draws,
                       rs.machine_shadow_draws, capture_.machine_pixels));
}

gpu::Result<> App::capture_check() {
    // One readback, at the end of a smoke run only: count what the compute passes drew.
    ZoneScopedN("Capture check");
    auto& d = *dev_;
    if (auto r = d.wait_idle(); !r) return r;
    const uint32_t w = swap_->width(), h = swap_->height();
    D3D12_PLACED_SUBRESOURCE_FOOTPRINT fp{};
    UINT64 total = 0;
    D3D12_RESOURCE_DESC desc = scene_.res->GetDesc();
    d.raw()->GetCopyableFootprints(&desc, 0, 1, 0, &fp, nullptr, nullptr, &total);
    auto rb = d.buffer(total, D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_FLAG_NONE, L"capture");
    if (!rb) return std::unexpected(rb.error());
    auto cl_r = ring_->begin(d);
    if (!cl_r) return std::unexpected(cl_r.error());
    auto* cl = *cl_r;
    scene_.transition(cl, D3D12_RESOURCE_STATE_COPY_SOURCE);
    D3D12_TEXTURE_COPY_LOCATION dst{}, src{};
    dst.pResource = rb->get();
    dst.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
    dst.PlacedFootprint = fp;
    src.pResource = scene_.get();
    src.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
    cl->CopyTextureRegion(&dst, 0, 0, 0, &src, nullptr);
    scene_.transition(cl, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
    if (auto r = ring_->end(d); !r) return r;
    if (auto r = d.wait_idle(); !r) return r;
    void* p = nullptr;
    D3D12_RANGE all{0, SIZE_T(total)};
    if (auto r = gpu::check(rb->res->Map(0, &all, &p), "Map capture"); !r) return r;
    const auto* bytes = static_cast<const uint8_t*>(p);
    const float mpp = metres_per_px(w, h);
    const int bg[3] = {15, 18, 20};  // float3(0.06, 0.07, 0.08) in diagnostic.hlsl, as UNORM8
    std::vector<uint8_t> bgr(size_t(w) * h * 3);
    for (uint32_t y = 0; y < h; ++y)
        for (uint32_t x = 0; x < w; ++x) {
            const uint8_t* px = bytes + size_t(y) * fp.Footprint.RowPitch + size_t(x) * 4;
            const int r = px[0], g = px[1], b = px[2];
            // The background is one exact colour. Phase 2 scene: anything else east of the terrain tile is a
            // grain. The world: grains are the only bright orange, water the only blue.
            const float wx = kViewCentreX + (float(x) + 0.5f - 0.5f * float(w)) * mpp;
            if (!world_) {
                // The 3D view: the composite put what each pixel shows in alpha (scene.hlsl).
                switch (px[3]) {
                    case 0: ++capture_.sky_pixels; break;
                    case 1: ++capture_.terrain_pixels; break;
                    case 2: ++capture_.water_pixels; break;
                    case 3: ++capture_.grain_pixels; break;
                    case 4: ++capture_.tree_pixels; break;
                    case 5: ++capture_.rock_pixels; break;
                    case 6: ++capture_.machine_pixels; break;
                    default: ++capture_.background_pixels; break;
                }
            } else if (std::abs(r - bg[0]) <= 1 && std::abs(g - bg[1]) <= 1 && std::abs(b - bg[2]) <= 1) ++capture_.background_pixels;
            else if (wx > 0.5f * DiagWorld::kExtent + 0.2f) ++capture_.grain_pixels;
            else ++capture_.terrain_pixels;
            uint8_t* o = &bgr[(size_t(h - 1 - y) * w + x) * 3];
            o[0] = uint8_t(b);
            o[1] = uint8_t(g);
            o[2] = uint8_t(r);
        }
    rb->res->Unmap(0, nullptr);
    capture_.done = true;
    // The frame as a BMP beside the report (CI keeps it as an artifact); with the HUD, a second one (_ui).
    auto write_bmp = [&](const std::string& suffix, const std::vector<uint8_t>& bgr) {
        std::string path = opt_.report;
        const auto dot = path.find_last_of('.');
        path = (dot == std::string::npos ? path : path.substr(0, dot)) + suffix + ".bmp";
        std::ofstream f(path, std::ios::binary);
        const uint32_t row = (w * 3 + 3) & ~3u, size = 54 + row * h;
        uint8_t hdr[54]{'B', 'M'};
        auto put = [&](int at, uint32_t v) { std::memcpy(hdr + at, &v, 4); };
        put(2, size); put(10, 54); put(14, 40); put(18, w); put(22, h);
        hdr[26] = 1; hdr[28] = 24; put(34, row * h);
        f.write(reinterpret_cast<const char*>(hdr), 54);
        std::vector<char> pad(row - w * 3, 0);
        for (uint32_t y = 0; y < h; ++y) {
            f.write(reinterpret_cast<const char*>(&bgr[size_t(y) * w * 3]), std::streamsize(w) * 3);
            f.write(pad.data(), std::streamsize(pad.size()));
        }
    };
    if (!opt_.report.empty()) write_bmp("", bgr);
    auto write_screen = [&](gpu::Resource& rb, const D3D12_PLACED_SUBRESOURCE_FOOTPRINT& f, const char* suffix) -> gpu::Result<> {
        if (opt_.report.empty() || !rb.res || f.Footprint.Width != w || f.Footprint.Height != h) return {};
        void* q = nullptr;
        D3D12_RANGE whole{0, SIZE_T(rb.res->GetDesc().Width)};
        if (auto r = gpu::check(rb.res->Map(0, &whole, &q), "Map screen capture"); !r) return r;
        const auto* ub = static_cast<const uint8_t*>(q);
        std::vector<uint8_t> px(size_t(w) * h * 3);
        for (uint32_t y = 0; y < h; ++y)
            for (uint32_t x = 0; x < w; ++x) {
                const uint8_t* from = ub + size_t(y) * f.Footprint.RowPitch + size_t(x) * 4;
                uint8_t* o = &px[(size_t(h - 1 - y) * w + x) * 3];
                o[0] = from[2];
                o[1] = from[1];
                o[2] = from[0];
            }
        rb.res->Unmap(0, nullptr);
        write_bmp(suffix, px);
        return {};
    };
    if (auto r = write_screen(ui_rb_, ui_fp_, "_ui"); !r) return r;
    if (auto r = write_screen(splash_rb_, splash_fp_, "_splash"); !r) return r;
    return {};
}

void App::escape() {
    // menu.ts / welcome.ts Esc: in the menu back a page, then resume; in the garage (once driving) back to the
    // machine being driven; while driving, the menu. Without the game's screens (--diag, no machines): quit.
    if (world_ || !driven_) {
        quit_ = true;
        return;
    }
    if (loading()) return;
    if (mission_ && mission_ui_.card_open() && !menu_.open && !garage_.open) {  // Esc closes the mission's card
        mission_ui_.enter();
        return;
    }
    if (map_ && map_->full && !menu_.open && !garage_.open) {  // Esc closes the full map first
        map_->full = false;
        return;
    }
    if (menu_.open) menu_.escape();
    else if (garage_.open) {
        if (garage_.started) {
            garage_.open = false;
            driven_->select(driving_);
        }
    } else menu_.show();
}

// ---- Saved games (docs/NATIVE_SAVES.md).

save::Result App::save_game(const std::string& file) {
    if (file.empty()) return std::unexpected("Windows gave no folder to save in");
    if (!sim_ || !driven_ || net_) return std::unexpected("only a single player game can be saved");
    if (own_vehicles()) return std::unexpected("this world was made for a room, with its own vehicles");
    save::Info i;
    i.when = int64_t(std::time(nullptr));
    i.played = played_s_;
    i.machine = driven_->active().name;
    i.yaw = float(cam_.yaw);
    i.pitch = float(cam_.pitch);
    i.dist = float(cam_.dist);
    for (const auto& g : gears_) i.gears.push_back(uint8_t(g.gear));
    if (mission_) {
        const auto s = mission_->state();
        i.mission = true;
        i.progress = s.progress, i.best = s.best, i.held = s.held, i.elapsed = s.elapsed, i.front_x = s.front_x, i.front_z = s.front_z;
        i.canal = s.canal, i.joined = s.joined, i.won = s.won;
    }
    try {
        auto from = parts();
        return save::write_file(file, save::capture(from, i));
    } catch (const std::exception& e) {
        return std::unexpected(e.what());
    }
}

save::Result App::load_game_file(const std::string& file) {
    // Everything that can be checked is, while the game being played is still there.
    const auto bytes = save::read_file(file);
    if (!bytes) return std::unexpected(bytes.error());
    const auto open = save::open(*bytes);
    if (!open) return std::unexpected(open.error());
    if (!save::fits(*open, *sim_)) return std::unexpected("it was saved on another version of the map");
    Options o = again();
    o.fleet.reset();
    o.load = file;
    reload_ = std::move(o);
    quit_ = true;
    return {};
}

/// The options for a new world in this window.
Options App::again() {
    Options o = opt_;
    o.host = o.drive = o.garage = o.room = false;
    o.join.clear();
    o.host_code.clear();
    o.machine.clear();
    o.look.reset();
    if (!o.smoke_frames) {  // the window where it is
        o.fullscreen = is_fullscreen();
        o.windowed = !o.fullscreen;
        o.maximized = (SDL_GetWindowFlags(window_) & SDL_WINDOW_MAXIMIZED) != 0;
        int x = 0, y = 0, w = 0, h = 0;
        if (o.windowed && !o.maximized && SDL_GetWindowSize(window_, &w, &h) && SDL_GetWindowPosition(window_, &x, &y) && w > 0 && h > 0) {
            o.width = uint32_t(w);
            o.height = uint32_t(h);
            o.window_at = std::pair{x, y};
        }
    }
    return o;
}

void App::read_slots() {
    menu_.slots.clear();
    for (int i = 0; i < save::kSlots; ++i) {
        const auto s = save::look(slot_file(i));
        screens::SaveSlot v;
        v.used = s.used;
        v.broken = !s.error.empty();
        if (!s.used) v.what = "empty";
        else if (v.broken) v.what = s.error;
        else {
            const std::time_t t = std::time_t(s.info.when);
            std::tm tm{};
            char day[32] = "";
            if (localtime_s(&tm, &t) == 0) std::strftime(day, sizeof day, "%d %b %Y %H:%M", &tm);
            std::string machine = s.info.machine;
            for (size_t k = 0; k < driven_->size(); ++k)
                if (driven_->at(k).name == s.info.machine) machine = hud::info_of(driven_->at(k)).name;
            const int min = int(s.info.played / 60);
            v.what = std::format("{} \xC2\xB7 {} \xC2\xB7 {}", day, machine, min >= 60 ? std::format("{} h {:02}", min / 60, min % 60) : std::format("{} min", min));
            if (s.info.won) v.what += " \xC2\xB7 mission done";
            else if (s.info.mission && s.info.best > 0.005f) v.what += std::format(" \xC2\xB7 mission {:.0f}%", s.info.best * 100);
        }
        menu_.slots.push_back(std::move(v));
    }
}

void App::drive_selected() {
    garage_.started = true;
    garage_.open = false;
    take_machine(garage_.selected);
    follow_ = true;
}

// ---- Multiplayer (docs/NATIVE_MULTIPLAYER.md).

void App::tell(std::string s) {
    if (s.empty()) return;
    notices_.push_back({std::move(s), 0});
    while (notices_.size() > 5) notices_.pop_front();
}

void App::start_net(bool host, const std::string& code, bool fresh) {
    if (!driven_ || !renderer_ || !renderer_->fleet()) return;
    if (net_) stop_net();
    const std::string name = !opt_.name.empty() ? opt_.name : settings_.player_name;
    const std::string relay = !opt_.relay.empty() ? opt_.relay : std::string(NetSession::kRelay);
    NetSession::World w{*sim_, *driven_, *renderer_->fleet(), mission_.get(), &gears_, mapgen::highland()};
    w.fresh = fresh;
    w.scene = {&sim_->physics(), boulders_.get(), rocks_.get(), props_.get(), forest_.get()};
    net_ = std::make_unique<NetSession>(host ? NetSession::Role::host : NetSession::Role::guest, relay, code, name, w);
    tell(net_->status());
    if (opt_.smoke_frames) help_ = false;  // the smoke run's picture shows the room panel, which the key help covers
}

/// Joins from the menu, whatever is being played here: the host says whether this world will do or must be made again with the
/// room's vehicles (net_frame), so a code that leads nowhere costs nothing.
void App::join_game(const std::string& code) {
    const bool fresh = !garage_.started && opt_.load.empty();
    if (garage_.open) drive_selected();
    start_net(false, code, fresh);
}

/// CREATE THE ROOM: with the vehicles chosen, in a world as new; this one, if nothing was done in it and it has just those.
void App::create_room() {
    if (!machines::fits(menu_.room)) return;
    settings_.room.clear();
    for (const uint8_t n : menu_.room) settings_.room += char('0' + n);
    settings_changed();
    if (!garage_.started && opt_.load.empty() && driven_->counts() == menu_.room) {
        if (garage_.open) drive_selected();
        return start_net(true, "");
    }
    Options o = again();
    o.load.clear();
    o.fleet = menu_.room;
    o.host = true;
    reload_ = std::move(o);
    quit_ = true;
}

void App::stop_net(const std::string& why) {
    if (!net_) return;
    for (size_t i = 0; i < driven_->size(); ++i) driven_->release(i);
    net_.reset();  // a guest's machines are its own again, from where the host had them
    tell(why);
}

void App::net_frame() {
    net_->receive(0);
    net_stats_.bytes_in = net_->bytes_in();
    net_stats_.bytes_out = net_->bytes_out();
    net_stats_.poses = net_->poses_received();
    net_stats_.blocks = net_->blocks_received();
    net_stats_.scene = net_->scene_begun();
    if (net_->guest())
        if (const auto* me = [&]() -> const NetSession::Player* {
                for (const auto& p : net_->players()) if (p.id == net_->me()) return &p;
                return nullptr;
            }(); me && me->machine >= 0 && size_t(me->machine) < driven_->size()) {
            if (net_stats_.mine != me->machine) {
                net_stats_.mine = me->machine;
                net_stats_.mine_start = machine_pos(size_t(me->machine));
            }
            const auto t = machine_pos(size_t(me->machine));
            net_stats_.mine_moved = std::max(net_stats_.mine_moved, std::hypot(t[0] - net_stats_.mine_start[0], t[2] - net_stats_.mine_start[2]));
        }
    for (auto& n : net_->take_notices()) tell(std::move(n));
    if (net_->phase() == NetSession::Phase::playing && net_->players().size() >= 2) net_seen_peer_ = true;
    if (net_->phase() == NetSession::Phase::ended) {
        const std::string why = net_->status();
        const bool played = net_->guest() && !net_->players().empty();
        if (opt_.smoke_frames && !net_seen_peer_) failures_.push_back("multiplayer: " + why);
        stop_net();
        if (!opt_.smoke_frames) {  // said where it cannot be missed
            menu_.show(screens::Page::multiplayer);
            menu_.trouble = why + (played ? ". The room is closed: you are alone in this world now, and can go on in it or join again." : ".");
        }
    } else if (net_->phase() == NetSession::Phase::refit) {  // the room has other vehicles than this world, or things were done here
        const auto counts = net_->wanted();
        const std::string code = net_->code();
        if (opt_.fleet == counts && driven_->counts() != counts) {  // made for those already
            const std::string why = "Some of the room's vehicles could not be made on this computer";
            if (opt_.smoke_frames) failures_.push_back("multiplayer: " + why);
            stop_net(why);
            return;
        }
        Options o = again();
        o.load.clear();
        o.fleet = counts;
        o.join = code;
        o.drive = opt_.drive;
        reload_ = std::move(o);
        quit_ = true;
    }
}

bool App::take_machine(size_t i) {
    if (!driven_ || i >= driven_->size()) return false;
    if (net_) {
        if (!net_->request(i)) {
            tell(std::format("Every {} is taken", hud::info_of(driven_->at(i)).name));
            return false;
        }
        driving_ = driven_->active_index();
        return true;
    }
    driven_->select(i);
    driving_ = i;
    return true;
}

void App::next_machine() {
    const size_t n = driven_->size();
    for (size_t k = 1; k <= n; ++k)
        if (const size_t i = (driven_->active_index() + k) % n; !net_ || net_->free_for_me(i)) {
            take_machine(i);
            return;
        }
}

void App::reset_mine() {
    if (guest()) net_->reset_mine();
    else hud::reset_machine(*sim_, driven_->active());
}

void App::hangar_mine() {
    follow_ = true;
    if (guest()) net_->reset_mine(true);
    else if (!driven_->to_hangar(driven_->active_index(), sim_->terrain())) tell("No room before the hangar: move a machine away first");
}

hud::Info App::info(size_t i) {
    hud::Info in = hud::info_of(driven_->at(i));
    if (guest())
        if (const auto& t = net_->telemetry(i); t.have) {
            in.speed = t.speed;
            in.load = t.load;
            in.moved = t.moved;
            if (driven_->at(i).excavator && driven_->at(i).excavator->grip) in.capacity = t.capacity;  // (it depends on its reach)
        }
    return in;
}

std::array<double, 3> App::machine_pos(size_t i) const {
    const auto& e = driven_->entries()[i];
    if (guest()) {
        const auto& r = renderer_->fleet()->placed[e.placed].root.e;
        return {r[12], r[13], r[14]};
    }
    return e.machine->translation();
}

void App::draw_net() {
    const ImVec2 view = ImGui::GetIO().DisplaySize;
    const double dt = std::min(0.1, frame_ms_ / 1000.0);
    ImGui::SetNextWindowPos({0, 0});
    ImGui::SetNextWindowSize(view);
    ImGui::Begin("##net", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoSavedSettings |
                                       ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoInputs |
                                       ImGuiWindowFlags_NoBringToFrontOnFocus);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    auto col = [](int r, int g, int b, float a = 1) { return IM_COL32(r, g, b, int(a * 255)); };
    const ImU32 gold = col(232, 176, 74), white = col(236, 238, 236), grey = col(160, 166, 170);
    if (net_) {
        // The other players' names over their machines.
        for (size_t i = 0; i < driven_->size(); ++i) {
            const auto* p = net_->driver(i);
            if (!p) continue;
            const auto t = machine_pos(i);
            const auto c = view_cam_.view_proj().apply({t[0], t[1] + 4.5, t[2]});
            if (c[3] <= 0.1) continue;
            const ImVec2 q{float((c[0] / c[3] + 1) * 0.5 * view.x), float((1 - c[1] / c[3]) * 0.5 * view.y)};
            const float tw = fonts_.bold->CalcTextSizeA(14, 1e9f, 0, p->name.c_str()).x;
            dl->AddRectFilled({q.x - tw / 2 - 7, q.y - 11}, {q.x + tw / 2 + 7, q.y + 10}, col(20, 22, 18, 0.78f), 5);
            dl->AddText(fonts_.bold, 14, {q.x - tw / 2, q.y - 9}, col(255, 196, 80), p->name.c_str());
        }
    }
    if (net_ && !help_) {
        // The score board, top right under the FPS line (hidden, as the minimap, while the key help is open there): who
        // plays, in which machine, and the earth each has moved, most first.
        const float w = 270, x = view.x - w - 18, y0 = 100;
        auto ps = net_->players();
        std::stable_sort(ps.begin(), ps.end(), [](const auto& a, const auto& b) { return a.moved > b.moved; });
        const bool board = net_->phase() == NetSession::Phase::playing && !ps.empty();
        const float row = 38, h = board ? 34 + 18 + row * float(ps.size()) + 6 : 34;
        dl->AddRectFilled({x, y0}, {x + w, y0 + h}, col(28, 32, 35, 0.88f), 8);
        const std::string head = net_->phase() == NetSession::Phase::playing
                                     ? std::format("ROOM {}  \xC2\xB7  {}/7", net_->code(), ps.size())
                                     : net_->status();
        dl->AddText(fonts_.bold, 14, {x + 12, y0 + 9}, gold, head.c_str());
        float y = y0 + 34;
        if (board) {
            dl->AddText(fonts_.bold, 11, {x + 12, y}, grey, "SCORE BOARD");
            const char* unit = "EARTH MOVED";
            dl->AddText(fonts_.bold, 11, {x + w - 12 - fonts_.bold->CalcTextSizeA(11, 1e9f, 0, unit).x, y}, grey, unit);
            y += 18;
        }
        int rank = 0;
        for (const auto& p : ps) {
            if (!board) break;
            const std::string m = p.machine >= 0 && size_t(p.machine) < driven_->size() ? hud::info_of(driven_->at(size_t(p.machine))).name : "choosing";
            const std::string who = p.name + (p.id == net_->me() ? " (you)" : ""), place = std::to_string(++rank);
            const std::string score = std::format("{:.1f} m\xC2\xB3", p.moved);
            const ImU32 c = p.id == net_->me() ? white : col(255, 196, 80);
            const float sw = fonts_.bold->CalcTextSizeA(15, 1e9f, 0, score.c_str()).x;
            dl->AddText(fonts_.bold, 15, {x + 12, y}, rank == 1 && p.moved > 0 ? gold : grey, place.c_str());
            dl->PushClipRect({x + 30, y}, {x + w - 18 - sw, y + row}, true);  // a long name stops short of the score
            dl->AddText(fonts_.bold, 14, {x + 30, y}, c, who.c_str());
            dl->PopClipRect();
            dl->AddText(fonts_.bold, 15, {x + w - 12 - sw, y - 1}, white, score.c_str());
            dl->AddText(fonts_.regular, 11, {x + 30, y + 17}, grey, m.c_str());
            // Against the leader's.
            const float bw = w - 42, part = ps[0].moved > 0 ? float(p.moved / ps[0].moved) : 0.f;
            dl->AddRectFilled({x + 30, y + 31}, {x + 30 + bw, y + 33}, col(58, 64, 69), 1);
            if (part > 0) dl->AddRectFilled({x + 30, y + 31}, {x + 30 + bw * part, y + 33}, c, 1);
            y += row;
        }
    }
    // Who joined, left; the room's code: centred, under the top bar, for a few seconds.
    float y = view.y * 0.2f;
    for (auto& n : notices_) {
        n.age += dt;
        const float a = float(std::clamp(6.0 - n.age, 0.0, 1.0));
        if (a <= 0) continue;
        const float tw = fonts_.bold->CalcTextSizeA(16, 1e9f, 0, n.text.c_str()).x;
        dl->AddRectFilled({view.x / 2 - tw / 2 - 12, y - 6}, {view.x / 2 + tw / 2 + 12, y + 22}, col(28, 32, 35, 0.86f * a), 6);
        dl->AddText(fonts_.bold, 16, {view.x / 2 - tw / 2, y - 1}, col(236, 238, 236, a), n.text.c_str());
        y += 34;
    }
    while (!notices_.empty() && notices_.front().age > 6) notices_.pop_front();
    ImGui::End();
}

// main.ts applySettings, the graphics part: the level (AUTO: MEDIUM on integrated graphics, HIGH otherwise),
// its resolution, shadow map, grass share; the outlines and shadow distances go in each frame's View.
void App::apply_graphics() {
    if (!renderer_) return;
    const bool is_auto = settings_.quality == "auto";
    preset_ = &quality::level(settings_.quality, integrated_);
    if (is_auto) {
        const double lo = quality::auto_min(integrated_);
        if (!auto_scale_) auto_scale_.emplace(lo, preset_->max_scale);
        auto_scale_->min = lo;
        auto_scale_->max = preset_->max_scale;
        auto_scale_->scale = std::min(auto_scale_->scale, preset_->max_scale);
    } else
        auto_scale_.reset();
    const double scale = auto_scale_ ? auto_scale_->scale : preset_->max_scale;
    menu_.auto_level = is_auto ? quality::auto_label(*preset_, scale) : "";
    if (renderer_->shadow_size() != preset_->shadow_map) {
        (void)dev_->wait_idle();
        if (auto r = renderer_->set_shadow_size(preset_->shadow_map); !r) failures_.push_back("shadow map: " + err(r.error()));
    }
    set_render_scale(scale);
    if (cover_ && cover_->density != preset_->grass) {
        cover_->density = preset_->grass;
        cover_->reseed();
        cover_dirty_ = true;
    }
}

void App::set_render_scale(double s) {
    if (!renderer_ || std::abs(renderer_->scale() - s) < 1e-3) return;
    (void)dev_->wait_idle();  // the scene's targets are remade
    if (auto r = renderer_->set_scale(s); !r) failures_.push_back("render scale: " + err(r.error()));
}

void App::apply_settings() {
    apply_graphics();
    hud::set_layout(settings_.layout);
    if (sound_) {
        sound_->set_volumes(settings_.master, settings_.machines, settings_.ambience);
        sound_->set_muted(settings_.muted);
    }
}

void App::settings_changed() {
    apply_settings();
    if (settings_.fullscreen != is_fullscreen()) set_fullscreen(settings_.fullscreen);
    settings_.fullscreen = is_fullscreen();
    if (!opt_.smoke_frames) settings_.save();
}

std::pair<render::Vec3, double> App::bounds_of(size_t i) {
    // Box3().setFromObject(root): the world box of the model as posed; its centre and half its diagonal.
    auto& e = driven_->at(i);
    auto& rig = e.machine->model();
    rig.update_world(&renderer_->fleet()->placed[e.placed].root);  // (the car's and the wagon's parts are not kept up to date)
    const auto tris = machines::subtree_tris(rig, 0);
    const auto& w = rig.at(0).world.e;
    double lo[3] = {1e30, 1e30, 1e30}, hi[3] = {-1e30, -1e30, -1e30};
    for (size_t k = 0; k + 2 < tris.size(); k += 3) {
        const double x = tris[k], y = tris[k + 1], z = tris[k + 2];
        const double p[3] = {w[0] * x + w[4] * y + w[8] * z + w[12], w[1] * x + w[5] * y + w[9] * z + w[13], w[2] * x + w[6] * y + w[10] * z + w[14]};
        for (int a = 0; a < 3; ++a) {
            lo[a] = std::min(lo[a], p[a]);
            hi[a] = std::max(hi[a], p[a]);
        }
    }
    if (lo[0] > hi[0]) {
        const auto t = e.machine->translation();
        return {render::Vec3{t[0], t[1], t[2]}, 4.0};
    }
    const double dx = hi[0] - lo[0], dy = hi[1] - lo[1], dz = hi[2] - lo[2];
    return {render::Vec3{(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2}, std::sqrt(dx * dx + dy * dy + dz * dz) / 2};
}

/// The physics runs at 60 steps a second, whatever the screen shows: drawn where the last step left them, the machines
/// (and the camera on them) moved by jerks at 75, 120 or 144 Hz. So they are drawn between the last two steps, as far
/// along as the time since says: at most a sixtieth of a second late. Only the picture: the physics is not touched.
void App::smooth_machines(int steps) {
    auto* fleet = renderer_->fleet();
    if (!fleet || !smoothing()) return;
    const size_t n = fleet->placed.size();
    if (pose_now_.size() != n) {
        pose_now_.resize(n);
        for (size_t k = 0; k < n; ++k) pose_now_[k] = fleet->placed[k].root;
        pose_was_ = pose_now_;
    }
    if (steps > 0) {
        pose_was_.swap(pose_now_);
        for (size_t k = 0; k < n; ++k) pose_now_[k] = fleet->placed[k].root;
        pose_steps_ = steps;
    }
    // After two steps in one frame, the pose before is two steps back.
    const double t = std::clamp(1 - (1 - sim_->step_fraction()) / pose_steps_, 0.0, 1.0);
    smooth_t_ = t;
    for (size_t k = 0; k < n; ++k) {
        const auto &a = pose_was_[k], &b = pose_now_[k];
        const double dx = b.e[12] - a.e[12], dy = b.e[13] - a.e[13], dz = b.e[14] - a.e[14], d2 = dx * dx + dy * dy + dz * dz;
        if (d2 > 4) continue;  // put somewhere else (R)
        bool same = true;
        for (size_t i = 0; i < 16 && same; ++i) same = a.e[i] == b.e[i];
        if (same) continue;
        three::Vec3 pa, pb, sa, sb;
        three::Quat qa, qb;
        a.decompose(pa, qa, sa);
        b.decompose(pb, qb, sb);
        const double sign = qa.x * qb.x + qa.y * qb.y + qa.z * qb.z + qa.w * qb.w < 0 ? -1 : 1;
        three::Quat q{qa.x + (qb.x * sign - qa.x) * t, qa.y + (qb.y * sign - qa.y) * t, qa.z + (qb.z * sign - qa.z) * t, qa.w + (qb.w * sign - qa.w) * t};
        const double l = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        q = {q.x / l, q.y / l, q.z / l, q.w / l};
        fleet->placed[k].root.compose({pa.x + dx * t, pa.y + dy * t, pa.z + dz * t}, q, sb);
    }
}

/// After the picture: the rigs back where the physics has them (drawing them moved their world matrices, which the next
/// step's tools read).
void App::unsmooth_machines() {
    auto* fleet = renderer_->fleet();
    if (!fleet || !smoothing() || pose_now_.size() != fleet->placed.size()) return;
    for (size_t k = 0; k < pose_now_.size(); ++k) {
        fleet->placed[k].root = pose_now_[k];
        fleet->placed[k].rig->update_world(&fleet->placed[k].root);
    }
}

double App::radius_of(size_t i) {
    if (i >= radii_.size()) radii_.resize(i + 1, 0);
    if (radii_[i] == 0) radii_[i] = bounds_of(i).second;
    return radii_[i];
}

void App::draw_screens() {
    if (loading()) return;  // behind the loading screen
    if (garage_.open && menu_.open) {
        // LOAD GAME over the valley: the garage comes back with the menu closed.
    } else if (garage_.open) {
        auto r = screens::draw_garage(fonts_, garage_, cards_, settings_);
        if (r.load && !net_) {
            menu_.show(screens::Page::load);
            menu_.playing = garage_.started;
            read_slots();
        }
        if (r.multiplayer) {
            menu_.show(screens::Page::multiplayer);
            menu_.playing = garage_.started;
        }
        if (r.select >= 0) driven_->select(size_t(r.select));
        if (r.layout) settings_changed();
        if (r.drive) drive_selected();
    } else {
        draw_hud();
        draw_mission();
        draw_map();
        draw_net();
    }
    if (menu_.open) {
        bool changed = false;
        screens::NetView nv;
        if (net_) {
            nv.active = true;
            nv.host = net_->host();
            nv.code = net_->code();
            nv.status = net_->status();
            for (const auto& p : net_->players())
                nv.players.push_back(p.name + (p.id == net_->me() ? " (you)" : p.id == 0 ? " (host)" : "") + "  \xC2\xB7  " +
                                     (p.machine >= 0 && size_t(p.machine) < driven_->size() ? hud::info_of(driven_->at(size_t(p.machine))).name : std::string("choosing")));
        }
        if (net_) {
            const auto c = driven_->counts();
            for (size_t t = 0; t < c.size(); ++t)
                if (c[t]) nv.vehicles += std::format("{}{} {}", nv.vehicles.empty() ? "" : ", ", c[t], machines::TYPE_NAMES[t].name);
        }
        menu_.others = own_vehicles();
        menu_.playing = garage_.started || !garage_.open;
        for (size_t i = 0; i < cards_.size() && i < next_shot_; ++i)
            if (const int t = machines::type_of(driven_->at(i).name); t >= 0) menu_.vehicles[size_t(t)] = {cards_[i].picture, cards_[i].uv0, cards_[i].uv1};
        const auto act = screens::draw_menu(fonts_, menu_, settings_, changed, hud::info_of(driven_->active()).name, nv);
        if (changed) settings_changed();
        // menu.ts: resume closes it; the garage and reset close it too (the garage opens in its place).
        if (act == screens::Action::garage) {
            menu_.open = false;
            garage_.open = true;
            garage_.selected = driven_->active_index();
            garage_.scroll = true;
        } else if (act == screens::Action::resume) menu_.open = false;
        else if (act == screens::Action::hangar) {
            hangar_mine();
            menu_.open = false;
        }
        else if (act == screens::Action::reset) {
            reset_mine();
            menu_.open = false;
        }
        else if (act == screens::Action::quit) quit_ = true;
        else if (act == screens::Action::slots) {
            menu_.playing = true;
            read_slots();
        } else if (act == screens::Action::save) {
            if (auto r = save_game(slot_file(menu_.slot)); r) {
                menu_.open = false;
                garage_.saves = true;
                tell(std::format("Game saved in slot {}", menu_.slot + 1));
            } else {
                menu_.trouble = "The game could not be saved: " + r.error();
                read_slots();
            }
        } else if (act == screens::Action::load) {
            if (auto r = load_game_file(slot_file(menu_.slot)); !r) menu_.trouble = "This game cannot be loaded: " + r.error();
        }
        else if (act == screens::Action::host) create_room();
        else if (act == screens::Action::open_here) start_net(true, "");
        else if (act == screens::Action::fresh) {
            Options o = again();
            o.load.clear();
            o.fleet.reset();
            reload_ = std::move(o);
            quit_ = true;
        }
        else if (act == screens::Action::join) join_game(menu_.code);
        else if (act == screens::Action::leave) stop_net(net_ && net_->host() ? "You ended the game" : "You left the game");
    }
}

void App::draw_hud() {
    auto& e = driven_->active();
    hud::Frame fr;
    (void)e;
    fr.info = info(driven_->active_index());
    fr.gear = gears_[driven_->active_index()];
    fr.fps = frame_ms_ > 0 ? 1000.0 / frame_ms_ : 0.0;
    fr.grains = sim_->grains().count();
    fr.sim = std::format("soil {} \xC2\xB7 water GPU", gpu_grains_ ? std::string("GPU") : std::format("CPU {} threads", jobs_ ? jobs_->threads() : 1u));
    fr.muted = settings_.muted;
    fr.help = help_;
    fr.stats = settings_.stats;
    fr.active = driven_->active_index();
    if (fr.active >= driven_->originals())  // a further one: its type's picture
        for (size_t i = driven_->originals(); i-- > 0;)
            if (driven_->at(i).name == driven_->active().name) fr.active = i;
    for (size_t i = 0; i < driven_->originals(); ++i) {
        const auto in = hud::info_of(driven_->at(i));
        hud::Frame::Pick pk{in.name, in.model, in.special};
        if (i < cards_.size() && next_shot_ > i) {
            pk.picture = static_cast<unsigned long long>(cards_[i].picture);
            pk.v0 = cards_[i].uv0.y;
            pk.v1 = cards_[i].uv1.y;
        }
        pk.count = 0;
        for (size_t k = 0; k < driven_->size(); ++k)
            if (driven_->at(k).name == driven_->at(i).name) {
                ++pk.count;
                pk.taken += net_ && !net_->free_for_me(k);
            }
        fr.fleet.push_back(pk);
    }
    if (const int pick = hud::draw(fonts_, fr); pick >= 0) {
        // The type this player is in already: the next one of it that is free.
        const size_t n = driven_->size(), now = driven_->active_index();
        size_t to = size_t(pick);
        if (driven_->at(now).name == driven_->at(to).name)
            for (size_t k = 1; k <= n; ++k)
                if (const size_t i = (now + k) % n; driven_->at(i).name == driven_->at(to).name && (!net_ || net_->free_for_me(i))) { to = i; break; }
        if (take_machine(to)) follow_ = true;
    }
}

void App::draw_mission() {
    if (!mission_ || !driven_) return;
    auto& e = driven_->active();
    const auto t = machine_pos(driven_->active_index());
    MissionUi::Frame fr;
    fr.m = mission_.get();
    fr.camera = view_cam_;
    fr.you_x = t[0];
    fr.you_z = t[2];
    fr.ground_y = sim_->terrain().height_at(t[0], t[2]);
    fr.machine = hud::info_of(e).name;
    fr.help_open = help_;
    if (net_ && net_->phase() == NetSession::Phase::playing) fr.team = net_->team();
    mission_ui_.draw(fonts_, fr, frame_ms_ / 1000.0);
}

void App::draw_map() {
    if (!map_ || !driven_) return;
    std::vector<MapView::Marker> ms;
    for (size_t i = 0; i < driven_->size(); ++i) {
        auto& e = driven_->at(i);
        const auto t = machine_pos(i);
        const auto q = machines::world_quat(guest() ? renderer_->fleet()->placed[e.placed].root : e.machine->root);
        MapView::Marker m;
        m.x = t[0];
        m.z = t[2];
        m.fx = 2 * (q.x * q.z + q.w * q.y);      // the machine's +Z (forward) on the ground
        m.fz = 1 - 2 * (q.x * q.x + q.y * q.y);
        m.self = i == driven_->active_index();
        m.colour = IM_COL32(236, 236, 228, 255);
        m.label = hud::info_of(e).name;
        if (net_)
            if (const auto* p = net_->driver(i)) {
                m.colour = IM_COL32(255, 196, 80, 255);  // another player's
                m.label = p->name + " \xC2\xB7 " + m.label;
            }
        ms.push_back(std::move(m));
    }
    if (mission_) {
        const auto [lx, lz] = mission_->lake_centre();
        const auto [tx, tz] = mission_->target();
        ms.push_back({lx, lz, 0, 0, IM_COL32(96, 178, 226, 255), "LAKE", false});
        ms.push_back({tx, tz, 0, 0, IM_COL32(120, 200, 110, 255), "RIVER", false});
        if (mission_->canal() && !mission_->joined()) {
            const auto [wx, wz] = mission_->front();
            ms.push_back({wx, wz, 0, 0, IM_COL32(170, 220, 250, 255), "water front", false});
        }
    }
    map_->minimap = !help_ && !(mission_ && mission_ui_.card_open());
    map_->draw(ms);
}

void App::measure(double wall_ms, double cpu_ms, uint64_t steps_before) {
    // The warm-up (loading, first uploads, shader caches) is left out: the clock starts after it.
    if (frames_ <= opt_.warmup) {
        if (frames_ == opt_.warmup) {
            run_.proc.restart();
            run_.next_sample_s = 0;
            if (sim_) run_.prev = sim_->stats();
        }
        return;
    }
    auto& r = run_;
    ++r.measured;
    r.wall_ms.add(wall_ms);
    r.cpu_ms.add(cpu_ms);
    r.world_ms.add(last_world_ms_);
    const double gms = timer_ ? timer_->total_ms() : 0.0;
    if (gms > 0) r.gpu_ms.add(gms);
    if (timer_)
        for (auto& sp : timer_->last()) r.gpu_spans[sp.name].add(sp.ms);
    if (sim_) {
        // This frame's steps: the difference of the running totals.
        const auto& s = sim_->stats();
        const uint64_t n = steps_ - steps_before;
        if (n > 0) {
            r.step_scene.add((s.total_actors_ms - r.prev.total_actors_ms) / double(n));
            r.step_grains.add((s.total_grains_ms - r.prev.total_grains_ms) / double(n));
            r.step_rapier.add((s.total_rapier_ms - r.prev.total_rapier_ms) / double(n));
            r.step_relax.add((s.total_relax_ms - r.prev.total_relax_ms) / double(n));
        }
        r.colliders.add(s.total_colliders_ms - r.prev.total_colliders_ms);
        r.prev = s;
    }
    // Twice a second: the process, the GPU's busy share, video memory.
    r.usage = r.proc.sample();
    if (r.usage.wall_s >= r.next_sample_s) {
        r.next_sample_s = r.usage.wall_s + 0.5;
        r.gpu_busy_now = gpu_usage_ ? gpu_usage_->sample() : std::nullopt;
        if (r.gpu_busy_now) r.gpu_busy.add(*r.gpu_busy_now);
        if (dev_) {
            const auto m = dev_->memory();
            r.vram_peak = std::max(r.vram_peak, m.local_usage);
            r.shared_peak = std::max(r.shared_peak, m.shared_usage);
        }
    }
    if (trace_)
        trace_ << std::format("{},{:.4f},{:.4f},{:.4f},{},{:.4f},{},{}\n", frames_, wall_ms, cpu_ms, last_world_ms_,
                              steps_ - steps_before, gms, r.gpu_busy_now ? std::format("{:.1f}", *r.gpu_busy_now) : "",
                              sim_ ? sim_->grains().count() : (world_ ? world_->grain_count() : 0u));
}

std::string App::run_json() const {
    const auto& r = run_;
    const auto& u = r.usage;
    const auto wall = r.wall_ms.summary();
    std::string spans;
    for (auto& [name, sr] : r.gpu_spans) spans += (spans.empty() ? "" : ", ") + core::json_summary(name, sr.summary());
    std::string steps;
    if (sim_)
        steps = std::format(",\n    \"step_ms\": {{{}, {}, {}, {}}},\n    {}", core::json_summary("scene", r.step_scene.summary()),
                            core::json_summary("grains", r.step_grains.summary()), core::json_summary("rapier", r.step_rapier.summary()),
                            core::json_summary("slumping", r.step_relax.summary()), core::json_summary("colliders_ms_frame", r.colliders.summary()));
    const auto busy = r.gpu_busy.summary();
    const size_t terrain_bytes = sim_ ? sim_->terrain().store().bytes() : 0;
    return std::format(
        R"J("run": {{
    "warmup_frames": {}, "frames_measured": {}, "seconds": {:.3f}, "vsync": {},
    "fps": {{"average": {:.2f}, "low_1pct": {:.2f}, "from_p99_frame": {:.2f}}},
    {},
    {},
    {},
    {},
    "gpu_spans_ms": {{{}}}{},
    "cpu": {{"process_percent": {:.2f}, "threads": {}, "user_s": {:.3f}, "kernel_s": {:.3f}}},
    "ram_mb": {{"working_set": {:.1f}, "peak_working_set": {:.1f}, "terrain_store": {:.1f}}},
    "vram_mb": {{"peak_local_usage": {:.1f}, "peak_shared_usage": {:.1f}}},
    "gpu_busy_percent": {{"available": {}, "samples": {}, "mean": {:.1f}, "max": {:.1f}}}
  }},)J",
        opt_.warmup, r.measured, u.wall_s, opt_.vsync, core::fps_of(wall.mean), core::fps_of(wall.worst_1pct), core::fps_of(wall.p99),
        core::json_summary("frame_ms", wall), core::json_summary("frame_cpu_ms", r.cpu_ms.summary()),
        core::json_summary("world_ms", r.world_ms.summary()), core::json_summary("gpu_ms", r.gpu_ms.summary()), spans, steps,
        u.cpu_percent(), u.cores, u.user_s, u.kernel_s, u.working_set / 1048576.0, u.peak_working_set / 1048576.0,
        terrain_bytes / 1048576.0, r.vram_peak / 1048576.0, r.shared_peak / 1048576.0, busy.count > 0, busy.count, busy.mean, busy.max);
}

void App::write_report(int exit_code) {
    if (opt_.report.empty()) return;
    const auto& info = dev_ ? dev_->info() : gpu::AdapterInfo{};
    const auto mem = dev_ ? dev_->memory() : gpu::MemoryInfo{};
    // What ran: the Phase 2 scene, or the game's world.
    std::string scene;
    if (world_) {
        const auto& s = world_->stats();
        scene = std::format(
            R"J("scene": "phase 2 diagnostics",
  "rapier": {{"bodies": {}, "colliders": {}, "awake": {}, "rays": {}, "rays_hit": {}, "last_step_ms": {:.4f}}},
  "grains": {{"count": {}, "heap_top_m": {:.3f}, "ground_misses": {}, "last_step_ms": {:.4f}}},)J",
            s.rapier.bodies, s.rapier.colliders, s.rapier.awake, s.rays, s.rays_hit, s.rapier_ms, world_->grain_count(),
            s.heap_top, s.ground_misses, s.grains_ms);
    } else if (sim_) {
        const auto& s = sim_->stats();
        const auto& g = wgpu_->stats();
        auto rc = sim_->physics().counts();
        // What the world's GPU half holds, by part (sizes as the driver allocates them for the app's own).
        auto alloc = [&](gpu::Resource& r) -> uint64_t {
            if (!r.res) return 0;
            const auto desc = r.res->GetDesc();
            return dev_->raw()->GetResourceAllocationInfo(0, 1, &desc).SizeInBytes;
        };
        const uint64_t water_b = wgpu_->water().bytes(), mirror_b = wgpu_->bytes() - water_b;
        const uint64_t grains_b = gpu_grains_ ? gpu_grains_->bytes() : 0;
        const uint64_t view_b = alloc(scene_) + alloc(view_grains_buf_) + renderer_->bytes();
        const auto& rs = renderer_->stats();
        scene = std::format(
            R"J("scene": "phase 6 view of the world (scripted river-bank trench)",
  "view": {{"chunks_by_detail": [{}, {}, {}, {}], "chunks_culled": {}, "shadow_chunks": {}, "trees": {}, "trees_far": {}, "boulders": {}, "rocks": {}, "rocks_drawn": {}, "rocks_shadow": {}, "far_triangles": {}, "machines": {}, "machine_meshes": {}, "machine_instances": {}, "machine_draws": {}, "machine_shadow_draws": {}, "trees_by_tier": [{}, {}, {}, {}], "trees_shadow": {}, "trees_hidden": {}, "tree_draws": {}, "ground_triangles": {}, "startup_colour_ms": {:.1f},
            "recoloured_vertices": {}, "colour_uploaded_mb": {:.3f}, "camera": [{:.2f}, {:.2f}, {:.2f}]}},
  "world": {{"steps": {}, "frames": {}, "collider_tiles_rebuilt": {}, "rapier_bodies": {}, "rapier_colliders": {},
            "last_step_ms": {{"scene": {:.4f}, "grains": {:.4f}, "rapier": {:.4f}, "slumping": {:.4f}}}, "colliders_ms": {:.4f}}},
  "grains": {{"solver": "{}", "in_play": {}, "poured": {}}},
  "water": {{"ticks": {}, "bands": {}, "ground_uploads": {}, "ground_uploaded_mb": {:.3f}, "trench_depth_m": {:.3f},
            "gpu_mb": {:.1f}, "tiles_worked": {}, "tiles_total": {}}},
  "gpu_memory_mb": {{"water": {:.1f}, "ground_mirror": {:.1f}, "grains": {:.1f}, "view": {:.1f}, "tracked_total": {:.1f}}},)J",
            rs.chunks[0], rs.chunks[1], rs.chunks[2], rs.chunks[3], rs.culled, rs.shadow_chunks, rs.trees, rs.trees_far, rs.boulders, rs.rocks, rs.rocks_drawn, rs.rocks_shadow, rs.far_triangles, rs.machines, rs.machine_meshes, rs.machine_instances, rs.machine_draws, rs.machine_shadow_draws, rs.trees_drawn[0], rs.trees_drawn[1], rs.trees_drawn[2], rs.trees_drawn[3], rs.trees_shadow, rs.trees_hidden, rs.tree_draws, rs.triangles, rs.startup_colour_ms, rs.recoloured,
            rs.uploaded_bytes / 1048576.0, cam_.target.x, cam_.target.y, cam_.target.z,
            s.steps, s.frames, s.tiles_rebuilt, rc ? rc->bodies : 0, rc ? rc->colliders : 0, s.actors_ms, s.grains_ms,
            s.rapier_ms, s.relax_ms, s.colliders_ms, gpu_grains_ ? "gpu" : "cpu", sim_->grains().count(), demo_.spilled,
            g.ticks, g.bands, g.uploads, g.uploaded_bytes / 1048576.0, double(sim_->depth_at(demo_.x, demo_.z + demo_.dir * 5)),
            wgpu_->bytes() / 1048576.0, wgpu_->water().active_tiles(), gpu::GpuWater::kTiles, water_b / 1048576.0, mirror_b / 1048576.0, grains_b / 1048576.0, view_b / 1048576.0,
            (water_b + mirror_b + grains_b + view_b) / 1048576.0);
        if (driven_)
            scene += std::format("\n  \"sound\": {{\"recordings\": {}, \"device\": {}, \"rendered_s\": {:.2f}, \"peak\": {:.3f}, \"finite\": {}, \"error\": \"{}\"}},",
                                 sound_ ? sound_->sounds() : 0, sound_ && sound_->has_device(), sound_ ? sound_->rendered_s() : 0.0,
                                 sound_ ? sound_->peak() : 0.0f, !sound_ || !sound_->bad(), json_escape(sound_error_));
    }
    std::string fails;
    for (auto& f : failures_) fails += std::format("{}\"{}\"", fails.empty() ? "" : ", ", json_escape(f));
    std::string spans;
    if (timer_)
        for (auto& sp : timer_->last())
            spans += std::format("{}{{\"name\": \"{}\", \"ms\": {:.4f}}}", spans.empty() ? "" : ", ", sp.name, sp.ms);
    std::string warns;
    for (const auto& w : gpu_warnings_) warns += (warns.empty() ? "\"" : ", \"") + json_escape(w) + "\"";
    // The start: each stage's time on the loader's thread, and what the loading screen drew meanwhile.
    std::string stages;
    for (size_t k = 0; k < kLoadSteps.size(); ++k) stages += std::format("{}{{\"stage\": \"{}\", \"ms\": {:.1f}}}", k ? ", " : "", kLoadSteps[k].label, load_stats_.stage_ms[k]);
    const std::string loading = std::format("{{\"seconds\": {:.2f}, \"frames\": {}, \"longest_frame_ms\": {:.1f}, \"stages\": [{}]}}", load_stats_.seconds,
                                            load_stats_.frames, load_stats_.longest_ms, stages);
    std::ofstream f(opt_.report);
    f << std::format(
        R"({{
  "ok": {},
  "failures": [{}],
  "loading": {},
  "rust": {{"abi": {}, "versions": "{}"}},
  "adapter": {{"name": "{}", "software": {}, "vendor_id": {}, "device_id": {}, "dedicated_vram_mb": {:.0f},
              "feature_level": "{}_{}", "shader_model": "{}.{}", "binding_tier": {}, "wave_lanes": [{}, {}], "tearing": {},
              "uma": {}, "integrated": {}, "budget_mb": {:.0f}, "warnings": [{}], "device_lost": "{}"}},
  "graphics": {{"quality": "{}", "preset": "{}", "render_scale": {:.2f}, "shadow_map": {}, "outlines": {}, "grass": {}, "msaa": "none: the native view has no multisampling"}},
  "memory_mb": {{"local_usage": {:.1f}, "local_budget": {:.1f}, "shared_usage": {:.1f}}},
  "frames": {}, "fixed_steps": {}, "window": [{}, {}],
  "timing_ms_smoothed": {{"frame_cpu": {:.3f}, "world": {:.3f}, "gpu": {:.4f}}},
  "gpu_spans_last_frame": [{}],
  {}
  {}
  "capture": {{"done": {}, "grain_pixels": {}, "terrain_pixels": {}, "water_pixels": {}, "sky_pixels": {}, "tree_pixels": {}, "rock_pixels": {}, "machine_pixels": {}, "background_pixels": {}}},
  "note": "WARP and CI runners measure correctness, not performance"
}}
)",
        exit_code == 0, fails, loading, DIRT_FFI_ABI_VERSION, json_escape(versions_), json_escape(info.name), info.software,
        info.vendor_id, info.device_id, info.dedicated_vram / 1048576.0, (info.feature_level >> 12) & 0x1F,
        (info.feature_level >> 8) & 0xF, info.shader_model >> 4, info.shader_model & 0xF, int(info.binding_tier),
        info.wave_lanes_min, info.wave_lanes_max, info.tearing, info.uma, gpu::req::integrated(gpu::caps_of(info, true)),
        info.budget / 1048576.0, warns, json_escape(device_lost_), settings_.quality, preset_->name,
        renderer_ ? renderer_->scale() : 1.0, renderer_ ? renderer_->shadow_size() : 0u, preset_->outlines, preset_->grass, mem.local_usage / 1048576.0, mem.local_budget / 1048576.0,
        mem.shared_usage / 1048576.0, frames_, steps_, swap_ ? swap_->width() : 0, swap_ ? swap_->height() : 0,
        cpu_frame_ms_, world_ms_, gpu_ms_, spans, run_json(), scene, capture_.done,
        capture_.grain_pixels, capture_.terrain_pixels, capture_.water_pixels, capture_.sky_pixels, capture_.tree_pixels, capture_.rock_pixels, capture_.machine_pixels, capture_.background_pixels);
}

void App::bench_frame(double wall_ms, double cpu_ms) {
    bench::FrameSample f;
    f.wall_ms = wall_ms;
    f.cpu_ms = cpu_ms;
    f.world_ms = last_world_ms_;
    if (timer_ && timer_->total_ms() > 0) f.gpu_ms = timer_->total_ms();
    bench_->after_frame(f);
    if (!bench_->done()) return;
    // The report, in bench.ts's form (its "results" rows have the same names), and a line per scenario.
    const auto& info = dev_->info();
    std::map<std::string, std::string> env{
        {"build", "native"},
        {"gpu", info.name},
        {"gpuVendor", std::format("{:04x}", info.vendor_id)},
        {"softwareGpu", info.software ? "true" : "false"},
        {"integratedGpu", integrated_ ? "true" : "false"},
        {"quality", settings_.quality},
        {"preset", preset_->name},
        {"renderScale", std::format("{}", renderer_ ? renderer_->scale() : 1.0)},
        {"cores", std::to_string(std::thread::hardware_concurrency())},
        {"grainSolver", gpu_grains_ ? "gpu" : "cpu threads"},
        {"canvas", std::format("{}x{}", swap_->width(), swap_->height())},
        {"vsync", opt_.vsync ? "true" : "false"},
        {"scale", std::format("{}", opt_.bench_scale)},
        {"versions", versions_},
        {"mode", opt_.bench_scale < 1 ? "shortened (--bench-scale): timings not comparable" : "real time"},
    };
    const auto u = run_.proc.sample();
    std::map<std::string, double> mem{{"workingSetMB", double(u.working_set) / 1048576.0}, {"peakWorkingSetMB", double(u.peak_working_set) / 1048576.0},
                                      {"peakVramMB", double(run_.vram_peak) / 1048576.0}};
    std::ofstream out(opt_.bench_out, std::ios::binary);
    out << bench_->json(env, mem);
    SDL_Log("benchmark done: %s", opt_.bench_out.c_str());
    for (const auto& l : bench_->lines()) SDL_Log("  %s", l.c_str());
    if (!out) failures_.push_back("could not write " + opt_.bench_out);
}

void App::bench_panel() {
    // bench.ts progress(): which scenario, settling or measuring, and how long is left.
    const auto* s = bench_->current();
    if (!s) return;
    ImGui::SetNextWindowPos({12, 12});
    ImGui::SetNextWindowBgAlpha(0.88f);
    ImGui::Begin("##bench", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoInputs |
                                        ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav);
    ImGui::TextColored({0.91f, 0.69f, 0.29f, 1}, "BENCHMARK %zu/%zu: %s", bench_->index(), bench_->total(), s->name);
    ImGui::SameLine();
    ImGui::Text(" - %s - %.0f s of simulation left", bench_->measuring() ? "measuring" : "settling", std::ceil(bench_->seconds_left()));
    ImGui::TextUnformatted(s->what);
    ImGui::TextDisabled("Leave the window in front and don't touch the controls.");
    ImGui::End();
}

}  // namespace app
