// The native application: an SDL3 window, Direct3D 12, the game's simulation in one loop (Phase 4.4:
// sim::World with its GPU half, driven by a scripted stand-in for the machines), the game's 3D view of
// it (Phase 6, app::Renderer) with the browser's orbit camera, and a Dear ImGui overlay. --diag runs the Phase 2 diagnostic scene instead.
#pragma once

#include "app/bench.hpp"
#include "app/diag_world.hpp"
#include "app/options.hpp"
#include "app/image_file.hpp"
#include "app/loading.hpp"
#include "app/quality.hpp"
#include "app/renderer.hpp"
#include "app/gpu_usage.hpp"
#include "app/game_sound.hpp"
#include "app/hud.hpp"
#include "app/map_view.hpp"
#include "app/mission_ui.hpp"
#include "app/net_session.hpp"
#include "app/screens.hpp"
#include "app/settings.hpp"
#include "app/splash.hpp"
#include "core/jobs.hpp"
#include "core/metrics.hpp"
#include "gpu/grains_gpu.hpp"
#include "gpu/world_gpu.hpp"
#include "machines/driven.hpp"
#include "save/save_game.hpp"
#include "scenery/breaking.hpp"
#include "scenery/crops.hpp"
#include "scenery/ground_cover.hpp"
#include "scenery/props.hpp"
#include "scenery/trees.hpp"
#include "sim/riverbank_demo.hpp"
#include "gpu/d3d12.hpp"
#include "gpu/pipelines.hpp"
#include "render/view.hpp"

#include <deque>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <vector>

struct SDL_Window;

namespace app {

class App {
public:
    /// Creates the window, the device and everything else; the error is a sentence for the user.
    static std::expected<std::unique_ptr<App>, std::string> create(const Options& o);
    /// Runs until the window closes (or the smoke frames are done); returns the process exit code.
    int run();
    /// After run(): the options to start again with, when the player loaded a saved game.
    const std::optional<Options>& reload() const { return reload_; }
    ~App();

private:
    App() = default;
    std::expected<void, std::string> init(const Options& o);
    gpu::Result<> create_scene_texture(uint32_t w, uint32_t h);
    // The start (docs/NATIVE_PHASE7.md 7.6): init_world() on a loader thread while this one draws the loading screen.
    std::expected<void, std::string> load_game();
    std::expected<void, std::string> init_world();
    std::expected<void, std::string> finish_world();
    gpu::Result<> splash_frame(double dt);
    std::optional<ImTextureID> picture(const Image& im, gpu::Resource& tex, const wchar_t* name);
    gpu::Result<> capture_back(ID3D12GraphicsCommandList* cl, gpu::Resource& to, D3D12_PLACED_SUBRESOURCE_FOOTPRINT& fp);
    bool sim_ready() const { return world_ || (sim_ && renderer_ && view_grains_map_); }
    gpu::Result<> frame(double dt);
    gpu::Result<> diag_view(ID3D12GraphicsCommandList* cl, uint32_t slot);
    gpu::Result<> world_view(ID3D12GraphicsCommandList* cl, uint32_t slot, const std::optional<std::array<int, 4>>& surface, double dt);
    void overlay();
    void world_overlay();
    void smoke_checks();
    gpu::Result<> capture_check();
    void write_report(int exit_code);
    void measure(double wall_ms, double cpu_ms, uint64_t steps_before);
    std::string run_json() const;

    Options opt_;
    /// Where the camera looks: --look's point, else the demo's trench, 5 m on towards the water.
    std::pair<double, double> look_at_xz() const {
        return opt_.look ? *opt_.look : std::pair{demo_.x, demo_.z + demo_.dir * 5};
    }
    /// Where the camera aims: 2.2 m over the active machine when following it (main.ts), else over look_at_xz().
    SDL_Window* window_ = nullptr;
    bool imgui_ = false;

    std::optional<gpu::Device> dev_;
    std::optional<gpu::FrameRing> ring_;
    std::optional<gpu::Swapchain> swap_;
    std::optional<gpu::DescriptorHeap> srv_;  // shader-visible: scene UAV, scene SRV, ImGui's textures
    std::optional<gpu::GpuTimer> timer_;
    gpu::Pipeline diag_, grains_, blit_;
    gpu::Resource scene_;
    gpu::DescriptorHeap::Slot scene_uav_, scene_srv_;
    // Upload heap, persistently mapped, one region per frame in flight: the CPU writes, the GPU reads.
    gpu::Resource heights_, bodies_, grains_buf_;
    float* bodies_map_ = nullptr;
    float* grains_map_ = nullptr;

    std::optional<DiagWorld> world_;  // --diag only

    LoadProgress load_;
    SplashFade splash_;
    SplashArt art_;
    gpu::Resource splash_bg_, splash_icons_;
    bool splash_on_ = true;                   // still over the game
    std::optional<gpu::FrameRing> load_ring_;  // the loader's own command lists
    uint32_t load_w_ = 0, load_h_ = 0;        // the window's size when it began
    struct {
        double seconds = 0, longest_ms = 0;   // the loader's time; the longest wait between two frames meanwhile
        uint64_t frames = 0;                  // drawn meanwhile
        std::array<double, size_t(LoadStage::done)> stage_ms{};
    } load_stats_;
    gpu::Resource splash_rb_;                 // a smoke run's picture of it (readback)
    D3D12_PLACED_SUBRESOURCE_FOOTPRINT splash_fp_{};

    // The game's world (Phase 4.4).
    std::unique_ptr<core::Jobs> jobs_;
    std::unique_ptr<sim::World> sim_;
    std::unique_ptr<gpu::WorldGpu> wgpu_;
    gpu::GpuGrains* gpu_grains_ = nullptr;  // owned by the world's grains, when on the GPU
    sim::RiverbankDemo demo_;
    std::unique_ptr<Renderer> renderer_;  // the 3D view (Phase 6)
    std::unique_ptr<scenery::Breaking> breaking_;  // what the rock breaker's blows do
    struct Chip { three::Vec3 at, v; scenery::Quat q; double size, age; uint32_t variant; };
    std::vector<Chip> chips_;  // thrown up by its blows: seen only
    void throw_chips(const three::Vec3& at, double volume);
    size_t bedded_gone_ = 0;
    std::unique_ptr<mission::Mission> mission_;  // the first mission (M3): on the highland map, in play
    MissionUi mission_ui_;
    render::Camera view_cam_;  // the 3D view's camera, last frame (the mission's markers)
    double garage_swing_ = 0;  // the garage camera's swing before the hangar
    std::unique_ptr<MapView> map_;        // the minimap and the full map (docs/NATIVE_MISSION.md, M2)
    std::unique_ptr<scenery::Forest> forest_;      // the trees as bodies (Phase 6.6b), on the vegetation pack
    std::vector<scenery::TreeHitter> tree_hitters_;  // what fells them: the machines' tools, then the rest
    std::mt19937 random_{std::random_device{}()};   // Math.random: the chips
    std::unique_ptr<scenery::Boulders> boulders_;  // the loose boulders as bodies (Phase 6.6a), on the rock pack
    std::unique_ptr<scenery::Rocks> rocks_;        // the bedded rocks' colliders
    std::unique_ptr<scenery::Props> props_;        // what people built, as bodies (Phase 6.6c)
    std::unique_ptr<scenery::Crops> crops_;        // the fields' plants (drawn; flattened where driven or dug)
    std::unique_ptr<scenery::GroundCover> cover_;  // grass, flowers, bushes (drawn; trampled where driven or dug)
    bool cover_dirty_ = true, cover_grass_ = true;  // to hand the renderer again; the grass setting it last had
    machines::Traces traces_;                      // the tyre and track prints, shared by every machine (Phase 6.7)
    std::vector<DirtBody> prop_bodies_;            // scratch: the props' bodies, read each step
    std::vector<float> mover_poses_, loose_poses_, debris_poses_;
    std::expected<void, std::string> update_props();
    void wire_traces(const machines::Driven::Entry& e);
    void wire_breaker(const machines::Driven::Entry& e);
    void wire_tools(const machines::Driven::Entry& e);
    void wire_body(const machines::Driven::Entry& e);
    std::expected<void, std::string> make_copies(const std::string& models);  // a room's further vehicles, while loading
    void join_game(const std::string& code);
    Options again();
    std::unique_ptr<machines::Driven> driven_;  // the machines that drive (Phase 6.5b), on the renderer's fleet
    std::unique_ptr<bench::Bench> bench_;       // --bench: the browser's benchmark scenarios (Phase 7.2)
    void bench_frame(double wall_ms, double cpu_ms);
    void bench_panel();
    machines::Input controls_;            // the player's, read each frame (input.ts)
    bool follow_ = false;                 // the camera on the active machine (once the player drives, or --drive)
    void read_controls();
    void read_keys();
    void draw_hud();
    void draw_map();
    void draw_mission();
    // Multiplayer (docs/NATIVE_MULTIPLAYER.md): the session while in a game with others.
    std::unique_ptr<NetSession> net_;
    struct Notice { std::string text; double age = 0; };
    std::deque<Notice> notices_;
    bool net_seen_peer_ = false;     // a smoke run: the other player was there
    double net_wait_s_ = 0;          // a smoke run: real time spent waiting for the other player
    struct NetStats {
        uint64_t bytes_in = 0, bytes_out = 0, poses = 0, blocks = 0;
        int mine = -1;
        std::array<double, 3> mine_start{};
        double mine_moved = 0;
        bool scene = false;
    } net_stats_;                    // what the smoke run checks
    bool guest() const { return net_ && net_->guest(); }
    void start_net(bool host, const std::string& code, bool fresh = true);
    void create_room();
    /// This world has other vehicles than a new game: it was made for a room.
    bool own_vehicles() const { return driven_ && opt_.fleet && *opt_.fleet != machines::one_of_each(); }
    void stop_net(const std::string& why = {});
    void net_frame();
    void draw_net();
    void tell(std::string s);
    bool take_machine(size_t i);     // drive machine i, or another of its type if another player does
    void next_machine();             // V / Tab: the next one free
    void reset_mine();               // R: this player's machine
    void hangar_mine();              // Shift+R: the same, back at the hangar as new
    hud::Info info(size_t i);        // the HUD's figures (a guest's from the host)
    std::array<double, 3> machine_pos(size_t i) const;  // where machine i is (a guest's as the host has it)
    hud::Fonts fonts_;
    std::vector<hud::Gear> gears_;  // each machine's (main.ts gearOf)
    bool help_ = true;
    // Saved games (docs/NATIVE_SAVES.md), single player.
    std::optional<Options> reload_;
    save::Info loaded_;             // --load: what the save says of the camera, the gears and the mission
    double played_s_ = 0;           // time spent in this game, over all its saves
    static std::string slot_file(int i) { return Settings::folder("save" + std::to_string(i + 1) + ".dirtsave"); }
    save::Parts parts() { return {*sim_, driven_.get(), boulders_.get(), forest_.get(), props_.get(), rocks_.get()}; }
    void read_slots();
    save::Result save_game(const std::string& file);
    save::Result load_game_file(const std::string& file);  // checks it, then asks for the reload
    // Phase 6.8b: the settings, the pause menu, the garage and the machines' pictures.
    Settings settings_;
    screens::Menu menu_;
    screens::Garage garage_;
    std::vector<screens::Card> cards_;
    size_t driving_ = 0;            // the machine being driven (Esc in the garage goes back to it)
    gpu::Resource thumbs_;          // the pictures, one under another (312 x 192 each)
    bool shooting_ = false;
    size_t next_shot_ = 0;
    uint32_t shot_wait_ = 0;     // frames drawn before the first picture: the world settles
    bool room_shown_ = false;    // --room: its page has been opened
    bool net_later_ = false;     // --host, --join: once the pictures are taken
    std::vector<double> radii_;     // each machine's size (half its box's diagonal), once measured
    bool loading() const { return shooting_ && driven_ && next_shot_ < cards_.size(); }
    void escape();
    void drive_selected();
    void apply_settings();
    void settings_changed();
    bool is_fullscreen() const;
    void set_fullscreen(bool on);
    static bool fullscreen_key(const SDL_Event& e);  // F11, Alt+Enter
    void draw_screens();
    std::pair<render::Vec3, double> bounds_of(size_t i);
    double radius_of(size_t i);
    // The machines drawn between the physics' steps (not in smoke runs and benchmarks, a step a frame; a guest's are
    // smoothed by the session).
    bool smoothing() const { return !opt_.smoke_frames && !bench_ && !guest(); }
    void smooth_machines(int steps);
    void unsmooth_machines();
    std::vector<machines::Mat4> pose_was_, pose_now_;  // each placement at the last two steps
    int pose_steps_ = 1;
    double smooth_t_ = 1;
    std::vector<float> grains_was_, grains_now_;
    uint64_t grain_step_ = UINT64_MAX;
    // Phase 6.8c: the sound (null without recordings), heard from the camera.
    std::unique_ptr<GameSound> sound_;
    std::string sound_error_;
    render::Vec3 listen_eye_{}, listen_at_{};
    double wall_s_ = 0;             // this frame's real time
    gpu::Resource ui_rb_;           // the smoke run's last frame with the HUD (readback)
    D3D12_PLACED_SUBRESOURCE_FOOTPRINT ui_fp_{};
    render::OrbitCamera cam_;
    double view_time_ = 0;
    gpu::Resource view_grains_buf_;  // upload: the grains' positions, a region per frame in flight
    float* view_grains_map_ = nullptr;
    uint32_t view_count_ = 0;        // grains drawn this frame
    double sim_ms_ = 0;              // smoothed
    std::string versions_;

    // Timing and state.
    double accumulator_ = 0;
    uint64_t frames_ = 0, steps_ = 0;
    uint64_t change_until_ = 0;  // SDL_GetTicks: C was pressed (Input::aux3) till then
    bool handling_ = false;      // --drive with the rock handler: it is down on its load
    double frame_ms_ = 0, cpu_frame_ms_ = 0, world_ms_ = 0;  // smoothed
    double gpu_ms_ = 0;
    double ui_scale_ = 1;  // INTERFACE SIZE in use: the UI laid out in a window this many times smaller, drawn up
    double last_world_ms_ = 0;                               // this frame's
    // The run's measurements (after the warm-up frames; docs/NATIVE_PHASE5.md).
    struct Run {
        core::ProcessSampler proc;
        core::ProcessUsage usage;                 // last sample
        core::Series wall_ms, cpu_ms, world_ms, gpu_ms, gpu_busy;
        std::map<std::string, core::Series> gpu_spans;
        core::Series step_scene, step_grains, step_rapier, step_relax, colliders;  // ms a step / a frame
        sim::World::Stats prev{};                 // totals at the previous frame
        uint64_t vram_peak = 0, shared_peak = 0;
        double next_sample_s = 0;
        uint64_t measured = 0;
        std::optional<double> gpu_busy_now;
    } run_;
    std::unique_ptr<GpuUsage> gpu_usage_;
    std::ofstream trace_;
    bool show_overlay_ = true, quit_ = false;
    std::vector<std::string> failures_;  // smoke checks that failed
    std::vector<std::string> gpu_warnings_;  // what gpu/requirements.hpp says of the adapter (integrated, little memory)
    std::string device_lost_;
    // GRAPHICS (app/quality.hpp): the level in use, AUTO's resolution, and whether the card is integrated.
    const quality::Preset* preset_ = &quality::kHigh;
    std::optional<quality::AutoScale> auto_scale_;
    bool integrated_ = false;
    double wait_ms_ = 0;  // this frame's time waiting on the GPU (frame in flight, present): not the game's own
    void apply_graphics();
    void set_render_scale(double s);                // why the graphics device was lost mid-game, in words (empty: it was not)
    struct Capture {
        bool done = false;
        uint32_t grain_pixels = 0, terrain_pixels = 0, background_pixels = 0, water_pixels = 0, sky_pixels = 0, tree_pixels = 0, rock_pixels = 0, machine_pixels = 0;
    } capture_;
};

}  // namespace app
