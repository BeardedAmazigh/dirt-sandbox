// The game's 3D view (Phase 6.1): the world drawn from the simulation's own GPU buffers, as the browser
// draws it (src/terrain.ts, src/scenery.ts, src/render.ts):
//   - the sky, then the ground's 64-cell chunks at the browser's four levels of detail (chosen round the
//     camera's target, skipped when outside the picture), then the grains, then the water;
//   - heights straight from the ground mirror (WorldGpu); colours from terrain::GroundColours (the browser's
//     colorFor, bit for bit, packed), rebuilt on the CPU over each frame's changed rectangle and uploaded;
//   - into a linear HDR target with reversed depth, then the browser's composite (ACES, grade, vignette,
//     sRGB) into the app's frame texture, which the app blits and draws its overlay over.
// Phase 6.2: the ground's detail shader (groundMaterial) and the sun's shadows (a 2048 x 2048 depth map from
// the sun, as scenery.ts sets it up), the free water's look (waterGpu.ts and watershade.ts).
// Phase 6.3: the trees (trees.ts: placement and the model pack, both bit for bit with the browser; four tiers
// round the view, the nearest casting shadows; crowns between the camera and its target left out) and the
// ink outlines (render.ts: a normal and flag target beside the colour, edges found in the composite).
// Phase 6.4: the boulders and the big rocks (scenery.ts Boulders and Rocks, placed bit for bit; the boulders
// where they were seated, until the physics moves them), the land beyond the map (createFarTerrain) and the
// trees on it.
// Phase 6.6a: the boulders drawn where their bodies are (set_boulders, each frame), dug ones in their earthy
// colours; the rock pack's shapes handed to the boulders' and rocks' bodies (rock_shapes).
// Phase 6.5a: the machines (machines/fleet.hpp: the browser's rigs, bit for bit, at their spawn spots, at
// rest), each shown mesh once per placement with its material; the glass blended after the rest.
#pragma once

#include "app/loading.hpp"
#include "core/jobs.hpp"
#include "gpu/d3d12.hpp"
#include "gpu/pipelines.hpp"
#include "gpu/world_gpu.hpp"
#include "machines/fleet.hpp"
#include "render/model_pack.hpp"
#include "render/view.hpp"
#include "scenery/boulders.hpp"
#include "scenery/waterfall.hpp"
#include "scenery/forest.hpp"
#include "scenery/rocks.hpp"
#include "sim/world.hpp"
#include "terrain/ground_colours.hpp"

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <functional>
#include <span>
#include <unordered_map>
#include <vector>

namespace scenery {
class Forest;
class Props;
class Crops;
class GroundCover;
}

namespace machines {
class Traces;
}

namespace app {

class Renderer {
public:
    using Terrain = sim::World::Terrain;
    static constexpr DXGI_FORMAT kHdr = DXGI_FORMAT_R16G16B16A16_FLOAT, kWhat = DXGI_FORMAT_R8_UINT, kDepth = DXGI_FORMAT_D32_FLOAT;
    static constexpr uint32_t kShadowSize = 2048;  // scenery.ts: shadow.mapSize 2048 (the HIGH and MEDIUM presets)
    static constexpr DXGI_FORMAT kNormal = DXGI_FORMAT_R8G8B8A8_UNORM;  // the outline pass's normal and flag

    /// Colours the whole map, uploads it, places the trees, builds the pipelines and targets. `srv` is the app's
    /// shader-visible heap; `models` the folder holding vegetation.glb and rocks.glb (without them, no trees or
    /// rocks are drawn).
    static gpu::Result<std::unique_ptr<Renderer>> create(gpu::Device& d, gpu::FrameRing& ring, gpu::DescriptorHeap& srv,
                                                         sim::World& world, core::Jobs* jobs, uint32_t w, uint32_t h,
                                                         const std::string& models,
                                                         const std::function<void(LoadStage)>& stage = {},
                                                         const machines::Counts& counts = machines::one_of_each());
    gpu::Result<> resize(uint32_t w, uint32_t h);
    /// The GRAPHICS presets (app/quality.hpp). The scene drawn at `scale` of the window (0.5..1), the composite
    /// filtering it up; the sun's shadow map `size` texels a side. Both remake textures: the GPU must be idle.
    gpu::Result<> set_scale(double scale);
    gpu::Result<> set_shadow_size(uint32_t size);
    double scale() const { return scale_; }
    uint32_t shadow_size() const { return shadow_size_; }
    /// The machines drawn (null without models). Their rigs and placements may change between frames:
    /// call machines_moved() after, and the next record() draws them where they are.
    machines::Fleet* fleet() { return fleet_.get(); }
    /// Placements `from` on were added to the fleet: machines of a type already drawn, whose placement was `like`; they share
    /// its meshes. False: there is no room for more.
    bool machines_added(size_t from, size_t like);
    void machines_moved() { machines_moved_ = gpu::FrameRing::kFrames; }
    /// The rock pack's rocks, for the boulders' and rocks' bodies (empty without the pack).
    std::vector<scenery::RockShape> rock_shapes() const;
    /// The boulders as their bodies hold them now (`poses`: 7 floats each, in `items`' order): the next record()
    /// draws them there (in place of where they were placed).
    void set_boulders(const std::vector<scenery::Boulders::Item>& items, const std::vector<float>& poses);
    /// The bedded rocks but those broken up (`gone`, by their place in place_rocks' order).
    void set_bedded_gone(const std::vector<uint8_t>& gone);
    /// The trees as placed (the forest's bodies are made on them) and the vegetation pack (null without it).
    const std::vector<scenery::Tree>& trees() const { return trees_cpu_; }
    const render::ModelPack* vegetation() const { return veg_pack_ ? &*veg_pack_ : nullptr; }
    /// The forest as it stands: fallen trees left out, their pieces where their bodies are (the stumps where
    /// they were cut), the torn end grain at the breaks and the chips in the air, from the next record().
    void set_forest(scenery::Forest& forest);
    /// The props (Phase 6.6c): their meshes made and uploaded once, after they are built, with the crops.
    gpu::Result<> set_props(gpu::FrameRing& ring, const scenery::Props& props, const scenery::Crops& crops);
    /// The props where their bodies are now: `movers`, `loose` and `debris` hold 7 floats a body (translation,
    /// rotation), in the props' order. The standing breakables where they stand, the broken ones' parts on their
    /// bodies, the fallen spans left out; from the next record().
    void set_prop_poses(const scenery::Props& props, std::span<const float> movers, std::span<const float> loose, std::span<const float> debris);
    /// The crops as they stand (flattened plants left out), from the next record().
    void set_crops(const scenery::Crops& crops);
    /// The ground cover (scenery.ts Grass and Bushes): the tufts and flowers in their window and the bushes, those
    /// trampled left out; the tufts and flowers not at all when `grass` is off (the GRASS & FLOWERS setting).
    /// Its meshes are made with the props' (set_props), from the vegetation pack; from the next record().
    void set_cover(const scenery::GroundCover& cover, bool grass);
    /// The tyre and track prints (Phase 6.7): their tread textures uploaded once; from then on each record()
    /// takes what changed in `traces` since the last (it clears the strips' changed ranges) and draws the strips.
    gpu::Result<> set_traces(gpu::FrameRing& ring, machines::Traces& traces);

    struct View {
        render::Camera camera;
        render::Vec3 lod_centre;              // where levels of detail are measured from (the camera's target)
        double time = 0;                      // seconds, for the clouds
        D3D12_GPU_VIRTUAL_ADDRESS grains = 0; // float4 per grain
        uint32_t n_grains = 0;
        float grain_r = 0.05f;
        bool contours = true;                 // the browser's topographic lines (on by default, C toggles)
        bool shadows = true;                  // the sun's shadows
        double contour_step = 1;              // m between the contour lines (the menu's spacing)
        bool outlines = true;                 // the ink outlines round trees (and later machines and rocks)
        int ao = 0;                           // ambient obscurance: samples a pixel, 0 off (post.hlsl; presets)
        bool glow = false;                    // the glow round what is brighter than white (presets)
        bool smooth = true;                   // edges smoothed (FXAA; presets)
        double tree_shadows = 48;             // trees cast shadows within this distance of lod_centre (m; presets)
        double machine_shadows = 90;          // machines cast shadows within this distance of lod_centre (m; presets)
    };
    /// Records the frame: the colours of `changed` (a vertex rectangle, inclusive) rebuilt and uploaded, the
    /// scene drawn, and the composite written to `out` (left in UNORDERED_ACCESS).
    gpu::Result<> record(ID3D12GraphicsCommandList* cl, uint32_t slot, gpu::GpuTimer& timer, gpu::WorldGpu& world_gpu,
                         const std::optional<std::array<int, 4>>& changed, const View& v, gpu::Resource& out,
                         D3D12_GPU_DESCRIPTOR_HANDLE out_uav);

    struct Stats {
        std::array<uint32_t, 4> chunks{};      // drawn this frame, by level of detail
        uint32_t culled = 0;                   // outside the picture
        uint32_t shadow_chunks = 0;            // drawn into the shadow map this frame
        uint32_t trees = 0, trees_far = 0;     // on the map; beyond it
        std::array<uint32_t, 4> trees_drawn{};  // this frame, by tier
        uint32_t trees_shadow = 0, trees_hidden = 0, tree_draws = 0;  // casting shadows; left out for the view; draw calls
        uint32_t boulders = 0, rocks = 0, cut_rocks = 0;      // loose and fixed
        uint32_t rocks_drawn = 0, rocks_shadow = 0;  // this frame (both kinds)
        uint32_t far_triangles = 0;            // the land beyond the map
        uint32_t machines = 0, machine_meshes = 0, machine_instances = 0;  // on the site; meshes; placed meshes
        uint32_t machine_draws = 0, machine_shadow_draws = 0;  // draw calls this frame
        uint32_t prop_meshes = 0, prop_instances = 0, crops = 0;  // the props' meshes and placements; crop plants
        uint32_t prop_draws = 0;               // draw calls this frame (props and crops, shadows included)
        uint32_t grass = 0, flowers = 0, bushes = 0;  // the ground cover drawn: tufts, flowers, bushes
        uint32_t print_segments = 0;           // tyre and track print segments laid (both kinds, faded ones too)
        std::string models_error;              // why the trees or rocks are missing, if they are
        uint64_t triangles = 0;                // ground, this frame (water draws as many again)
        uint64_t recoloured = 0, uploaded_bytes = 0;  // vertices and bytes, all frames
        double colour_ms = 0;                  // CPU, this frame
        double startup_colour_ms = 0;          // the whole map, at startup
    };
    const Stats& stats() const { return stats_; }
    /// GPU memory it holds: colours, targets, upload buffers.
    uint64_t bytes() const;
    ~Renderer();

private:
    Renderer(sim::World& w, core::Jobs* jobs) : world_(w), jobs_(jobs) {}
    gpu::Result<> create_targets(uint32_t w, uint32_t h);
    gpu::Result<> upload_colours(ID3D12GraphicsCommandList* cl, uint32_t slot, int x0, int z0, int x1, int z1);
    void chunk_bounds(int x0, int z0, int x1, int z1);

    sim::World& world_;
    core::Jobs* jobs_;
    gpu::Device* dev_ = nullptr;
    gpu::DescriptorHeap* srv_ = nullptr;
    std::unique_ptr<terrain::GroundColours<Terrain>> colours_cpu_;
    gpu::Resource colours_;
    std::array<gpu::Resource, gpu::FrameRing::kFrames> up_;
    std::array<void*, gpu::FrameRing::kFrames> up_map_{};
    std::array<uint64_t, gpu::FrameRing::kFrames> up_size_{};
    // Per frame in flight: the frame constants (256 B) then the chunk list, in one persistently mapped buffer.
    gpu::Resource frame_buf_;
    uint8_t* frame_map_ = nullptr;
    std::array<gpu::Resource, 4> index_;
    std::array<uint32_t, 4> index_count_{};
    gpu::Pipeline sky_, ground_, water_, grains_, composite_, ground_shadow_, grains_shadow_, trees_, trees_shadow_, rocks_,
        rocks_shadow_, rocks_fading_, far_, fall_, machines_, machines_double_, glass_, glass_double_, machines_shadow_;
    gpu::Resource hdr_, what_, depth_, shadow_, normals_;
    std::optional<gpu::DescriptorHeap> rtv_, dsv_;
    // The native view's own effects (post.hlsl): the obscurance at half the scene's size, two glow textures at an
    // eighth, the composite's picture before its edges are smoothed; each with a view to read and one to write.
    struct PostTex {
        gpu::Resource tex;
        gpu::DescriptorHeap::Slot srv, uav;
        uint32_t w = 0, h = 0;
    };
    PostTex ao_, glow_a_, glow_b_, ldr_;
    gpu::Pipeline ao_pass_, glow_pass_, fxaa_pass_;
    gpu::DescriptorHeap::Slot hdr_srv_, what_srv_, shadow_srv_, normals_srv_, depth_srv_;
    uint32_t w_ = 0, h_ = 0;          // the scene's targets (the window's size times scale_)
    uint32_t out_w_ = 0, out_h_ = 0;  // the window's: the composite's output
    double scale_ = 1;
    uint32_t shadow_size_ = kShadowSize;
    gpu::Result<> create_shadow_map();
    std::vector<std::array<float, 2>> chunk_y_;  // lowest and highest ground of each chunk
    // Trees: the map's (those beyond the mountains wait for the far terrain), the pack's meshes in one vertex
    // buffer, and the instances (position, yaw, tint, scale) in another.
    std::vector<scenery::Tree> trees_cpu_;
    std::array<render::TreeDims, 3> dims_{};
    struct Mesh {
        uint32_t first = 0, count = 0;
    };
    std::array<std::array<std::array<Mesh, 3>, 3>, 3> meshes_{};  // [species][variant][detailed, far, coarsest]
    gpu::Resource model_vb_, tree_inst_;
    // Rocks: the pack's shapes (in the same vertex buffer), each placed one's bounds and its instance (matrix
    // rows and colour) in a buffer of its own.
    struct RockBound {
        float x, y, z, r;
        uint32_t variant;
        float seen = 1;  // below 1: fading out, drawn blended
        int cut = -1;    // a rock the breaker cut: which of cut_now_ (its own mesh, in cut_vb_), in place of `variant`
    };
    // The rocks the breaker cut, each a mesh of its own: vertices in an upload heap, a stretch per rock (by its id), used
    // again some frames after the rock is gone. Where there is no room left, the rock's whole shape is drawn.
    struct CutMesh { Mesh mesh; uint64_t seen = 0; };
    static constexpr uint32_t kCutVerts = 600000;
    gpu::Resource cut_vb_;
    float* cut_map_ = nullptr;
    std::unordered_map<uint32_t, CutMesh> cut_meshes_;
    struct CutFree { uint32_t first, count; uint64_t from; };  // free from that frame on
    std::vector<CutFree> cut_free_;
    std::vector<Mesh> cut_now_;
    std::vector<std::array<float, 3>> rock_tone_;  // per shape: its stone's colour
    uint64_t rock_frame_ = 0, cut_pass_ = 0;
    const Mesh* cut_mesh(const scenery::Boulders::Item& it);
    std::vector<Mesh> rock_meshes_;
    std::vector<float> rock_reach_;       // per shape: its farthest vertex from its origin
    std::optional<render::ModelPack> rock_pack_;
    // The boulders, the bedded rocks and the forest's pieces, end grain and chips: bounds (for culling) and
    // instances (20 floats each), each set on its own, and all of them as drawn (combine_rocks).
    std::vector<RockBound> rocks_cpu_, boulders_cpu_, bedded_cpu_, forest_cpu_;
    std::vector<float> rock_inst_cpu_, boulders_inst_cpu_, bedded_inst_cpu_, forest_inst_cpu_;
    std::vector<RockBound> bedded_all_;   // every bedded rock as placed (set_bedded_gone)
    std::vector<float> bedded_all_inst_;
    void combine_rocks();
    // After the rock pack's shapes in rock_meshes_: the trees' near models ([species][variant]), the end grain
    // (unit breakFace, 8 seeds) and a chip (Chips' box); UINT32_MAX without them.
    uint32_t tree_mesh_at_ = UINT32_MAX, cap_mesh_at_ = UINT32_MAX, chip_mesh_at_ = UINT32_MAX;
    std::vector<uint8_t> tree_gone_;      // per tree: fallen (its pieces drawn in its place)
    std::optional<render::ModelPack> veg_pack_;
    static constexpr uint32_t kRockMax = 4096;  // instances a frame's region holds
    gpu::Resource rock_inst_;             // upload heap: a region per frame in flight, persistently mapped
    float* rock_map_ = nullptr;
    uint32_t rocks_moved_ = 0;            // regions still to rewrite
    void add_rock(std::vector<RockBound>& bounds, std::vector<float>& inst, uint32_t variant, double size, double x, double y, double z,
                  const scenery::Quat& q, const std::array<float, 3>& colour, float kind = 0, float y0 = -1e30f, float y1 = 1e30f, float seen = 1);
    // Machines: the fleet's rigs, each mesh's vertices (in the models' vertex buffer), and per draw its
    // placements' instances (scene.hlsl machines_vs) in a buffer of their own. Pass: 0 opaque, 1 opaque from
    // both sides, 2 glass, 3 glass from both sides.
    struct MachineDraw {
        Mesh mesh;
        uint32_t first = 0, count = 0, pass = 0;
        bool cast = true;
        int dyn = -1;
        int placed = -1;  // the fleet's placed machine it belongs to (shadow distance)  // a mesh whose vertices move (dyn_), else -1: its vertices are in the models' buffer
    };
    // Meshes whose vertices move (the dozers' and the recovery crane's track belts): their vertices in an upload
    // heap of their own, a region per frame in flight, each region rewritten when the mesh's version changes.
    struct DynMesh {
        const machines::Mesh* mesh = nullptr;
        uint32_t first = 0, count = 0;
        std::array<uint32_t, gpu::FrameRing::kFrames> written{};
    };
    std::vector<DynMesh> dyn_;
    gpu::Resource dyn_vb_;
    float* dyn_map_ = nullptr;
    uint32_t dyn_verts_ = 0, dyn_room_ = 0;  // used, and the size of a region
    void write_dyn(uint32_t slot, DynMesh& d);
    std::unique_ptr<machines::Fleet> fleet_;
    std::vector<MachineDraw> machine_draws_;
    gpu::Resource machine_inst_;          // upload heap: a region per frame in flight, persistently mapped
    float* machine_map_ = nullptr;
    uint32_t machines_moved_ = 0;         // regions still to rewrite
    static constexpr size_t kMachineFloats = 32;
    uint64_t machine_region(uint32_t slot) const { return uint64_t(slot) * machine_room_ * kMachineFloats * 4; }
    uint32_t machine_room_ = 0;           // instances a region holds: more than there are, for the multiplayer's further machines
    // Props and crops: their meshes in a vertex buffer of their own, drawn as the machines are (machines_vs), their
    // placements in two instance sets (the props move every step something does; the crops when one is flattened).
    struct InstanceSet {
        std::vector<MachineDraw> draws;
        std::vector<float> cpu;           // kMachineFloats an instance, as drawn
        gpu::Resource buf;                // upload heap: a region per frame in flight, persistently mapped
        float* map = nullptr;
        uint32_t count = 0, moved = 0;
        uint64_t region(uint32_t slot) const { return uint64_t(slot) * count * kMachineFloats * 4; }
    };
    InstanceSet props_set_, crops_set_, cover_set_;  // cover: the grass, flowers and bushes (draws in that order)
    gpu::Resource props_vb_;
    /// What each prop placement shows: a mover, a loose body, a breakable's part, the fixed buildings, a span.
    struct PropSource {
        enum Kind : uint8_t { Mover, Loose, Part, Fixed, Span } kind;
        uint32_t index = 0, part = 0;
        machines::Rgb tint{1, 1, 1};
        float roughness = 0.8f;
    };
    std::vector<PropSource> prop_sources_;  // in instance order
    std::vector<uint32_t> crop_first_;      // the crops' first instance per mesh (corn, wheat)
    // The tyre and track prints: each kind's ring of segments as model vertices (position; u, v, birth time) in an
    // upload heap, a region per frame in flight, rewritten where the strips changed; the tread textures' texels.
    machines::Traces* traces_ = nullptr;
    gpu::Resource prints_vb_, tread_texels_;
    float* prints_map_ = nullptr;
    std::array<std::array<int, 4>, gpu::FrameRing::kFrames> prints_dirty_{};  // per region: lo, hi per kind
    gpu::Pipeline prints_;
    // The land beyond the map: vertices (position, colour, normal, rockiness) and 32-bit indices.
    gpu::Resource far_vb_, far_ib_;
    uint32_t far_indices_ = 0;
    gpu::Resource fall_vb_;       // the waterfall (scenery/waterfall.hpp)
    uint32_t fall_vertices_ = 0;
    Stats stats_;
};

}  // namespace app
