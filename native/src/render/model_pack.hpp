// A pack of flat-coloured models (public/models/vegetation.glb, rocks.glb), as the browser's
// loadModelPack (src/vegetation.ts) leaves it: per node, its triangles unshared (three.js toNonIndexed),
// positions and vertex colours, and the face normals three.js's computeVertexNormals gives such
// geometry, bit for bit; plus the pack's measured tree sizes (asset.extras.dims). Read with cgltf.
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace render {

struct PackGeometry {
    std::vector<float> position, colour, normal;  // 3 floats per vertex, three vertices a triangle
    uint32_t vertices() const { return uint32_t(position.size() / 3); }
};

struct TreeDims {
    double trunkR, trunkH, crownY, crownR, crownH, top;
};

struct ModelPack {
    std::map<std::string, PackGeometry> geo;
    std::vector<std::string> order;  // node names in the file's order (the scene's traversal)
    std::map<std::string, TreeDims> dims;
};

/// Loads a pack; the error says why it could not.
std::optional<ModelPack> load_model_pack(const std::string& path, std::string* error = nullptr);

/// A mesh of a machine model file as GLTFLoader gives it, before the rig loader works on it: its name (the
/// node's, as three.js names it), its triangles unshared (positions, and colours when the file has them:
/// the first three components), its node's world matrix (column-major) and its material.
struct RawPart {
    std::string name;
    std::vector<float> position, colour, normal;  // normal: the file's (empty when it has none)
    // As the file has them: the vertices (position, first 3 colour components) and the triangles' indices
    // (empty when the primitive is not indexed).
    std::vector<float> vertex_position, vertex_colour;
    std::vector<uint32_t> index;
    std::array<double, 16> world{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::string material;
    std::array<double, 4> base_colour{1, 1, 1, 1};  // the material's base colour factor (linear; read as doubles from the JSON)
};
/// Every mesh of a model file, in the order three.js traverses the scene.
std::optional<std::vector<RawPart>> load_parts(const std::string& path, std::string* error = nullptr);
/// The file's JSON chunk ("" when it cannot be read).
std::string load_json(const std::string& path);
/// The file's asset.extras, as JSON text ("" when it has none or cannot be read).
std::string load_asset_extras(const std::string& path);

/// three.js BufferGeometry.computeVertexNormals on unshared triangles, then normalizeNormals.
void face_normals(const std::vector<float>& position, std::vector<float>& normal);

}  // namespace render
