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

/// three.js BufferGeometry.computeVertexNormals on unshared triangles, then normalizeNormals.
void face_normals(const std::vector<float>& position, std::vector<float>& normal);

}  // namespace render
