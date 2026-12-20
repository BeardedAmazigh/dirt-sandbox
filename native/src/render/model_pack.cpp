#define CGLTF_IMPLEMENTATION
#include "render/model_pack.hpp"

#include <cgltf.h>

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace render {

void face_normals(const std::vector<float>& p, std::vector<float>& n) {
    n.assign(p.size(), 0.f);
    // computeVertexNormals: per triangle cb = C - B, ab = A - B, cb x ab (doubles from the float
    // positions), stored as floats on all three vertices.
    for (size_t i = 0; i + 9 <= p.size(); i += 9) {
        const double ax = p[i], ay = p[i + 1], az = p[i + 2];
        const double bx = p[i + 3], by = p[i + 4], bz = p[i + 5];
        const double cx = p[i + 6], cy = p[i + 7], cz = p[i + 8];
        const double ux = cx - bx, uy = cy - by, uz = cz - bz;  // cb
        const double vx = ax - bx, vy = ay - by, vz = az - bz;  // ab
        const float x = float(uy * vz - uz * vy), y = float(uz * vx - ux * vz), z = float(ux * vy - uy * vx);
        for (int k = 0; k < 3; ++k) {
            n[i + 3 * k] = x;
            n[i + 3 * k + 1] = y;
            n[i + 3 * k + 2] = z;
        }
    }
    // normalizeNormals: Vector3.normalize = multiplyScalar(1 / (length || 1)).
    for (size_t i = 0; i + 3 <= n.size(); i += 3) {
        const double x = n[i], y = n[i + 1], z = n[i + 2];
        double len = std::sqrt(x * x + y * y + z * z);
        if (len == 0) len = 1;
        const double s = 1 / len;
        n[i] = float(x * s);
        n[i + 1] = float(y * s);
        n[i + 2] = float(z * s);
    }
}

namespace {
// The tree sizes in asset.extras: {"dims": {"pine": {"trunkR": 0.37, ...}, ...}}. A small reader for that
// shape only; numbers through strtod, as JSON.parse reads them (the nearest double).
std::map<std::string, TreeDims> parse_dims(const std::string& js) {
    std::map<std::string, TreeDims> out;
    const size_t d = js.find("\"dims\"");
    if (d == std::string::npos) return out;
    for (const char* sp : {"pine", "broad", "birch"}) {
        const size_t at = js.find(std::string("\"") + sp + "\"", d);
        if (at == std::string::npos) continue;
        const size_t end = js.find('}', at);
        auto num = [&](const char* key) {
            const size_t k = js.find(std::string("\"") + key + "\"", at);
            if (k == std::string::npos || k > end) return std::nan("");
            const size_t colon = js.find(':', k);
            return std::strtod(js.c_str() + colon + 1, nullptr);
        };
        out[sp] = TreeDims{num("trunkR"), num("trunkH"), num("crownY"), num("crownR"), num("crownH"), num("top")};
    }
    return out;
}

bool identity(const cgltf_float m[16]) {
    for (int i = 0; i < 16; ++i)
        if (m[i] != ((i % 5 == 0) ? 1.f : 0.f)) return false;
    return true;
}
}  // namespace

std::optional<ModelPack> load_model_pack(const std::string& path, std::string* error) {
    auto fail = [&](const std::string& why) -> std::optional<ModelPack> {
        if (error) *error = path + ": " + why;
        return std::nullopt;
    };
    cgltf_options opt{};
    cgltf_data* data = nullptr;
    if (cgltf_parse_file(&opt, path.c_str(), &data) != cgltf_result_success) return fail("not a glTF file");
    struct Free {
        cgltf_data* d;
        ~Free() { cgltf_free(d); }
    } guard{data};
    if (cgltf_load_buffers(&opt, data, path.c_str()) != cgltf_result_success) return fail("buffers missing");
    ModelPack pack;
    if (data->asset.extras.data) pack.dims = parse_dims(data->asset.extras.data);
    else if (data->asset.extras.start_offset < data->asset.extras.end_offset && data->json)
        pack.dims = parse_dims(std::string(data->json + data->asset.extras.start_offset, data->json + data->asset.extras.end_offset));
    // three.js traverses the scene depth first, in node order.
    std::vector<const cgltf_node*> stack;
    const cgltf_scene* scene = data->scene ? data->scene : (data->scenes_count ? &data->scenes[0] : nullptr);
    if (!scene) return fail("no scene");
    for (size_t i = scene->nodes_count; i-- > 0;) stack.push_back(scene->nodes[i]);
    while (!stack.empty()) {
        const cgltf_node* node = stack.back();
        stack.pop_back();
        for (size_t i = node->children_count; i-- > 0;) stack.push_back(node->children[i]);
        if (!node->mesh) continue;
        cgltf_float world[16];
        cgltf_node_transform_world(node, world);
        if (!identity(world)) return fail("node transforms are not supported in packs");  // these packs have none
        for (size_t pi = 0; pi < node->mesh->primitives_count; ++pi) {
            const cgltf_primitive& prim = node->mesh->primitives[pi];
            if (prim.type != cgltf_primitive_type_triangles) return fail("not triangles");
            const cgltf_accessor *pos = nullptr, *col = nullptr;
            for (size_t a = 0; a < prim.attributes_count; ++a) {
                if (prim.attributes[a].type == cgltf_attribute_type_position) pos = prim.attributes[a].data;
                if (prim.attributes[a].type == cgltf_attribute_type_color && prim.attributes[a].index == 0) col = prim.attributes[a].data;
            }
            if (!pos || !col) return fail("a mesh without positions or colours");
            const size_t nc = cgltf_num_components(col->type);
            std::vector<float> P(pos->count * 3), C(col->count * nc);
            cgltf_accessor_unpack_floats(pos, P.data(), P.size());
            cgltf_accessor_unpack_floats(col, C.data(), C.size());
            PackGeometry g;
            auto put = [&](size_t v) {
                for (int k = 0; k < 3; ++k) g.position.push_back(P[v * 3 + k]);
                for (int k = 0; k < 3; ++k) g.colour.push_back(C[v * nc + k]);
            };
            if (prim.indices)
                for (size_t i = 0; i < prim.indices->count; ++i) put(cgltf_accessor_read_index(prim.indices, i));
            else
                for (size_t v = 0; v < pos->count; ++v) put(v);
            face_normals(g.position, g.normal);
            const std::string name = node->mesh->name ? node->mesh->name : node->name ? node->name : "";
            // The browser names a mesh by the mesh object's name, which three.js takes from the node.
            const std::string key = node->name ? node->name : name;
            pack.order.push_back(key);
            pack.geo[key] = std::move(g);
        }
    }
    return pack;
}

std::string load_asset_extras(const std::string& path) {
    cgltf_options opt{};
    cgltf_data* data = nullptr;
    if (cgltf_parse_file(&opt, path.c_str(), &data) != cgltf_result_success) return {};
    std::string out = data->asset.extras.data ? data->asset.extras.data : "";
    cgltf_free(data);
    return out;
}

std::optional<std::vector<RawPart>> load_parts(const std::string& path, std::string* error) {
    auto fail = [&](const std::string& why) -> std::optional<std::vector<RawPart>> {
        if (error) *error = path + ": " + why;
        return std::nullopt;
    };
    cgltf_options opt{};
    cgltf_data* data = nullptr;
    if (cgltf_parse_file(&opt, path.c_str(), &data) != cgltf_result_success) return fail("not a glTF file");
    struct Free {
        cgltf_data* d;
        ~Free() { cgltf_free(d); }
    } guard{data};
    if (cgltf_load_buffers(&opt, data, path.c_str()) != cgltf_result_success) return fail("buffers missing");
    std::vector<RawPart> out;
    std::vector<const cgltf_node*> stack;
    const cgltf_scene* scene = data->scene ? data->scene : (data->scenes_count ? &data->scenes[0] : nullptr);
    if (!scene) return fail("no scene");
    for (size_t i = scene->nodes_count; i-- > 0;) stack.push_back(scene->nodes[i]);
    while (!stack.empty()) {
        const cgltf_node* node = stack.back();
        stack.pop_back();
        for (size_t i = node->children_count; i-- > 0;) stack.push_back(node->children[i]);
        if (!node->mesh) continue;
        cgltf_float world[16];
        cgltf_node_transform_world(node, world);
        for (size_t pi = 0; pi < node->mesh->primitives_count; ++pi) {
            const cgltf_primitive& prim = node->mesh->primitives[pi];
            if (prim.type != cgltf_primitive_type_triangles) return fail("not triangles");
            const cgltf_accessor *pos = nullptr, *col = nullptr;
            for (size_t a = 0; a < prim.attributes_count; ++a) {
                if (prim.attributes[a].type == cgltf_attribute_type_position) pos = prim.attributes[a].data;
                if (prim.attributes[a].type == cgltf_attribute_type_color && prim.attributes[a].index == 0) col = prim.attributes[a].data;
            }
            if (!pos) return fail("a mesh without positions");
            const size_t nc = col ? cgltf_num_components(col->type) : 0;
            std::vector<float> P(pos->count * 3), C(col ? col->count * nc : 0);
            cgltf_accessor_unpack_floats(pos, P.data(), P.size());
            if (col) cgltf_accessor_unpack_floats(col, C.data(), C.size());
            RawPart part;
            auto put = [&](size_t v) {
                for (int k = 0; k < 3; ++k) part.position.push_back(P[v * 3 + k]);
                if (col)
                    for (int k = 0; k < 3; ++k) part.colour.push_back(C[v * nc + k]);
            };
            part.vertex_position = P;
            if (col)
                for (size_t v = 0; v < col->count; ++v)
                    for (size_t k = 0; k < 3; ++k) part.vertex_colour.push_back(C[v * nc + k]);
            if (prim.indices)
                for (size_t i = 0; i < prim.indices->count; ++i) {
                    part.index.push_back(uint32_t(cgltf_accessor_read_index(prim.indices, i)));
                    put(part.index.back());
                }
            else
                for (size_t v = 0; v < pos->count; ++v) put(v);
            // A node with one primitive is the mesh itself (named after the node); with several, a group of
            // unnamed meshes, which the loaders name after the group: the node's name either way.
            part.name = node->name ? node->name : (node->mesh->name ? node->mesh->name : "");
            for (int k = 0; k < 16; ++k) part.world[size_t(k)] = world[k];
            if (prim.material) {
                if (prim.material->name) part.material = prim.material->name;
                if (prim.material->has_pbr_metallic_roughness)
                    for (int k = 0; k < 4; ++k) part.base_colour[size_t(k)] = prim.material->pbr_metallic_roughness.base_color_factor[k];
            }
            out.push_back(std::move(part));
        }
    }
    return out;
}

}  // namespace render
