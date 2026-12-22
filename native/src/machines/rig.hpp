// A machine's model as the browser's rig loaders build it (src/*Model.ts): a three.js scene graph of
// groups and meshes. Each node has a position, a rotation (quaternion, or Euler angles set through
// set_rotation_*) and a scale; its world matrix is its parent's times its own, as Object3D.updateMatrixWorld
// computes them. Meshes carry a part's geometry and material; an instanced mesh carries instance matrices.
#pragma once

#include "machines/geometry.hpp"

#include <array>
#include <string>
#include <vector>

namespace machines {

/// The materials the rigs use (MeshStandardMaterial).
struct Material {
    Rgb colour{1, 1, 1};
    double roughness = 1, metalness = 0, opacity = 1;
    bool transparent = false, vertex_colours = true, flat = true;
    bool double_sided = false, dark_back = false;  // drawn from both sides; back faces at 45 % (the cars' shells)
    bool operator==(const Material&) const = default;
};
/// paint.ts paintMaterial: the fleet's finish.
inline Material paint_material() { return {{1, 1, 1}, 0.72, 0.08, 1, false, true, true, false, false}; }
/// The machines' glass: MeshStandardMaterial({ color: '#2a3c4e', roughness: 0.15, metalness: 0.3, transparent, opacity }).
inline Material glass_material(double opacity) { return {hex_colour(0x2a3c4e), 0.15, 0.3, opacity, true, false, false, false, false}; }

struct Node {
    Vec3 position;
    Quat quaternion;
    Vec3 scale{1, 1, 1};
    Vec3 euler;  // rotation (XYZ), kept in step with the quaternion by set_rotation
    int parent = -1;
    std::vector<int> children;
    int mesh = -1;  // index into Rig::meshes
    bool visible = true;  // Object3D.visible: hidden with everything under it
    Mat4 matrix, world;
};

struct Mesh {
    Geo geo;
    Material material;
    bool cast_shadow = true, receive_shadow = true;
    std::vector<std::array<float, 16>> instances;  // an InstancedMesh's matrices (empty: a plain mesh)
    int node = -1;
    bool dynamic = false;   // its vertices move (a track belt): the renderer re-uploads them when `version` changes
    uint32_t version = 0;
};

struct Rig {
    std::vector<Node> nodes{Node{}};  // node 0: the model's root group
    std::vector<Mesh> meshes;

    /// A new group under `parent`.
    int group(int parent = 0) {
        nodes.push_back(Node{});
        const int i = int(nodes.size()) - 1;
        nodes[size_t(i)].parent = parent;
        nodes[size_t(parent)].children.push_back(i);
        return i;
    }
    /// A new mesh node under `parent`.
    int mesh(int parent, Geo geo, const Material& m, bool cast = true, bool receive = true) {
        const int n = group(parent);
        meshes.push_back(Mesh{std::move(geo), m, cast, receive, {}, n});
        nodes[size_t(n)].mesh = int(meshes.size()) - 1;
        return n;
    }
    Node& at(int i) { return nodes[size_t(i)]; }
    /// Object3D.rotation.x / .y / .z = a: the Euler angle set, the quaternion from the Euler angles.
    void set_rotation(int i, double x, double y, double z) {
        Node& n = at(i);
        n.euler.set(x, y, z);
        n.quaternion.set_from_euler(x, y, z);
    }
    void set_rotation_x(int i, double a) { set_rotation(i, a, at(i).euler.y, at(i).euler.z); }
    void set_rotation_y(int i, double a) { set_rotation(i, at(i).euler.x, a, at(i).euler.z); }
    void set_rotation_z(int i, double a) { set_rotation(i, at(i).euler.x, at(i).euler.y, a); }
    void update_matrix(int i) {
        Node& n = at(i);
        n.matrix.compose(n.position, n.quaternion, n.scale);
    }
    /// updateMatrixWorld from the root: every node's matrix, then its world matrix.
    void update_world(const Mat4* root_parent = nullptr) { update_world_from(0, root_parent); }
    void update_world_from(int i, const Mat4* parent_world) {
        Node& n = at(i);
        update_matrix(i);
        if (parent_world) n.world.multiply_matrices(*parent_world, n.matrix);
        else n.world = n.matrix;
        const Mat4 w = n.world;
        for (int c : n.children) update_world_from(c, &w);
    }
    /// Whether a node is drawn: it and every node above it visible.
    bool shown(int i) const {
        for (; i >= 0; i = nodes[size_t(i)].parent)
            if (!nodes[size_t(i)].visible) return false;
        return true;
    }
    /// The meshes in the order Object3D.traverse visits them (depth first, children in order).
    std::vector<int> traverse_meshes() const {
        std::vector<int> out;
        std::vector<int> stack{0};
        while (!stack.empty()) {
            const int i = stack.back();
            stack.pop_back();
            const Node& n = nodes[size_t(i)];
            if (n.mesh >= 0) out.push_back(n.mesh);
            for (size_t c = n.children.size(); c-- > 0;) stack.push_back(n.children[c]);
        }
        return out;
    }
};

}  // namespace machines
