// The cranes' ropes (crane.ts and recovery.ts): thin world-space cylinders, CylinderGeometry(r, r, 1, 5) standing
// on their base (translated up 0.5), MeshStandardMaterial({ color: '#2b2a28', roughness: 0.7, metalness: 0.4 }),
// casting shadows. Each frame setRope stands one on its start point, turns it to the end point and stretches it to
// the length between them.
#pragma once

#include "machines/rig.hpp"

#include <algorithm>
#include <cmath>

namespace machines {

/// `n` ropes of radius `r`, each a mesh node under the root (the root stays at the world's origin).
inline Rig rope_rig(int n, double r) {
    Rig rig;
    Geo g = cylinder_geometry(r, r, 1, 5);
    g.translate(0, 0.5, 0);
    const Material m{hex_colour(0x2b2a28), 0.7, 0.4, 1, false, false, false, false, false};
    for (int i = 0; i < n; ++i) rig.mesh(0, g, m, true, false);
    return rig;
}

/// setRope: rope `k` (its node is k + 1) from `a` to `b`, world.
inline void set_rope(Rig& rig, int k, const Vec3& a, const Vec3& b) {
    Node& n = rig.at(k + 1);
    Vec3 d = b;
    d.sub(a);
    const double len = d.length();
    n.position = a;
    n.quaternion.set_from_unit_vectors(Vec3{0, 1, 0}, len > 1e-6 ? d.divide_scalar(len) : Vec3{0, 1, 0});
    n.scale = Vec3{1, std::max(1e-3, len), 1};
}

}  // namespace machines
