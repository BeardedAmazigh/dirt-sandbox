"""HeavyBulldozer for Dirt Sandbox: a 72-tonne-class crawler dozer with a U-blade and a three-shank ripper, built from scratch.

    blender --background --python HeavyBulldozer.py
or, with the bpy module:  python HeavyBulldozer.py [out dir]

writes, beside this file (or in the out dir): HeavyBulldozer.blend, .glb, .json and textures/. Every moving part is an
object whose origin is its pivot. Then it reads the .glb back and compares it with the .blend; any failed check stops it.

Everything is written in the machine's own axes, metres: f forward (towards the blade), l to the driver's left, u up. In
Blender that is (l, -f, u), which the glTF exporter turns into the game's axes: +x left, +y up, +z forward.
"""
import bisect
import json
import math
import os
import re
import struct
import sys

import bpy  # before bmesh: it brings it, when run as a module
import bmesh
import numpy as np
from mathutils import Euler, Matrix, Quaternion, Vector
from mathutils.bvhtree import BVHTree

NAME = "HeavyBulldozer"
ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [a for a in sys.argv[1:] if not a.startswith("-") and not a.endswith(".py")]
OUT = os.path.abspath(ARGS[0]) if ARGS else os.path.dirname(os.path.abspath(__file__))
TEXTURES = os.path.join(OUT, "textures")


def P(f, l, u):
    return Vector((l, -f, u))


# ------------------------------------------------------------------ textures (tileable, made here: nothing to license)
def _noise(n, lo, hi, seed):
    """Tileable noise with features between n/hi and n/lo pixels, 0..1."""
    rng = np.random.default_rng(seed)
    k = np.fft.fftfreq(n) * n
    r = np.hypot(*np.meshgrid(k, k))
    band = np.exp(-((r / hi) ** 2)) * (1 - np.exp(-((r / lo) ** 2))) / np.maximum(r, 1) ** 0.6
    x = np.fft.ifft2(np.fft.fft2(rng.standard_normal((n, n))) * band).real
    x = (x - x.mean()) / x.std()
    return np.clip(x * 0.2 + 0.5, 0, 1)


def _image(name, rgb, data=False):
    n = rgb.shape[0]
    im = bpy.data.images.new(name, n, n, alpha=False, is_data=data)
    px = np.ones((n, n, 4), np.float32)
    px[..., :3] = np.clip(rgb, 0, 1)
    im.pixels.foreach_set(px.ravel())
    path = os.path.join(TEXTURES, name + ".jpg")
    im.filepath_raw, im.file_format = path, "JPEG"
    im.save(quality=93)
    bpy.data.images.remove(im)
    im = bpy.data.images.load(path)  # the .blend carries the file's own bytes
    im.name = name
    im.colorspace_settings.name = "Non-Color" if data else "sRGB"
    im.pack()
    im.filepath = "//textures/" + name + ".jpg"
    return im


def _normal(h, strength):
    dx = (np.roll(h, -1, 1) - np.roll(h, 1, 1)) * strength
    dy = (np.roll(h, -1, 0) - np.roll(h, 1, 0)) * strength
    v = np.dstack([-dx, -dy, np.ones_like(h)])
    return v / np.linalg.norm(v, axis=2, keepdims=True) * 0.5 + 0.5


def _grey(x):
    return np.repeat(x[..., None], 3, 2)


def _smooth(x, a, b):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def _scratches(n, count, seed):
    """Fine tileable scratches, 0..1."""
    rng = np.random.default_rng(seed)
    a = np.zeros((n, n))
    for _ in range(count):
        x, y, w = rng.random() * n, rng.random() * n, rng.normal(0.35, 0.5)
        k = int(rng.uniform(0.02, 0.11) * n)
        t = np.arange(k)
        fade = np.sin(np.pi * (t + 0.5) / k) * rng.uniform(0.3, 1)
        i, j = (y + t * math.sin(w)).astype(int) % n, (x + t * math.cos(w)).astype(int) % n
        a[i, j] = np.maximum(a[i, j], fade)
    return a


class Materials:
    """The machine's materials, by name; index = slot order."""

    def __init__(self, n=1024):
        self.list = []
        big, mid, fine = _noise(n, 1, 6, 1), _noise(n, 6, 40, 2), _noise(n, 40, 200, 3)
        dirt = _smooth(big * 0.55 + mid * 0.45, 0.48, 0.80)
        lines = _scratches(n, 170, 7)
        chips = _smooth(mid * 0.7 + fine * 0.3, 0.90, 0.93)

        def coat(name, col, dirt_col, chip_col, rough, amount, metal=0.0, bump=2.0, worn=0.5):
            c = np.array(col)[None, None] * (0.94 + 0.12 * _grey(big))
            c = c + (np.array(dirt_col) - c) * _grey(dirt) * amount
            c = c + (np.array(chip_col) - c) * _grey(np.maximum(chips * 0.8, lines * worn))
            orm = np.dstack([np.ones_like(big), np.clip(rough + dirt * 0.25 + (fine - 0.5) * 0.12, 0.05, 1), np.clip(metal + chips * 0.6, 0, 1)])
            self._pbr(name, _image(name + "_color", c), _image(name + "_orm", orm, True), _image(name + "_normal", _normal(fine * 0.25 + mid * 0.3 - chips * 0.2, bump), True))

        # sRGB values
        coat("paint_yellow", (0.96, 0.655, 0.03), (0.70, 0.47, 0.13), (0.42, 0.35, 0.25), 0.34, 0.24, bump=0.12, worn=0.45)
        coat("paint_black", (0.150, 0.152, 0.158), (0.30, 0.255, 0.205), (0.42, 0.41, 0.40), 0.52, 0.20, bump=0.3, worn=0.4)
        coat("undercarriage", (0.155, 0.157, 0.163), (0.36, 0.295, 0.22), (0.40, 0.38, 0.36), 0.60, 0.42, metal=0.25, bump=0.5, worn=0.3)
        coat("steel_worn", (0.46, 0.43, 0.39), (0.36, 0.265, 0.17), (0.68, 0.66, 0.63), 0.42, 0.55, metal=0.80, bump=0.9)
        coat("track_steel", (0.215, 0.195, 0.175), (0.42, 0.325, 0.23), (0.56, 0.53, 0.49), 0.55, 0.55, metal=0.45, bump=0.9)
        # Grilles: hexagonal perforations, as colour and relief (no geometry, no alpha).
        n = 1024
        y, x = np.mgrid[0:n, 0:n] / n
        rows, cols = 64, 37  # a metre; tileable
        best = np.full((n, n), 9.0)
        for ox, oy in ((0, 0), (0.5, 0.5)):
            dx = ((x * cols + ox) % 1 - 0.5) / cols
            dy = ((y * rows / 2 + oy) % 1 - 0.5) / (rows / 2)
            best = np.minimum(best, np.hypot(dx, dy))
        hole = 1 - _smooth(best, 0.0085, 0.0105)
        for name, col in (("grille_yellow", (0.88, 0.60, 0.04)), ("grille_black", (0.17, 0.17, 0.175))):
            c = np.array(col)[None, None] * (1 - _grey(hole) * 0.93)
            orm = np.dstack([1 - hole * 0.8, 0.45 + hole * 0.5, np.zeros_like(hole)])
            self._pbr(name, _image(name + "_color", c), _image(name + "_orm", orm, True), _image(name + "_normal", _normal(-hole, 1.5), True))
        coat("paint_yellow_worn", (0.90, 0.60, 0.035), (0.50, 0.36, 0.17), (0.40, 0.36, 0.31), 0.42, 0.52, bump=0.35, worn=0.8)
        coat("blade_steel", (0.47, 0.42, 0.355), (0.45, 0.32, 0.19), (0.66, 0.63, 0.58), 0.40, 0.60, metal=0.45, bump=0.5, worn=0.9)
        self._plain("rubber", (0.018, 0.018, 0.019), 0.0, 0.72)
        self._plain("chrome", (0.72, 0.73, 0.74), 1.0, 0.14)
        self._plain("aluminium", (0.50, 0.51, 0.52), 0.9, 0.38)
        self._plain("interior", (0.035, 0.036, 0.040), 0.0, 0.8)
        self._plain("glass", (0.012, 0.016, 0.018), 0.0, 0.05, alpha=0.72)
        self._plain("lamp_clear", (0.85, 0.86, 0.84), 0.1, 0.12, emit=0.25)
        self._plain("lamp_red", (0.50, 0.010, 0.008), 0.0, 0.18, emit=0.15)
        self._plain("lamp_amber", (0.85, 0.22, 0.01), 0.0, 0.18, emit=0.25)
        self.index = {m.name: i for i, m in enumerate(self.list)}

    def _base(self, name):
        m = bpy.data.materials.new(name)
        m.use_nodes = True
        m.use_backface_culling = True
        self.list.append(m)
        return m, m.node_tree, m.node_tree.nodes["Principled BSDF"]

    def _pbr(self, name, col, orm, nrm):
        m, t, b = self._base(name)
        def tex(im, y):
            x = t.nodes.new("ShaderNodeTexImage")
            x.image, x.location = im, (-700, y)
            return x
        t.links.new(tex(col, 300).outputs["Color"], b.inputs["Base Color"])
        s = t.nodes.new("ShaderNodeSeparateColor")
        s.location = (-350, 0)
        t.links.new(tex(orm, 0).outputs["Color"], s.inputs["Color"])
        t.links.new(s.outputs["Green"], b.inputs["Roughness"])
        t.links.new(s.outputs["Blue"], b.inputs["Metallic"])
        nm = t.nodes.new("ShaderNodeNormalMap")
        nm.location = (-350, -300)
        t.links.new(tex(nrm, -300).outputs["Color"], nm.inputs["Color"])
        t.links.new(nm.outputs["Normal"], b.inputs["Normal"])

    def _plain(self, name, col, metal, rough, alpha=1.0, emit=0.0):
        m, t, b = self._base(name)
        b.inputs["Base Color"].default_value = (*col, 1)
        b.inputs["Metallic"].default_value = metal
        b.inputs["Roughness"].default_value = rough
        m.diffuse_color = (*col, 1)
        if alpha < 1:
            b.inputs["Alpha"].default_value = alpha
            m.surface_render_method = "BLENDED"
        if emit:
            b.inputs["Emission Color"].default_value = (*col, 1)
            b.inputs["Emission Strength"].default_value = emit


# ------------------------------------------------------------------ geometry
class Part:
    """One mesh being built, in the machine's axes; `object()` gives it its pivot."""

    def __init__(self, mats):
        self.bm = bmesh.new()
        self.mats = mats

    def _add(self, tmp, mat, bevel=0.0, seg=1, angle=30):
        if bevel > 0:
            edges = [e for e in tmp.edges if len(e.link_faces) == 2 and e.calc_face_angle(0) > math.radians(angle)]
            bmesh.ops.bevel(tmp, geom=edges, offset=bevel, segments=seg, profile=0.5, affect="EDGES", clamp_overlap=True)
        bmesh.ops.recalc_face_normals(tmp, faces=tmp.faces)
        i = self.mats.index[mat]
        for f in tmp.faces:
            f.material_index = i
        me = bpy.data.meshes.new("tmp")
        tmp.to_mesh(me)
        tmp.free()
        self.bm.from_mesh(me)
        bpy.data.meshes.remove(me)

    def box(self, f, l, u, mat, bevel=0.012, seg=1):
        """Axis-aligned: each of f, l, u is a (from, to) pair."""
        self.prism([(f[0], u[0]), (f[1], u[0]), (f[1], u[1]), (f[0], u[1])], l, mat, bevel, seg)

    def prism(self, prof, l, mat, bevel=0.012, seg=1):
        """A side profile [(f, u)...] extruded across, l = (from, to)."""
        t = bmesh.new()
        a = [t.verts.new(P(f, l[0], u)) for f, u in prof]
        b = [t.verts.new(P(f, l[1], u)) for f, u in prof]
        self._hull(t, a, b, mat, bevel, seg)

    def prism_f(self, prof, f, mat, bevel=0.012, seg=1):
        """A front profile [(l, u)...] extruded along, f = (from, to)."""
        t = bmesh.new()
        a = [t.verts.new(P(f[0], l, u)) for l, u in prof]
        b = [t.verts.new(P(f[1], l, u)) for l, u in prof]
        self._hull(t, a, b, mat, bevel, seg)

    def prism_u(self, prof, u, mat, bevel=0.012, seg=1):
        """A plan [(f, l)...] extruded up, u = (from, to)."""
        t = bmesh.new()
        a = [t.verts.new(P(f, l, u[0])) for f, l in prof]
        b = [t.verts.new(P(f, l, u[1])) for f, l in prof]
        self._hull(t, a, b, mat, bevel, seg)

    def loft(self, a, b, mat, bevel=0.0, seg=1):
        """Between two closed outlines of (f, l, u) points."""
        t = bmesh.new()
        self._hull(t, [t.verts.new(P(*p)) for p in a], [t.verts.new(P(*p)) for p in b], mat, bevel, seg)

    def _hull(self, t, a, b, mat, bevel, seg):
        n = len(a)
        t.faces.new(a)
        t.faces.new(list(reversed(b)))
        for i in range(n):
            j = (i + 1) % n
            t.faces.new((a[j], a[i], b[i], b[j]))
        self._add(t, mat, bevel, seg)

    def cyl(self, a, b, r, mat, seg=16, r2=None, bevel=0.0):
        """From a to b (f, l, u), radius r (r2 at b)."""
        a, b = P(*a), P(*b)
        t = bmesh.new()
        bmesh.ops.create_cone(t, cap_ends=True, cap_tris=False, segments=seg, radius1=r, radius2=r if r2 is None else r2, depth=(b - a).length)
        q = Vector((0, 0, 1)).rotation_difference((b - a).normalized())
        bmesh.ops.transform(t, matrix=Matrix.Translation((a + b) / 2) @ q.to_matrix().to_4x4(), verts=t.verts)
        self._add(t, mat, bevel, 1, 50)

    def tube(self, pts, r, mat, seg=8, smooth=6):
        """A hose or bar through points (f, l, u); smooth: subdivisions of the Catmull-Rom curve between them (0: straight)."""
        p = [P(*x) for x in pts]
        if smooth:
            q = [2 * p[0] - p[1]] + p + [2 * p[-1] - p[-2]]
            out = []
            for i in range(1, len(q) - 2):
                a, b, c, d = q[i - 1:i + 3]
                for k in range(smooth):
                    s = k / smooth
                    out.append(0.5 * (2 * b + (c - a) * s + (2 * a - 5 * b + 4 * c - d) * s * s + (3 * b - a - 3 * c + d) * s ** 3))
            p = out + [p[-1]]
        t = bmesh.new()
        rings = []
        side = None
        for i, c in enumerate(p):
            d = (p[min(i + 1, len(p) - 1)] - p[max(i - 1, 0)]).normalized()
            if side is None:
                side = d.orthogonal().normalized()
            side = (side - d * side.dot(d)).normalized()
            up = d.cross(side)
            bend = 1.0
            if 0 < i < len(p) - 1:  # keep the bar's width through a corner
                bend = 1 / max(0.6, math.cos((p[i + 1] - c).angle(c - p[i - 1]) / 2))
            rings.append([t.verts.new(c + (side * math.cos(w) + up * math.sin(w)) * r * bend) for w in (2 * math.pi * k / seg for k in range(seg))])
        for a, b in zip(rings, rings[1:]):
            for k in range(seg):
                t.faces.new((a[k], a[(k + 1) % seg], b[(k + 1) % seg], b[k]))
        t.faces.new(rings[0])
        t.faces.new(list(reversed(rings[-1])))
        self._add(t, mat)

    def sweep(self, pts, h, l, mat, bevel=0.01):
        """A box section along a side curve: pts (f, u) of the centre line, heights h per point, l = (from, to)."""
        top, bot = [], []
        for i, (f, u) in enumerate(pts):
            a, b = pts[max(i - 1, 0)], pts[min(i + 1, len(pts) - 1)]
            d = math.hypot(b[0] - a[0], b[1] - a[1])
            nf, nu = -(b[1] - a[1]) / d, (b[0] - a[0]) / d
            top.append((f + nf * h[i] / 2, u + nu * h[i] / 2))
            bot.append((f - nf * h[i] / 2, u - nu * h[i] / 2))
        t = bmesh.new()
        rows = [[t.verts.new(P(f, y, u)) for (f, u), y in ((top[i], l[0]), (top[i], l[1]), (bot[i], l[1]), (bot[i], l[0]))] for i in range(len(pts))]
        for a, b in zip(rows, rows[1:]):
            for k in range(4):
                t.faces.new((a[k], a[(k + 1) % 4], b[(k + 1) % 4], b[k]))
        t.faces.new(rows[0])
        t.faces.new(list(reversed(rows[-1])))
        self._add(t, mat, bevel)

    def bolt(self, at, d, r=0.014, h=0.012, mat="steel_worn"):
        """A hexagon head at (f, l, u), standing out along d (f, l, u)."""
        a = Vector(at)
        b = a + Vector(d).normalized() * h
        self.cyl(tuple(a - Vector(d).normalized() * 0.002), tuple(b), r, mat, 6)

    def wall(self, o, x, y, size, holes, mat, thick=0.03, gasket=0.022, glass="glass", glass_part=None):
        """A flat panel from corner o along x and y (f, l, u unit vectors), outside towards x cross y in Blender's axes,
        with glazed windows: holes = [(x0, y0, x1, y1) or a list of (x, y) corners]."""
        O, X, Y = P(*o), P(*x), P(*y)
        N = X.cross(Y).normalized()
        at = lambda a, b, d=0.0: O + X * a + Y * b + N * d
        rects = [(min(p[0] for p in h), min(p[1] for p in h), max(p[0] for p in h), max(p[1] for p in h)) if isinstance(h, list) else h for h in holes]
        xs = sorted({0, size[0], *(r[0] for r in rects), *(r[2] for r in rects)})
        ys = sorted({0, size[1], *(r[1] for r in rects), *(r[3] for r in rects)})
        t = bmesh.new()
        grid = {}
        def v(i, j, k):
            if (i, j, k) not in grid:
                grid[i, j, k] = t.verts.new(at(xs[i], ys[j], -thick * k))
            return grid[i, j, k]
        solid = {(i, j) for i in range(len(xs) - 1) for j in range(len(ys) - 1)
                 if not any(r[0] < (xs[i] + xs[i + 1]) / 2 < r[2] and r[1] < (ys[j] + ys[j + 1]) / 2 < r[3] for r in rects)}
        for i, j in solid:
            t.faces.new((v(i, j, 0), v(i + 1, j, 0), v(i + 1, j + 1, 0), v(i, j + 1, 0)))
            t.faces.new((v(i, j, 1), v(i, j + 1, 1), v(i + 1, j + 1, 1), v(i + 1, j, 1)))
            for (a, b), nb in ((((i, j), (i + 1, j)), (i, j - 1)), (((i + 1, j), (i + 1, j + 1)), (i + 1, j)),
                               (((i + 1, j + 1), (i, j + 1)), (i, j + 1)), (((i, j + 1), (i, j)), (i - 1, j))):
                if nb not in solid:
                    t.faces.new((v(*b, 0), v(*a, 0), v(*a, 1), v(*b, 1)))
        self._add(t, mat)
        for h in holes:
            pts = h if isinstance(h, list) else [(h[0], h[1]), (h[2], h[1]), (h[2], h[3]), (h[0], h[3])]
            self._window(at, pts, gasket, glass, glass_part or self)

    def _window(self, at, pts, w, glass, glass_part):
        def rounded(q, r, n=3):
            out = []
            m = len(q)
            for i in range(m):
                a, b, c = Vector(q[i - 1]), Vector(q[i]), Vector(q[(i + 1) % m])
                da, dc = (a - b).normalized(), (c - b).normalized()
                for k in range(n + 1):
                    s = k / n
                    p, e = b + da * r, b + dc * r
                    out.append(tuple(p.lerp(b, s).lerp(b.lerp(e, s), s)))
            return out
        def grown(q, d):
            m = len(q)
            out = []
            for i in range(m):
                a, b, c = Vector(q[i - 1]), Vector(q[i]), Vector(q[(i + 1) % m])
                e1, e2 = (b - a).normalized(), (c - b).normalized()
                n1, n2 = Vector((e1.y, -e1.x)), Vector((e2.y, -e2.x))
                out.append(tuple(b + (n1 + n2) * d / (1 + n1.dot(n2))))
            return out
        outer = rounded(grown(pts, w * 0.55), 0.06)
        inner = rounded(grown(pts, -w), 0.05)
        t = bmesh.new()
        rings = [[t.verts.new(at(a, b, d)) for a, b in ring] for ring, d in ((outer, 0.0), (outer, 0.014), (inner, 0.014), (inner, -0.012))]
        n = len(outer)
        for a, b in zip(rings, rings[1:]):
            for k in range(n):
                t.faces.new((a[k], a[(k + 1) % n], b[(k + 1) % n], b[k]))
        i = self.mats.index["rubber"]
        for f in t.faces:
            f.material_index = i
        me = bpy.data.meshes.new("tmp")
        t.to_mesh(me)
        t.free()
        self.bm.from_mesh(me)
        g = bmesh.new()
        g.faces.new([g.verts.new(at(a, b, -0.004)) for a, b in rounded(grown(pts, -w * 0.8), 0.05)])
        g.faces[:][0].material_index = self.mats.index[glass]
        g.to_mesh(me)
        g.free()
        glass_part.bm.from_mesh(me)
        bpy.data.meshes.remove(me)

    def mesh(self, name, pivot=(0, 0, 0), smooth=35, tile=1.0, grow=1 + 0j):
        """The finished mesh, its origin at the pivot: UVs projected from each face's own side, only the materials used."""
        bm = self.bm
        bmesh.ops.translate(bm, verts=bm.verts, vec=-P(*pivot))
        if grow != 1:  # turned and scaled in the side plane, the widths kept
            for v in bm.verts:
                z = complex(-v.co.y, v.co.z) * grow
                v.co.y, v.co.z = -z.real, z.imag
            bm.normal_update()
        uv = bm.loops.layers.uv.new("UVMap")
        for f in bm.faces:
            n = f.normal
            k = max(range(3), key=lambda a: abs(n[a]))
            a, b = ((1, 2), (0, 2), (0, 1))[k]
            for lp in f.loops:
                c = lp.vert.co + P(*pivot)
                lp[uv].uv = (c[a] * tile, c[b] * tile)
        used = sorted({f.material_index for f in bm.faces})
        for f in bm.faces:
            f.material_index = used.index(f.material_index)
        me = bpy.data.meshes.new(name)
        bm.to_mesh(me)
        bm.free()
        for i in used:
            me.materials.append(self.mats.list[i])
        me.shade_smooth()
        me.set_sharp_from_angle(angle=math.radians(smooth))
        return me


def node(name, mesh, parent, pivot, parent_pivot=(0, 0, 0), collection=None):
    """An object at `pivot` (machine axes), a child of `parent` whose own pivot is `parent_pivot`."""
    ob = bpy.data.objects.new(name, mesh)
    (collection or bpy.context.scene.collection).objects.link(ob)
    if mesh is None:
        ob.empty_display_size = 0.12
    ob.parent = parent
    ob.location = P(*pivot) - P(*parent_pivot)
    return ob


class Belt:
    """A track round wheels [(f, u, r)...]: the convex outline of the circles, counter-clockwise (over the top to the back)."""

    def __init__(self, wheels):
        pts = sorted({(round(f + r * math.cos(a), 6), round(u + r * math.sin(a), 6)) for f, u, r in wheels for a in (2 * math.pi * k / 360 for k in range(360))})
        def half(q):
            h = []
            for p in q:
                while len(h) > 1 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 0:
                    h.pop()
                h.append(p)
            return h[:-1]
        self.pts = half(pts) + half(pts[::-1])
        self.cum = [0.0]
        for a, b in zip(self.pts, self.pts[1:] + self.pts[:1]):
            self.cum.append(self.cum[-1] + math.dist(a, b))
        self.length = self.cum[-1]

    def at(self, s):
        s %= self.length
        i = min(bisect.bisect_right(self.cum, s) - 1, len(self.pts) - 1)
        t = (s - self.cum[i]) / (self.cum[i + 1] - self.cum[i])
        a, b = self.pts[i], self.pts[(i + 1) % len(self.pts)]
        return a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t

    def link(self, i, n, shift=0.0):
        """Shoe i of n: its middle (f, u) and the pitch angle of its run, from the pins at both its ends."""
        p = self.length / n
        a, b = self.at((i + shift) * p), self.at((i + 1 + shift) * p)
        return ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2), math.atan2(b[1] - a[1], b[0] - a[0])


# ================================================================== the machine: where things turn (f, l, u), metres
TRACK_L, SHOE_W, SHOES = 1.36, 0.74, 50
IDLER, REAR_IDLER, SPROCKET = (2.35, 0.68), (-2.30, 0.68), (-1.22, 1.52)   # f, u: a raised drive, an idler at each end
R_IDLER, R_SPROCKET, R_ROLLER, R_CARRIER = 0.50, 0.53, 0.195, 0.175        # at the chain's pins
ROLLERS = [-1.62 + 0.54 * k for k in range(7)]
_hull = Belt([(*IDLER, R_IDLER), (*REAR_IDLER, R_IDLER), (*SPROCKET, R_SPROCKET)] + [(f, 0.345, R_ROLLER) for f in ROLLERS])


def _carrier(f):
    """A carrier roller just under the chain's sloping upper run, at f."""
    run = max(zip(_hull.pts, _hull.pts[1:] + _hull.pts[:1]), key=lambda s: math.dist(*s) if s[0][1] > 0.9 else 0)
    (f0, u0), (f1, u1) = run
    d = math.dist(*run)
    n = ((u1 - u0) / d, -(f1 - f0) / d)
    n = n if n[1] < 0 else (-n[0], -n[1])
    t = (f - f0) / (f1 - f0)
    return (f + n[0] * R_CARRIER, u0 + (u1 - u0) * t + n[1] * R_CARRIER)


CARRIERS = [_carrier(0.95)]
BELT = _hull
# The blade: push arms on the track frames' trunnions, ball joints at the blade's foot, the lift cylinders on the nose.
TRUNNION, PIN = (-1.05, 1.94, 0.72), (3.80, 1.94, 0.62)
LIFT_CYL = ((2.55, 1.08, 2.62), (3.66, 1.08, 1.05))
TILT_CYL = ((1.75, 1.94, 1.10), (3.92, 1.94, 1.60))
# The ripper: arms on the rear case, the beam at their ends, lift and tilt cylinders above.
RIP_A, RIP_LEN, RIP_REST = (-2.95, 0.62, 1.05), 1.55, 32.0
RIP_B = (RIP_A[0] - RIP_LEN * math.cos(math.radians(RIP_REST)), RIP_A[1], RIP_A[2] + RIP_LEN * math.sin(math.radians(RIP_REST)))
RIP_LIFT = ((-2.90, 0.83, 2.30), (RIP_B[0], 0.83, RIP_B[2]))
RIP_TILT = ((-2.95, 0.36, 1.75), (RIP_B[0] + 0.02, 0.36, RIP_B[2] + 0.72))
SHANKS = (1.02, 0.0, -1.02)
RIP_TIP = (RIP_B[0] - 0.02, 0.0, RIP_B[2] - 1.62)
# Degrees. lift: the arms; pitch: the blade's top forward; tilt: its left side up; ripper: its arms above level; ripper_tilt
RANGE = {"lift": (-6.0, 15.0), "pitch": (-8.0, 8.0), "tilt": (-5.0, 5.0), "ripper": (-15.0, 32.0), "ripper_tilt": (-10.0, 10.0)}
Y, W_, K, U, B, S = "paint_yellow", "paint_yellow_worn", "paint_black", "undercarriage", "blade_steel", "steel_worn"
SIDES = (("Left", 1), ("Right", -1))
both = lambda a, b, s: tuple(sorted((a * s, b * s)))
CYLINDERS = {}


def bolts(p, pts, d, **k):
    for x in pts:
        p.bolt(x, d, **k)


def disc(c, r, n=14, a0=0.0, a1=360.0):
    """Points of an arc in the side plane."""
    return [(c[0] + r * math.cos(math.radians(a0 + (a1 - a0) * i / n)), c[1] + r * math.sin(math.radians(a0 + (a1 - a0) * i / n))) for i in range(n + (a1 - a0 < 360))]


def hull2(pts):
    pts = sorted(set(pts))
    def half(q):
        h = []
        for p in q:
            while len(h) > 1 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(p)
        return h[:-1]
    return half(pts) + half(pts[::-1])


def spline(pts, n=4):
    """Catmull-Rom through tuples of any length."""
    q = [np.array(p, float) for p in pts]
    q = [2 * q[0] - q[1]] + q + [2 * q[-1] - q[-2]]
    out = []
    for i in range(1, len(q) - 2):
        a, b, c, d = q[i - 1:i + 3]
        for k in range(n):
            t = k / n
            out.append(tuple(0.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t * t + (3 * b - a - 3 * c + d) * t ** 3)))
    return out + [tuple(q[-2])]


def pin(p, c, hw, r, boss=1.55, cap=0.03, mat=K):
    """A pin through c (f, u) with a boss and a bolted cap on each end."""
    p.cyl((c[0], -hw, c[1]), (c[0], hw, c[1]), r, S, 16)
    for s in (-1, 1):
        p.cyl((c[0], (hw - 0.035) * s, c[1]), (c[0], (hw + cap) * s, c[1]), r * boss, mat, 18, bevel=0.008)
        bolts(p, [(c[0] + r * 0.9 * math.cos(a), (hw + cap) * s, c[1] + r * 0.9 * math.sin(a)) for a in (0.5, 2.6, 4.7)], (0, s, 0), r=0.016)


def rail(p, posts, top, mid=None, r=0.019, mat=K):
    """A handrail: feet (f, l, u) at the deck, the bar at height `top`, a middle bar at `mid`."""
    ups = [(f, l, top) for f, l, u in posts]
    p.tube([posts[0]] + ups + [posts[-1]], r, mat, 6, 0)
    for q, t in list(zip(posts, ups))[1:-1]:
        p.tube([q, t], r, mat, 6, 0)
    if mid:
        p.tube([(f, l, mid) for f, l, u in posts], r * 0.8, mat, 6, 0)


def panel(p, f, u, l, s, grille=None, handle=True, mat=Y, seam=True):
    """A service door on a side wall at l: a dark seam, the raised sheet, its grille and latch."""
    if seam:
        p.box((f[0] - 0.012, f[1] + 0.012), both(l - 0.004, l + 0.003, s), (u[0] - 0.012, u[1] + 0.012), "rubber", 0)
    p.box(f, both(l - 0.003, l + 0.018, s), u, mat, 0.007)
    if grille:
        g = 0.055
        p.box((f[0] + g, f[1] - g), both(l + 0.012, l + 0.022, s), (u[0] + g, u[1] - g), grille, 0)
        for a, b, c, d in ((f[0] + g - 0.02, f[1] - g + 0.02, u[0] + g - 0.02, u[0] + g), (f[0] + g - 0.02, f[1] - g + 0.02, u[1] - g, u[1] - g + 0.02),
                           (f[0] + g - 0.02, f[0] + g, u[0] + g, u[1] - g), (f[1] - g, f[1] - g + 0.02, u[0] + g, u[1] - g)):
            p.box((a, b), both(l + 0.012, l + 0.030, s), (c, d), mat, 0)
    if handle:
        m = u[0] + (u[1] - u[0]) * 0.45
        p.box((f[1] - 0.115, f[1] - 0.045), both(l + 0.014, l + 0.024, s), (m, m + 0.10), "rubber", 0.004)
        p.box((f[1] - 0.105, f[1] - 0.055), both(l + 0.022, l + 0.036, s), (m + 0.055, m + 0.085), S, 0.004)


# ================================================================== undercarriage
def upper_run(f):
    """The chain's height (pins) over f, on its upper side."""
    pts = BELT.pts
    return max(a[1] + (b[1] - a[1]) * (f - a[0]) / (b[0] - a[0]) for a, b in zip(pts, pts[1:] + pts[:1]) if a[0] != b[0] and min(a[0], b[0]) <= f <= max(a[0], b[0]))


def build_undercarriage(root):
    p = part()
    # the belly: main case between the tracks, its guards, the equalizer bar and the pivot shaft out to the track frames
    p.prism([(-2.62, 0.80), (-2.30, 0.56), (2.20, 0.56), (2.62, 0.86), (2.62, 1.30), (-2.62, 1.30)], (-0.74, 0.74), U, 0.03, 2)
    p.box((-1.9, 1.9), (-0.60, 0.60), (0.53, 0.565), U, 0.008)
    bolts(p, [(f, l, 0.531) for f in (-1.8, -0.9, 0, 0.9, 1.8) for l in (-0.52, 0.52)], (0, 0, -1), r=0.022)
    p.prism([(1.28, 0.62), (1.62, 0.62), (1.62, 0.88), (1.45, 0.96), (1.28, 0.88)], (-1.20, 1.20), U, 0.02)
    p.cyl((-0.62, -1.22, 0.74), (-0.62, 1.22, 0.74), 0.15, U, 24)
    under = node("Undercarriage", p.mesh("Undercarriage"), root, (0, 0, 0))

    def frame(s):
        p = part()
        x = lambda a: (TRACK_L + a) * s
        L = lambda a, b: both(TRACK_L + a, TRACK_L + b, s)
        # the frame's box, its yellow side plate with doors, the roller guards
        p.prism([(-1.82, 0.48), (1.86, 0.48), (1.96, 0.60), (1.96, 0.84), (1.70, 0.96), (-1.70, 0.96), (-1.86, 0.84), (-1.86, 0.58)], L(-0.20, 0.20), U, 0.02, 2)
        plate = [(-1.90, 0.56), (1.92, 0.56), (2.02, 0.66), (2.02, 0.82), (1.72, 1.02), (0.55, 1.05), (0.40, 1.13), (-0.40, 1.13), (-0.55, 1.05), (-1.72, 1.02), (-1.96, 0.84), (-1.96, 0.66)]
        p.prism(plate, L(0.19, 0.275), W_, 0.018, 2)
        p.prism(plate, L(-0.25, -0.19), W_, 0.015)
        for f0, f1 in ((-1.72, -1.36), (-0.62, 0.26), (0.40, 1.02), (1.16, 1.74)):
            p.box((f0, f1), L(0.27, 0.292), (0.64, 0.93), W_, 0.010)
            bolts(p, [(f, x(0.292), u) for f in (f0 + 0.05, f1 - 0.05) for u in (0.69, 0.88)], (0, s, 0), r=0.017)
        p.prism([(-1.80, 0.36), (1.80, 0.36), (1.88, 0.46), (1.88, 0.57), (-1.88, 0.57), (-1.88, 0.46)], L(0.205, 0.245), U, 0.010)
        p.prism([(-1.80, 0.36), (1.80, 0.36), (1.88, 0.46), (1.88, 0.57), (-1.88, 0.57), (-1.88, 0.46)], L(-0.245, -0.205), U, 0.010)
        bolts(p, [(f, x(0.245), 0.475) for f in ROLLERS], (0, s, 0), r=0.030, h=0.02)
        bolts(p, [(ROLLERS[0] + 0.27 + 0.54 * k, x(0.245), 0.50) for k in range(6)], (0, s, 0), r=0.018)
        # both idlers' yokes, running in the frame's ends, and their shafts
        for e, w in ((1, IDLER), (-1, REAR_IDLER)):
            for k in (1, -1):
                d = sorted((0.165 * k, 0.235 * k))
                y = [(w[0] - 0.66 * e, w[1] - 0.13), (w[0] + 0.02 * e, w[1] - 0.17), (w[0] + 0.17 * e, w[1] - 0.08), (w[0] + 0.17 * e, w[1] + 0.08), (w[0] + 0.02 * e, w[1] + 0.17), (w[0] - 0.66 * e, w[1] + 0.15)]
                p.prism(y, L(*d), W_, 0.014)
            p.cyl((w[0], x(-0.26), w[1]), (w[0], x(0.26), w[1]), 0.085, S, 18, bevel=0.012)
            p.cyl((w[0], x(0.23), w[1]), (w[0], x(0.275), w[1]), 0.125, U, 20, bevel=0.012)
            bolts(p, [(w[0] + 0.095 * math.cos(a), x(0.275), w[1] + 0.095 * math.sin(a)) for a in (0.6, 2.2, 3.7, 5.3)], (0, s, 0), r=0.016)
        # the recoil spring's housing on the frame
        p.cyl((0.62, x(0.0), 0.99), (1.62, x(0.0), 0.90), 0.13, U, 20, bevel=0.02)
        # the carrier roller's stand
        c = CARRIERS[0]
        p.prism([(c[0] - 0.17, 0.95), (c[0] + 0.17, 0.95), (c[0] + 0.07, c[1] + 0.06), (c[0] - 0.07, c[1] + 0.06)], L(-0.22, -0.165), W_, 0.010)
        p.cyl((c[0], x(-0.24), c[1]), (c[0], x(0.16), c[1]), 0.05, S, 12)
        # the push arm's trunnion: a cast boss on the side plate and the ball's stud
        T = TRUNNION
        p.cyl((T[0], x(0.27), T[2]), (T[0], x(0.36), T[2]), 0.225, W_, 24, bevel=0.02)
        p.cyl((T[0], x(0.35), T[2]), (T[0], (T[1] + 0.165) * s, T[2]), 0.115, S, 20, bevel=0.012)
        p.cyl((T[0], (T[1] + 0.150) * s, T[2]), (T[0], (T[1] + 0.200) * s, T[2]), 0.175, K, 24, bevel=0.012)
        bolts(p, [(T[0] + 0.12 * math.cos(a), (T[1] + 0.200) * s, T[2] + 0.12 * math.sin(a)) for a in (2 * math.pi * k / 6 for k in range(6))], (0, s, 0), r=0.020)
        return p

    def wheel(kind):
        w = part()
        if kind == "Sprocket":
            teeth, prof, r0 = round(4 * math.pi * R_SPROCKET / (BELT.length / SHOES)), [], R_SPROCKET
            for k in range(teeth):
                a, h = 2 * math.pi * k / teeth, math.pi / teeth
                for da, r in ((-0.70 * h, r0 - 0.075), (-0.28 * h, r0 + 0.012), (0.28 * h, r0 + 0.012), (0.70 * h, r0 - 0.075)):
                    prof.append((r * math.cos(a + da), r * math.sin(a + da)))
            w.prism(prof, (-0.05, 0.05), S, 0)
            w.cyl((0, 0.045, 0), (0, 0.17, 0), 0.40, W_, 36, bevel=0.02)
            w.cyl((0, 0.165, 0), (0, 0.27, 0), 0.32, W_, 36, bevel=0.03)
            w.cyl((0, 0.265, 0), (0, 0.30, 0), 0.13, W_, 20, bevel=0.012)
            bolts(w, [(0.36 * math.cos(a), 0.17, 0.36 * math.sin(a)) for a in (2 * math.pi * k / 20 for k in range(20))], (0, 1, 0), r=0.020, h=0.02)
            bolts(w, [(0.225 * math.cos(a), 0.27, 0.225 * math.sin(a)) for a in (2 * math.pi * k / 10 for k in range(10))], (0, 1, 0), r=0.019, h=0.016)
        elif kind == "Idler":
            r = R_IDLER - 0.050
            w.cyl((0, -0.110, 0), (0, 0.110, 0), r, S, 40, bevel=0.012)
            w.cyl((0, -0.045, 0), (0, 0.045, 0), r + 0.035, S, 40, bevel=0.010)
            for s in (-1, 1):
                w.cyl((0, 0.10 * s, 0), (0, 0.130 * s, 0), r * 0.80, U, 32, bevel=0.012)
                w.cyl((0, 0.12 * s, 0), (0, 0.158 * s, 0), 0.17, U, 20, bevel=0.01)
        else:
            r, h = (R_ROLLER - 0.055, 0.19) if kind == "Roller" else (R_CARRIER - 0.055, 0.13)
            w.cyl((0, -h, 0), (0, h, 0), r * 0.72, U, 16)
            for s in (-1, 1):
                w.cyl((0, 0.05 * s, 0), (0, 0.125 * s, 0), r, S, 20, bevel=0.008)
                w.cyl((0, 0.122 * s, 0), (0, 0.150 * s, 0), r * 1.15, S, 20, bevel=0.008)
        return w.mesh("Track" + kind)

    def shoe():
        """One link with its shoe, lying flat, the outside up, the pins at u = 0: one tall grouser, as on dozers."""
        k, p = part(), BELT.length / SHOES
        for y in (-0.095, 0.095):
            k.prism([(-p / 2 - 0.035, -0.052), (p / 2 + 0.035, -0.052), (p / 2 + 0.035, 0.03), (p / 2 - 0.03, 0.062), (-p / 2 + 0.03, 0.062), (-p / 2 - 0.035, 0.03)], (y - 0.030, y + 0.030), S, 0)
        k.cyl((p / 2, -0.140, 0), (p / 2, 0.140, 0), 0.030, S, 8)
        h = SHOE_W / 2
        k.prism([(-p / 2 + 0.008, 0.060), (p / 2 - 0.045, 0.044), (p / 2 + 0.050, 0.044), (p / 2 + 0.050, 0.058), (p / 2 + 0.004, 0.064), (p / 2 + 0.004, 0.082), (-p / 2 + 0.008, 0.088)], (-h, h), "track_steel", 0.004)
        f = -p / 2 + 0.040
        k.prism([(f - 0.030, 0.08), (f + 0.034, 0.08), (f + 0.013, 0.150), (f - 0.013, 0.150)], (-h, h), "track_steel", 0.0)
        bolts(k, [(g, y, 0.083) for g in (0.0, 0.075) for y in (-0.135, -0.055, 0.055, 0.135)], (0, 0, 1), r=0.017, h=0.014)
        return k.mesh("TrackShoe", tile=1.5)

    meshes = {k: wheel(k) for k in ("Sprocket", "Idler", "Roller", "Carrier")}
    shoe_mesh = shoe()
    for name, s in SIDES:
        at = (0, TRACK_L * s, 0)
        track = node(name + "Track", frame(s).mesh(name + "Track", at), under, at)
        def put(n, mesh, f, u):
            o = node(n, mesh, track, (f, TRACK_L * s, u), at)
            if s < 0 and mesh is not shoe_mesh:
                o.rotation_euler.z = math.pi  # its outer face outwards
            return o
        put(name + "Sprocket", meshes["Sprocket"], *SPROCKET)
        put(name + "FrontIdler", meshes["Idler"], *IDLER)
        put(name + "RearIdler", meshes["Idler"], *REAR_IDLER)
        for i, f in enumerate(ROLLERS):
            put(f"{name}Roller_{i + 1}", meshes["Roller"], f, 0.345)
        for i, c in enumerate(CARRIERS):
            put(f"{name}Carrier_{i + 1}", meshes["Carrier"], *c)
        for i in range(SHOES):
            (f, u), a = BELT.link(i, SHOES)
            put(f"{name}Shoe_{i:02d}", shoe_mesh, f, u).rotation_euler.x = math.pi - a
    return under


# ================================================================== main body
def lamp(k, g, at, d, w=0.10, h=0.065):
    """A work lamp: its box on k, its lens on g; d = 1 forward, -1 back."""
    f, l, u = at
    k.box(sorted((f, f + 0.10 * d)), (l - w, l + w), (u - h, u + h), "rubber", 0.012)
    g.box(sorted((f + 0.098 * d, f + 0.108 * d)), (l - w + 0.018, l + w - 0.018), (u - h + 0.015, u + h - 0.015), "lamp_clear", 0)


FLOOR = 2.46                                  # the cab's floor
HOOD_W, HOOD = 0.86, [(0.36, 2.92), (2.40, 2.80)]   # half width; the top's line


def build_body(root):
    p, lights = part(), part()
    # the frame over the tracks: final drive housings, the case behind, deck plates and fenders
    for _, s in SIDES:
        p.cyl((SPROCKET[0], 0.70 * s, SPROCKET[1]), (SPROCKET[0], (TRACK_L - 0.20) * s, SPROCKET[1]), 0.36, U, 32, bevel=0.025)
        p.cyl((SPROCKET[0], (TRACK_L - 0.21) * s, SPROCKET[1]), (SPROCKET[0], (TRACK_L - 0.04) * s, SPROCKET[1]), 0.27, U, 28)
    p.prism([(-2.60, 1.20), (0.55, 1.20), (0.55, 2.32), (-2.60, 2.32)], (-0.78, 0.78), W_, 0.03, 2)
    clear = 0.27  # the fenders' underside follows the chain
    low = [(1.30, upper_run(1.30) + clear), (0.0, upper_run(0.0) + clear), (-0.90, upper_run(-1.0) + clear - 0.02), (-2.52, upper_run(-1.22) + clear - 0.02)]
    for _, s in SIDES:
        prof = low + [(-2.52, 2.58), (0.30, 2.58), (0.62, 2.34), (1.30, low[0][1] + 0.20)]
        p.prism(prof, both(0.77, 1.70, s), W_, 0.028, 2)
        out = lambda f0, f1, u0, u1, g=None: panel(p, (f0, f1), (u0, u1), 1.70, s, g, True)
        out(-2.40, -1.66, 2.33, 2.52)
        out(-1.54, -0.80, 2.33, 2.52)
        # tread plates on the fender's top and slope, a step in front of the door
        p.box((-2.46, 0.24), both(0.84, 1.64, s), (2.576, 2.590), K, 0.004)
        for k in range(17):
            f = -2.40 + 0.155 * k
            p.box((f, f + 0.018), both(0.92, 1.56, s), (2.589, 2.599), S, 0)
        p.box((0.66, 0.96), both(1.00, 1.62, s), (2.22, 2.25), K, 0.006)
        p.box((0.98, 1.27), both(1.00, 1.62, s), (2.02, 2.05), K, 0.006)
        for f, u0, u1 in ((0.70, 2.02, 2.23), (0.92, 2.02, 2.23), (1.02, 1.90, 2.03), (1.23, 1.86, 2.03)):
            p.box((f - 0.012, f + 0.012), both(1.04, 1.58, s), (u0, u1), K, 0)
        p.tube([(1.12, 1.60 * s, 2.03), (1.10, 1.60 * s, 2.86), (0.34, 1.60 * s, 3.38), (0.34, 1.60 * s, 2.58)], 0.019, K, 6, 0)
        # handrails round the rear deck
        rail(p, [(-0.98, 1.62 * s, 2.58), (-1.70, 1.62 * s, 2.58), (-2.46, 1.62 * s, 2.58), (-2.46, 0.86 * s, 2.58)], 3.42, 3.02, 0.021)
        # lamps on the fenders' rear corners
        lamp(p, lights, (-2.52, 1.42 * s, 2.44), -1)
        lights.box((-2.527, -2.515), both(1.10, 1.24, s), (2.39, 2.49), "lamp_red", 0)
    # fuel tank across the back, with its filler and lid
    p.box((-2.50, -1.44), (-0.80, 0.80), (2.30, 3.00), Y, 0.05, 2)
    p.box((-2.42, -1.52), (-0.70, 0.70), (2.992, 3.012), K, 0.006)
    p.cyl((-1.80, 0.42, 3.00), (-1.80, 0.42, 3.07), 0.10, K, 18, bevel=0.012)
    p.cyl((-1.80, 0.42, 3.065), (-1.80, 0.42, 3.10), 0.05, S, 12, bevel=0.008)
    p.tube([(-2.44, -0.72, 3.0), (-2.44, -0.72, 3.42), (-2.44, 0.72, 3.42), (-2.44, 0.72, 3.0)], 0.021, K, 6, 0)
    body = node("MainBody", p.mesh("MainBody"), root, (0, 0, 0))

    # ---- the case behind: the ripper's seat, low and heavy; it balances the blade
    c, C = part(), (-2.62, 0, 1.30)
    c.prism([(-2.92, 0.86), (-2.55, 0.70), (-2.55, 2.36), (-2.80, 2.36), (-2.92, 2.22)], (-0.90, 0.90), W_, 0.035, 2)
    c.box((-2.955, -2.90), (-0.28, 0.28), (1.25, 1.62), K, 0.012)
    bolts(c, [(-2.955, l, u) for l in (-0.22, 0.22) for u in (1.31, 1.56)], (-1, 0, 0), r=0.022)
    c.box((-2.945, -2.90), (-0.16, 0.16), (0.92, 1.14), K, 0.01)
    for _, s in SIDES:
        for q, l, r in ((RIP_A, 0.62, 0.155), (RIP_TILT[0], 0.36, 0.120), (RIP_LIFT[0], 0.83, 0.115)):
            w = {0.62: 0.125, 0.36: 0.105, 0.83: 0.095}[l]
            for k in (-1, 1):
                if l == 0.83 and k > 0:
                    continue  # outside it the track runs close by: held from one side
                e = sorted(((l + k * w) * s, (l + k * (w + 0.045)) * s))
                c.prism(hull2([(-2.84, q[2] - r * 1.35), (-2.84, q[2] + r * 1.35)] + disc((q[0] - 0.02, q[2]), r, 14)), tuple(e), W_, 0.010)
            c.cyl((q[0], (l - w - 0.05) * s, q[2]), (q[0], (l + w + (0.05 if l != 0.83 else 0.0)) * s, q[2]), r * 0.50, S, 14, bevel=0.006)
    c.prism([(-2.90, 2.20), (-2.56, 2.36), (-2.56, 2.44), (-2.94, 2.44), (-3.00, 2.36)], (-0.92, 0.92), W_, 0.02)
    node("Counterweight", c.mesh("Counterweight", C), body, C)

    # ---- engine compartment
    e, E = part(), (1.40, 0, 1.30)
    F1 = 2.44
    e.prism([(0.30, 1.22), (F1, 1.22), (F1, 2.74), (F1 - 0.06, 2.80), (0.30, 2.93)], (-HOOD_W, HOOD_W), Y, 0.045, 2)
    for _, s in SIDES:  # doors: perforated behind, plain ahead; the skirt under them
        panel(e, (0.62, 1.34), (2.06, 2.74), HOOD_W, s, "grille_yellow")
        panel(e, (1.42, 2.14), (2.06, 2.70), HOOD_W, s, "grille_yellow" if s < 0 else None)
        panel(e, (1.42, 2.14), (1.42, 1.98), HOOD_W, s)
        e.box((0.42, 0.56), both(HOOD_W - 0.01, HOOD_W + 0.012, s), (2.40, 2.72), "grille_black", 0)
        e.tube([(0.70, (HOOD_W - 0.02) * s, 2.85), (0.70, (HOOD_W + 0.05) * s, 2.93), (1.95, (HOOD_W + 0.05) * s, 2.86), (1.95, (HOOD_W - 0.02) * s, 2.78)], 0.016, K, 6, 0)
        # the lift cylinder's yoke on the nose: a cast bracket out to its trunnion
        T = LIFT_CYL[0]
        e.prism([(2.02, 2.30), (2.42, 2.20), (2.70, 2.46), (2.72, 2.70), (2.60, 2.80), (2.40, 2.80), (2.06, 2.62)], both(HOOD_W - 0.03, HOOD_W + 0.055, s), W_, 0.016)
        e.cyl((T[0], (HOOD_W + 0.03) * s, T[2]), (T[0], (T[1] - 0.115) * s, T[2]), 0.135, W_, 22, bevel=0.012)
        e.cyl((T[0], (HOOD_W + 0.03) * s, T[2]), (T[0], (T[1] - 0.09) * s, T[2]), 0.062, S, 14)
        # hoses from the hood to the cylinder
        for j in range(2):
            z = 0.075 * j
            e.tube([(2.12 - z, (HOOD_W + 0.01) * s, 2.72), (2.10 - z, (HOOD_W + 0.09) * s, 2.90), (2.16 - z, (HOOD_W + 0.10) * s, 3.06), (2.24 - z * 0.5, (T[1] - 0.10) * s, 3.02)], 0.024, "rubber", 8, 4)
    # the nose: a deep frame round the radiator's grille, bars over it
    e.prism([(F1 - 0.02, 1.16), (F1 + 0.17, 1.24), (F1 + 0.17, 1.46), (F1 - 0.02, 1.46)], (-HOOD_W - 0.012, HOOD_W + 0.012), W_, 0.02)
    e.prism([(F1 - 0.04, 2.60), (F1 + 0.16, 2.56), (F1 + 0.16, 2.70), (F1 + 0.10, 2.80), (F1 - 0.04, 2.815)], (-HOOD_W - 0.008, HOOD_W + 0.008), Y, 0.022, 2)
    for _, s in SIDES:
        e.box((F1 - 0.02, F1 + 0.15), both(0.70, HOOD_W + 0.004, s), (1.42, 2.60), Y, 0.018)
    e.box((F1 - 0.01, F1 + 0.045), (-0.715, 0.715), (1.44, 2.61), "grille_black", 0)
    for k in range(9):
        u = 1.56 + 0.12 * k
        e.box((F1 + 0.040, F1 + 0.095), (-0.71, 0.71), (u - 0.016, u + 0.016), K, 0.006)
    for l in (-0.24, 0.24):
        e.box((F1 + 0.035, F1 + 0.115), (l - 0.022, l + 0.022), (1.45, 2.60), K, 0.006)
    # on top: hatch, pre-cleaner, radiator cap, lifting eyes
    top = lambda f: HOOD[0][1] + (f - HOOD[0][0]) * (HOOD[1][1] - HOOD[0][1]) / (HOOD[1][0] - HOOD[0][0])
    e.prism([(0.56, top(0.56) - 0.01), (1.06, top(1.06) - 0.01), (1.06, top(1.06) + 0.035), (0.56, top(0.56) + 0.035)], (-0.62, 0.62), Y, 0.012)
    e.prism([(1.66, top(1.66) - 0.01), (2.26, top(2.26) - 0.01), (2.26, top(2.26) + 0.035), (1.66, top(1.66) + 0.035)], (-0.58, 0.58), Y, 0.012)
    for f in (0.62, 1.00):
        bolts(e, [(f, l, top(f) + 0.034) for l in (-0.55, 0.55)], (0, 0, 1), r=0.018)
    e.cyl((2.05, 0.0, top(2.05) + 0.02), (2.05, 0.0, top(2.05) + 0.085), 0.075, K, 16, bevel=0.012)
    x = (1.34, -0.42)
    e.cyl((*x, top(x[0]) - 0.02), (*x, top(x[0]) + 0.20), 0.105, K, 20, bevel=0.01)
    e.cyl((*x, top(x[0]) + 0.19), (*x, top(x[0]) + 0.37), 0.165, K, 24, bevel=0.03)
    e.cyl((*x, top(x[0]) + 0.36), (*x, top(x[0]) + 0.41), 0.10, K, 20, bevel=0.012)
    for l in (-0.70, 0.70):
        e.tube([(1.20, l, 2.84), (1.20, l, 2.95), (1.36, l, 2.94), (1.36, l, 2.83)], 0.022, S, 6, 0)
    node("EngineCompartment", e.mesh("EngineCompartment", E), body, E)

    # ---- the exhaust stack
    q, X = part(), (1.36, 0.42, top(1.36))
    q.cyl((X[0], X[1], X[2] - 0.02), (X[0], X[1], X[2] + 0.06), 0.165, K, 22, bevel=0.012)
    q.cyl((X[0], X[1], X[2] + 0.05), (X[0], X[1], X[2] + 0.62), 0.125, K, 22, bevel=0.015)
    q.tube([(X[0], X[1], X[2] + 0.60), (X[0], X[1], X[2] + 0.86), (X[0] - 0.02, X[1], X[2] + 0.95), (X[0] - 0.09, X[1], X[2] + 1.03), (X[0] - 0.22, X[1], X[2] + 1.07)], 0.088, K, 16, 4)
    q.cyl((X[0] - 0.216, X[1], X[2] + 1.069), (X[0] - 0.224, X[1], X[2] + 1.071), 0.074, "rubber", 16)
    for z in (0.14, 0.52):
        q.cyl((X[0], X[1], X[2] + z), (X[0], X[1], X[2] + z + 0.035), 0.134, S, 22)
    node("Exhaust", q.mesh("Exhaust", X), body, X)
    return body, lights


# ================================================================== cab
def build_cab(body, lights):
    F0, F1, FN, L, LN = -1.34, -0.02, 0.32, 0.80, 0.50   # back, where the front corners start, the windscreen; half widths
    U0, U1 = FLOOR, 4.06
    H = U1 - U0
    p, g, n = part(), part(), part()
    kw = dict(mat=K, glass_part=g, thick=0.05, gasket=0.026)
    # the pedestal, the floor
    p.prism_u([(F0, -L), (F1, -L), (FN, -LN), (FN, LN), (F1, L), (F0, L)], (2.28, U0 + 0.004), K, 0.012)
    # the windscreen, the slanted panes beside it, the back
    p.wall((FN, -LN, U0), (0, 1, 0), (0, 0, 1), (2 * LN, H), [(0.055, 0.30, 2 * LN - 0.055, H - 0.10)], **kw)
    d = math.hypot(FN - F1, L - LN)
    a = ((FN - F1) / d, (L - LN) / d)
    p.wall((FN, LN, U0), (-a[0], a[1], 0), (0, 0, 1), (d, H), [(0.055, 0.12, d - 0.055, H - 0.10)], **kw)
    p.wall((F1, -L, U0), (a[0], a[1], 0), (0, 0, 1), (d, H), [(0.055, 0.12, d - 0.055, H - 0.10)], **kw)
    p.wall((F0, L, U0), (0, -1, 0), (0, 0, 1), (2 * L, H), [(0.10, 0.74, 2 * L - 0.10, H - 0.12)], **kw)
    # the sides: a fixed pane behind the door, a frame round it
    D0, D1 = -0.84, -0.06
    for s in (1, -1):
        w = D0 - F0
        o, x = ((D0, L, U0), (-1, 0, 0)) if s > 0 else ((F0, -L, U0), (1, 0, 0))
        p.wall(o, x, (0, 0, 1), (w, H), [(0.07, 0.30, w - 0.07, H - 0.12)], **kw)
        o = (F1, L, U0) if s > 0 else (D1, -L, U0)
        p.wall(o, x, (0, 0, 1), (F1 - D1, H), [], **kw)
        o = (D1, L, U1 - 0.07) if s > 0 else (D0, -L, U1 - 0.07)
        p.wall(o, x, (0, 0, 1), (D1 - D0, 0.07), [], **kw)
    # the protective structure: posts behind, a deep yellow roof with its visor
    for s in (1, -1):
        p.box((F0 - 0.10, F0 + 0.05), both(L - 0.10, L + 0.035, s), (2.30, U1 + 0.02), Y, 0.016)
    plan = [(F0 - 0.12, -L - 0.05), (F1 + 0.05, -L - 0.05), (FN + 0.12, -LN - 0.10), (FN + 0.12, LN + 0.10), (F1 + 0.05, L + 0.05), (F0 - 0.12, L + 0.05)]
    p.loft([(f, l, U1 - 0.005) for f, l in plan], [(f - 0.04 if f > 0 else f + 0.05, l * 0.94, U1 + 0.135) for f, l in plan], Y, 0.028, 2)
    p.box((-1.10, -0.35), (-0.40, 0.40), (U1 + 0.13, U1 + 0.165), K, 0.012)
    for l in (-0.62, 0.62):
        p.tube([(-0.92, l, U1 + 0.12), (-0.92, l, U1 + 0.20), (-0.70, l, U1 + 0.20), (-0.70, l, U1 + 0.12)], 0.016, S, 6, 0)
    # lamps under the roof's edge, a beacon, an aerial
    for l in (-0.46, 0.46):
        lamp(p, lights, (FN + 0.02, l, U1 + 0.185), 1, 0.105, 0.070)
        lamp(p, lights, (F0 - 0.02, l, U1 + 0.170), -1, 0.105, 0.065)
    for s in (1, -1):
        lamp(p, lights, (F1 - 0.10, (L - 0.06) * s, U1 + 0.175), 1, 0.095, 0.065)
    p.cyl((-1.22, 0.0, U1 + 0.12), (-1.22, 0.0, U1 + 0.15), 0.075, K, 16)
    lights.cyl((-1.22, 0.0, U1 + 0.148), (-1.22, 0.0, U1 + 0.245), 0.060, "lamp_amber", 16, r2=0.050, bevel=0.012)
    # wipers on the windscreen and the doors' panes, mirrors, grab bars
    p.tube([(FN + 0.020, -0.05, U0 + 0.27), (FN + 0.034, 0.10, U0 + 0.62), (FN + 0.030, 0.18, U0 + 0.95)], 0.010, "rubber", 5, 0)
    p.tube([(FN + 0.032, 0.24, U0 + 0.60), (FN + 0.030, 0.13, U0 + 1.24)], 0.012, "rubber", 5, 0)
    p.tube([(F0 - 0.020, 0.10, U1 - 0.10), (F0 - 0.034, -0.12, U1 - 0.40), (F0 - 0.030, -0.20, U1 - 0.60)], 0.010, "rubber", 5, 0)
    for s in (1, -1):
        p.tube([(F1 + 0.02, (L + 0.01) * s, U1 - 0.12), (F1 + 0.14, (L + 0.22) * s, U1 - 0.14), (F1 + 0.14, (L + 0.22) * s, U1 - 0.62)], 0.012, K, 6, 0)
        p.box((F1 + 0.115, F1 + 0.165), both(L + 0.13, L + 0.30, s), (U1 - 0.60, U1 - 0.24), "rubber", 0.018, 2)
        p.box((F1 + 0.107, F1 + 0.117), both(L + 0.15, L + 0.28, s), (U1 - 0.57, U1 - 0.27), "chrome", 0)
        p.tube([(D1 + 0.03, (L + 0.012) * s, U0 + 0.36), (D1 + 0.03, (L + 0.09) * s, U0 + 0.38), (D1 + 0.03, (L + 0.09) * s, U0 + 1.20), (D1 + 0.03, (L + 0.012) * s, U0 + 1.22)], 0.015, K, 6, 0)
    # inside: lining, seat, consoles with the steering and blade levers, pedals, screens
    I = "interior"
    n.box((F0 + 0.055, F1), (-L + 0.055, L - 0.055), (U0 + 0.005, U0 + 0.03), I, 0)
    n.box((F0 + 0.055, F0 + 0.14), (-L + 0.06, L - 0.06), (U0 + 0.03, U0 + 0.72), I, 0.02)
    n.box((-0.98, -0.50), (-0.25, 0.25), (U0 + 0.03, U0 + 0.36), I, 0.04)
    n.box((-1.02, -0.44), (-0.28, 0.28), (U0 + 0.36, U0 + 0.51), I, 0.05, 2)
    n.prism([(-1.08, U0 + 0.46), (-0.90, U0 + 0.46), (-1.00, U0 + 1.10), (-1.14, U0 + 1.10)], (-0.26, 0.26), I, 0.05, 2)
    n.prism([(-1.13, U0 + 1.11), (-1.02, U0 + 1.11), (-1.05, U0 + 1.32), (-1.14, U0 + 1.32)], (-0.14, 0.14), I, 0.04, 2)
    for l in (-0.40, 0.40):
        n.box((-0.96, -0.30), (l - 0.075, l + 0.075), (U0 + 0.03, U0 + 0.60), I, 0.025)
        n.cyl((-0.38, l, U0 + 0.58), (-0.34, l, U0 + 0.74), 0.014, S, 6)
        n.cyl((-0.345, l, U0 + 0.72), (-0.325, l, U0 + 0.85), 0.032, "rubber", 8, bevel=0.008)
    n.cyl((-0.52, -0.42, U0 + 0.58), (-0.50, -0.42, U0 + 0.70), 0.012, S, 6)
    n.cyl((-0.50, -0.42, U0 + 0.69), (-0.49, -0.42, U0 + 0.76), 0.022, "rubber", 8, bevel=0.006)
    n.prism([(0.08, U0 + 0.03), (0.24, U0 + 0.03), (0.24, U0 + 0.62), (0.10, U0 + 0.52)], (-0.34, 0.34), I, 0.03)
    for l in (-0.14, 0.14):
        n.box((-0.06, 0.10), (l - 0.06, l + 0.06), (U0 + 0.10, U0 + 0.12), "rubber", 0.006)
    n.box((0.10, 0.14), (-0.62 + 0.20, -0.20), (U0 + 0.60, U0 + 0.80), "rubber", 0.012)
    C = (-0.5, 0.0, U0)
    cab = node("Cabin", p.mesh("Cabin", C), body, C)
    node("CabinGlass", g.mesh("CabinGlass", C), cab, C, C)
    node("CabinInterior", n.mesh("CabinInterior", C), cab, C, C)
    for name, s in SIDES:  # each door on its hinges at the rear edge
        d, dg = part(), part()
        w = D1 - D0 - 0.012
        o, x = ((D1 - 0.006, L + 0.010, U0 + 0.012), (-1, 0, 0)) if s > 0 else ((D0 + 0.006, -L - 0.010, U0 + 0.012), (1, 0, 0))
        d.wall(o, x, (0, 0, 1), (w, H - 0.088), [(0.07, 0.12, w - 0.07, 0.58), (0.07, 0.68, w - 0.07, H - 0.16)], K, 0.05, 0.026, glass_part=dg)
        d.box((D1 - 0.13, D1 - 0.05), both(L + 0.008, L + 0.045, s), (U0 + 0.605, U0 + 0.645), S, 0.008)
        for u in (0.16, 0.75, 1.32):
            d.cyl((D0 + 0.004, (L + 0.022) * s, U0 + u), (D0 + 0.004, (L + 0.022) * s, U0 + u + 0.12), 0.019, K, 8)
        HINGE = (D0, L * s, U0)
        door = node(name + "Door", d.mesh(name + "Door", HINGE), cab, HINGE, C)
        node(name + "DoorGlass", dg.mesh(name + "DoorGlass", HINGE), door, HINGE, HINGE)
    return cab


# ================================================================== blade
BLADE_HW, BLADE_H, WING = 2.47, 2.12, 1.45            # half width, height, where the wings start
MOLD = spline([(4.36, 0.05), (4.13, 0.34), (3.98, 0.72), (3.93, 1.12), (3.98, 1.52), (4.09, 1.88), (4.20, 2.17)], 2)  # its face, bottom up
STATIONS = [0.0, 0.5, 1.0, 1.32, 1.45, 1.60, 1.80, 2.0, 2.23, BLADE_HW]


def wing(l, s):
    """How far the wings stand forward of the middle, s = 0 at the foot .. 1 at the top."""
    a = max(0.0, (abs(l) - WING + 0.10) / (BLADE_HW - WING + 0.10))
    return a ** 1.2 * (0.80 - 0.56 * s)


def mold(l, s, off=0.0):
    """A point (f, l, u) on the blade's face, moved back by off."""
    x = min(max(s, 0), 1) * (len(MOLD) - 1)
    i = min(int(x), len(MOLD) - 2)
    a, b = MOLD[i], MOLD[i + 1]
    d = math.dist(a, b)
    t = x - i
    n = (-(b[1] - a[1]) / d, (b[0] - a[0]) / d)
    top = 0.10 * max(0.0, (abs(l) - 1.75) / (BLADE_HW - 1.75)) * max(0.0, (s - 0.6) / 0.4)   # the corners stand a little higher
    return (a[0] + (b[0] - a[0]) * t + wing(l, s) + n[0] * off, l, a[1] + (b[1] - a[1]) * t + n[1] * off + top)


def s_at(u):
    i = next((i for i, m in enumerate(MOLD) if m[1] >= u), len(MOLD) - 1)
    i = max(i, 1)
    return (i - 1 + (u - MOLD[i - 1][1]) / (MOLD[i][1] - MOLD[i - 1][1])) / (len(MOLD) - 1)


def back_of(l, u, half=0.0):
    """How far forward something behind the face may reach at height u, over l +- half."""
    return min(mold(x, s_at(u), 0.050)[0] for x in (max(0.0, abs(l) - half), abs(l) + half))


def sheet(p, ls, ss, thick, front, rear):
    """The rolled face: a closed plate over the stations ls and the heights ss."""
    t = bmesh.new()
    A = [[t.verts.new(P(*mold(l, s))) for s in ss] for l in ls]
    C = [[t.verts.new(P(*mold(l, s, thick))) for s in ss] for l in ls]
    m, n = len(ls), len(ss)
    faces = []
    for i in range(m - 1):
        for j in range(n - 1):
            faces.append(t.faces.new((A[i][j], A[i + 1][j], A[i + 1][j + 1], A[i][j + 1])))
            t.faces.new((C[i][j], C[i][j + 1], C[i + 1][j + 1], C[i + 1][j]))
    for i in range(m - 1):
        for j in (0, n - 1):
            t.faces.new((A[i][j], A[i + 1][j], C[i + 1][j], C[i][j]))
    for i in (0, m - 1):
        for j in range(n - 1):
            t.faces.new((A[i][j], A[i][j + 1], C[i][j + 1], C[i][j]))
    bmesh.ops.recalc_face_normals(t, faces=t.faces)
    for f in t.faces:
        f.material_index = p.mats.index[rear]
    for f in faces:
        f.material_index = p.mats.index[front]
    me = bpy.data.meshes.new("tmp")
    t.to_mesh(me)
    t.free()
    p.bm.from_mesh(me)
    bpy.data.meshes.remove(me)


def build_blade(front):
    lift = node("BladeMounts", None, front, (TRUNNION[0], 0, TRUNNION[2]))   # turns with the lift
    O = (PIN[0], 0.0, PIN[2])
    p = part()
    ls = [-l for l in STATIONS[:0:-1]] + STATIONS
    sheet(p, ls, [k / (len(MOLD) - 1) for k in range(len(MOLD))], 0.055, B, W_)
    # a rolled lip along the top
    lip = [mold(l, 1.0, 0.03) for l in ls]
    p.tube([(f - 0.005, l, u + 0.005) for f, l, u in lip], 0.045, W_, 8, 0)
    # side plates: tall at the back, running forward to the corner bits
    for _, s in SIDES:
        edge = [(5.20, 0.06), (5.12, 0.42), (4.60, 2.10), (4.49, 2.31), (4.36, 2.31), (4.12, 2.10), (3.98, 1.62), (3.92, 1.10), (3.98, 0.60), (4.16, 0.16), (4.30, 0.06)]
        p.prism(edge, both(BLADE_HW - 0.015, BLADE_HW + 0.055, s), W_, 0.014)
        p.prism([(5.06, 0.46), (5.16, 0.46), (4.655, 2.11), (4.54, 2.33), (4.44, 2.31), (4.54, 2.08)], both(BLADE_HW - 0.045, BLADE_HW + 0.085, s), W_, 0.010)  # its front edge, doubled
        p.prism([(4.10, 0.24), (4.94, 0.24), (4.84, 0.62), (4.08, 0.62)], both(BLADE_HW + 0.045, BLADE_HW + 0.078, s), W_, 0.010)
        bolts(p, [(f, (BLADE_HW + 0.078) * s, u) for f in (4.20, 4.50, 4.80) for u in (0.32, 0.54)], (0, s, 0), r=0.024, h=0.018)
    # the back: two box beams across, standing ribs between them
    def beam(u0, u1, depth):
        t = [-BLADE_HW + 0.03] + [l for l in ls if abs(l) < 2.4] + [BLADE_HW - 0.03]
        for a, b in zip(t, t[1:]):
            q = [[(back_of(l, u0), l, u0), (back_of(l, (u0 + u1) / 2), l, (u0 + u1) / 2), (back_of(l, u1), l, u1), (back_of(l, (u0 + u1) / 2) - depth, l, u1 - 0.03), (back_of(l, (u0 + u1) / 2) - depth, l, u0 + 0.03)] for l in (a, b)]
            p.loft(q[0], q[1], W_, 0)
    beam(0.20, 0.50, 0.17)
    beam(1.72, 1.94, 0.13)
    for l in (0.0, 0.52, 1.44, 2.24):
        for s in ((1,) if l == 0 else (1, -1)):
            us = [0.46, 0.75, 1.05, 1.35, 1.60, 1.78]
            p.prism([(back_of(l, u, 0.04), u) for u in us] + [(back_of(l, u) - 0.15, u) for u in (1.74, 1.10, 0.48)], both(l - 0.03, l + 0.03, s) if l else (-0.03, 0.03), W_, 0.008)
    # lugs: the push arm's ball joint at the foot, the tilt cylinder above it, the lift cylinder nearer the middle
    def lugs(q, half, w, r, up, down, mat=W_):
        for s in (1, -1):
            for k in (-1, 1):
                l = q[1] + k * half
                e = both(l, l + k * w, s) if k > 0 else both(l - w, l, s)
                p.prism(hull2([(back_of(l, q[2] + up, w) - 0.012, q[2] + up), (back_of(l, q[2] - down, w) - 0.012, q[2] - down)] + disc((q[0], q[2]), r, 16)), e, mat, 0.010)
            p.cyl((q[0], (q[1] - half - w - 0.02) * s, q[2]), (q[0], (q[1] + half + w + 0.02) * s, q[2]), r * 0.52, S, 18, bevel=0.008)
            for k in (-1, 1):
                l = q[1] + k * (half + w)
                p.cyl((q[0], (l - 0.002 * k) * s, q[2]), (q[0], (l + 0.032 * k) * s, q[2]), r * 0.74, K, 18, bevel=0.008)
    lugs(PIN, 0.165, 0.06, 0.185, 0.24, 0.30)
    lugs(TILT_CYL[1], 0.120, 0.045, 0.120, 0.20, 0.20)
    lugs(LIFT_CYL[1], 0.120, 0.050, 0.135, 0.26, 0.26)
    blade = node("BladeBody", p.mesh("BladeBody", O), lift, O, (TRUNNION[0], 0, TRUNNION[2]))
    blade.rotation_mode = "YXZ"   # tilt first, about the machine's length, then pitch: the game's order

    # ---- the cutting edge: bolted sections along the foot, a heavier bit at each corner
    a, b = MOLD[0], MOLD[1]
    d = math.dist(a, b)
    tu, no = ((b[0] - a[0]) / d, (b[1] - a[1]) / d), ((b[1] - a[1]) / d, -(b[0] - a[0]) / d)   # up the face, out of it
    def plate(k, l0, l1, lo, hi, th, chamfer=0.05, holes=0, tip=0.0):
        """One section between l0 and l1: from lo under the face's foot to hi up it."""
        q = []
        for l, x in ((l0, 0.0), (l1, tip)):
            w = wing(l, 0.05)
            at = lambda y, z: (a[0] + w + tu[0] * y + no[0] * z, l, a[1] + tu[1] * y + no[1] * z)
            q.append([at(-lo - x, 0.004), at(-lo - x + chamfer, th), at(hi, th), at(hi, -0.006), at(0, -0.010)])
        k.loft(q[0], q[1], S, 0.006)
        m = (wing(l0, 0.05), wing(l1, 0.05))
        dl = Vector((m[1] - m[0], l1 - l0)).normalized()
        out = (no[0] * abs(dl.y), -dl.x * no[0] * (1 if l1 > l0 else -1), no[1])
        for i in range(holes):
            t = (i + 0.5) / holes
            for y in (hi - 0.075,):
                w = m[0] + (m[1] - m[0]) * t
                k.bolt((a[0] + w + tu[0] * y + no[0] * th, l0 + (l1 - l0) * t, a[1] + tu[1] * y + no[1] * th), out, r=0.026, h=0.014, mat="track_steel")
    e = part()
    n = 5
    for i in range(n):
        l0, l1 = -1.35 + 2.70 * i / n, -1.35 + 2.70 * (i + 1) / n
        plate(e, l0 + 0.006, l1 - 0.006, 0.035, 0.30, 0.045, holes=5)
    for s in (1, -1):
        x = sorted((1.356 * s, 2.02 * s))
        mid = (x[0] + x[1]) / 2
        plate(e, x[0], mid, 0.035, 0.30, 0.045, holes=3)
        plate(e, mid, x[1], 0.035, 0.30, 0.045, holes=3)
    for l in [-1.35 + 2.70 * i / n for i in range(n + 1)]:   # wear bars over the joints
        plate(e, l - 0.055, l + 0.055, 0.045, 0.24, 0.075)
    node("CuttingEdge", e.mesh("CuttingEdge", O), blade, O, O)
    for name, s in SIDES:
        c = part()
        x = (2.028 * s, (BLADE_HW + 0.075) * s)
        plate(c, *x, 0.040, 0.40, 0.075, 0.07, holes=3, tip=0.015)
        c.prism([(4.86, 0.03), (5.27, 0.012), (5.20, 0.32), (4.90, 0.40)], both(BLADE_HW + 0.050, BLADE_HW + 0.105, s), S, 0.010)
        bolts(c, [(5.02, (BLADE_HW + 0.105) * s, 0.14), (5.04, (BLADE_HW + 0.105) * s, 0.28)], (0, s, 0), r=0.024, mat="track_steel")
        at = (5.05, BLADE_HW * s, 0.10)
        node(f"CornerBit{name}", c.mesh(f"CornerBit{name}", at), blade, at, O)

    # ---- the push arms: each on its own trunnion, following the blade's foot
    dist = math.dist((TRUNNION[0], TRUNNION[2]), (PIN[0], PIN[2]))
    k = part()
    k.sweep([(0.10, 0.0), (0.55, 0.0), (1.6, 0.02), (2.9, 0.02), (dist - 0.62, 0.0), (dist - 0.30, 0.0)], [0.30, 0.42, 0.46, 0.44, 0.40, 0.30], (-0.115, 0.115), W_, 0.022)
    k.sweep([(0.70, 0.0), (1.6, 0.02), (2.9, 0.02), (dist - 0.80, 0.0)], [0.26, 0.29, 0.28, 0.24], (-0.132, 0.132), W_, 0.010)
    k.cyl((0, -0.145, 0), (0, 0.145, 0), 0.245, W_, 28, bevel=0.02)
    k.cyl((dist, -0.150, 0), (dist, 0.150, 0), 0.170, W_, 24, bevel=0.018)
    k.prism([(dist - 0.40, -0.13), (dist - 0.05, -0.14), (dist - 0.05, 0.14), (dist - 0.40, 0.13)], (-0.10, 0.10), W_, 0.02)
    # the tilt cylinder's seat on it, a grab handle, wear pads
    T = TILT_CYL[0]
    ang = math.atan2(PIN[2] - TRUNNION[2], PIN[0] - TRUNNION[0])
    df, du = T[0] - TRUNNION[0], T[2] - TRUNNION[2]
    ty, tz = df * math.cos(ang) + du * math.sin(ang), -df * math.sin(ang) + du * math.cos(ang)
    for s in (-1, 1):
        k.prism(hull2([(ty - 0.30, 0.20), (ty + 0.20, 0.20)] + disc((ty, tz), 0.125, 16)), both(0.118, 0.165, s), W_, 0.010)
        k.cyl((ty, 0.160 * s, tz), (ty, 0.190 * s, tz), 0.085, K, 18, bevel=0.008)
    k.cyl((ty, -0.17, tz), (ty, 0.17, tz), 0.062, S, 16)
    bolts(k, [(0.13 * math.cos(q), y, 0.13 * math.sin(q)) for q in (0.8, 2.3, 3.9, 5.4) for y in (0.145,)], (0, 1, 0), r=0.02)
    mesh = k.mesh("PushArm")
    for name, s in SIDES:
        at = (TRUNNION[0], TRUNNION[1] * s, TRUNNION[2])
        o = node(name + "PushArm", mesh, lift, at, (TRUNNION[0], 0, TRUNNION[2]))
        end = node(name + "BladePin", None, blade, (PIN[0], PIN[1] * s, PIN[2]), O)
        aim(o, end, "TRACK_NEGATIVE_Y")
    return lift, blade


def aim(ob, target, axis):
    k = ob.constraints.new("DAMPED_TRACK")
    k.target, k.track_axis = target, axis


# ================================================================== cylinders: a barrel and a rod, each aiming at the other's eye
def build_cylinder(name, a, parent_a, pa, b, parent_b, pb, r, below, w, above=0.0, sides=SIDES, rod_len=None, w2=None):
    """Barrel eye (or trunnion, with `above` of the barrel behind it) at a, rod eye at b; `below`: the barrel from its eye on.
    w: half width of the eyes. rod_len: from the rod's eye to its piston."""
    w2 = w2 or w
    c = part()
    if above:
        c.cyl((-above, 0, 0), (below, 0, 0), r, K, 24, bevel=0.010)
        c.cyl((-above - 0.045, 0, 0), (-above + 0.06, 0, 0), r * 1.15, K, 24, bevel=0.015)
        c.box((-0.11, 0.11), (-r * 1.12, r * 1.12), (-r * 1.12, r * 1.12), K, 0.02)
        c.cyl((0, -w, 0), (0, w, 0), 0.075, S, 16, bevel=0.008)
        c.box((-above - 0.13, -above - 0.03), (-r * 0.75, r * 0.75), (-r * 0.75, r * 0.75), K, 0.02)
        f0 = -above + 0.10
    else:
        c.cyl((0, -w, 0), (0, w, 0), r * 1.15, K, 20, bevel=0.008)
        c.cyl((r * 0.6, 0, 0), (below, 0, 0), r, K, 24, bevel=0.008)
        f0 = r * 2.2
    c.cyl((below - 0.13, 0, 0), (below + 0.02, 0, 0), r * 1.16, K, 24, bevel=0.012)
    bolts(c, [(below + 0.02, r * 0.92 * math.cos(q), r * 0.92 * math.sin(q)) for q in (2 * math.pi * k / 8 + 0.2 for k in range(8))], (1, 0, 0), r=0.013, h=0.012)
    for f in (f0, below - 0.20):   # its oil pipe
        c.box((f - 0.04, f + 0.04), (-0.04, 0.04), (r * 0.85, r + 0.045), S, 0.006)
    c.tube([(f0, 0, r + 0.035), (f0 + 0.08, 0, r + 0.058), (below - 0.28, 0, r + 0.058), (below - 0.20, 0, r + 0.035)], 0.018, S, 7, 0)
    rod_len = rod_len or below - 0.05
    rod = part()
    rod.cyl((0, -w2, 0), (0, w2, 0), r * 0.98, K, 20, bevel=0.008)
    rod.cyl((-r * 0.6, 0, 0), (-r * 1.45, 0, 0), r * 0.80, K, 18, bevel=0.01)
    rod.cyl((-r * 1.35, 0, 0), (-rod_len, 0, 0), r * 0.60, "chrome", 20)
    meshes = c.mesh(name + "Cylinder"), rod.mesh(name + "Rod")
    for side, s in sides:
        A, Bq = (a[0], a[1] * s, a[2]), (b[0], b[1] * s, b[2])
        n = lambda x: f"{side}{name}{x}"
        pa_, pa_o = parent_a(side) if callable(parent_a) else (parent_a, pa)
        ea = node(n("CylinderBase"), None, pa_, A, pa_o)
        eb = node(n("RodEnd"), None, parent_b, Bq, pb)
        cyl = node(n("Cylinder"), meshes[0], pa_, A, pa_o)
        r_ = node(n("Rod"), meshes[1], parent_b, Bq, pb)
        aim(cyl, eb, "TRACK_NEGATIVE_Y")
        aim(r_, ea, "TRACK_Y")
        CYLINDERS[n("Cylinder")] = {"rod": n("Rod"), "base": ea.name, "end": eb.name, "barrel": below, "above": above, "rod_length": round(rod_len, 3)}


# ================================================================== ripper
def build_ripper(rear):
    A0 = (RIP_A[0], 0, RIP_A[2])
    p = part()
    ang = math.radians(RIP_REST)
    e = (-math.cos(ang), math.sin(ang))
    along = lambda t, h=0.0: (RIP_A[0] + e[0] * t + e[1] * h, RIP_A[2] + e[1] * t - e[0] * h)
    for _, s in SIDES:
        l = RIP_A[1] * s
        p.sweep([along(0.05), along(0.35, 0.02), along(0.8, 0.03), along(1.25, 0.02), along(RIP_LEN - 0.05)], [0.24, 0.34, 0.38, 0.34, 0.24], (l - 0.095, l + 0.095), W_, 0.018)
        p.cyl((RIP_A[0], l - 0.115, RIP_A[2]), (RIP_A[0], l + 0.115, RIP_A[2]), 0.165, W_, 24, bevel=0.014)
        p.cyl((RIP_B[0], l - 0.110, RIP_B[2]), (RIP_B[0], l + 0.110, RIP_B[2]), 0.165, W_, 24, bevel=0.014)
    c = along(0.62)
    p.box((c[0] - 0.10, c[0] + 0.10), (-0.56, 0.56), (c[1] - 0.10, c[1] + 0.10), W_, 0.02)
    arms = node("RipperArms", p.mesh("RipperArms", A0), rear, A0)

    # ---- the frame: a heavy beam with the shanks' pockets and the cylinders' lugs
    q = part()
    B0 = (RIP_B[0], 0, RIP_B[2])
    f, u = RIP_B[0], RIP_B[2]
    q.box((f - 0.50, f - 0.19), (-1.24, 1.24), (u - 0.24, u + 0.24), W_, 0.03, 2)
    for s in (-1, 1):
        q.box((f - 0.52, f - 0.17), both(1.225, 1.265, s), (u - 0.26, u + 0.26), W_, 0.012)
    for x in SHANKS:   # pockets behind the beam
        for k in (-1, 1):
            q.box((f - 0.94, f - 0.47), tuple(sorted((x + k * 0.072, x + k * 0.125))), (u - 0.27, u + 0.29), W_, 0.014)
        q.box((f - 0.965, f - 0.90), (x - 0.135, x + 0.135), (u - 0.25, u + 0.27), W_, 0.014)
        q.cyl((f - 0.70, x - 0.150, u + 0.10), (f - 0.70, x + 0.150, u + 0.10), 0.048, S, 14, bevel=0.006)
    for _, s in SIDES:
        for a, b in ((0.112, 0.160), (-0.160, -0.112)):   # round the arms' ends
            q.prism(hull2([(f - 0.25, u - 0.20), (f - 0.25, u + 0.20)] + disc((f, u), 0.165, 14)), both(RIP_A[1] + a, RIP_A[1] + b, s) if s > 0 else tuple(sorted((-(RIP_A[1] + a), -(RIP_A[1] + b)))), W_, 0.010)
        q.cyl((f, (RIP_A[1] - 0.18) * s, u), (f, (RIP_LIFT[0][1] + 0.105) * s, u), 0.075, S, 16, bevel=0.008)
        t = RIP_TILT[1]
        for k in (-1, 1):
            l = t[1] + k * 0.100
            q.prism(hull2([(f - 0.46, u + 0.20), (f - 0.20, u + 0.20)] + disc((t[0], t[2]), 0.115, 14)), both(l, l + k * 0.045, s) if k > 0 else both(l - 0.045, l, s), W_, 0.010)
        q.cyl((t[0], (t[1] - 0.17) * s, t[2]), (t[0], (t[1] + 0.17) * s, t[2]), 0.055, S, 14, bevel=0.006)
    frame = node("RipperFrame", q.mesh("RipperFrame", B0), arms, B0, A0)
    frame["tilt"] = 0.0
    frame.id_properties_ui("tilt").update(min=RANGE["ripper_tilt"][0], max=RANGE["ripper_tilt"][1], description="degrees; the shanks' tips forward")
    d = frame.driver_add("rotation_euler", 0).driver   # the frame keeps its attitude while the arms swing
    d.type = "SCRIPTED"
    for n, ob, path in (("a", arms, "rotation_euler[0]"), ("t", frame, '["tilt"]')):
        v = d.variables.new()
        v.name, v.type = n, "SINGLE_PROP"
        v.targets[0].id, v.targets[0].data_path = ob, path
    d.expression = "t*0.0174532925-a"

    # ---- shanks and their teeth: three alike, each to be taken off (hide the outer two for deep single-shank work)
    SF = f - 0.70
    line = spline([(SF, u + 0.42), (SF, u + 0.05), (SF - 0.01, u - 0.35), (SF + 0.02, u - 0.75), (SF + 0.13, u - 1.08), (SF + 0.30, u - 1.32)], 3)
    h = [0.34 - 0.16 * max(0.0, (i / (len(line) - 1) - 0.45) / 0.55) ** 1.4 for i in range(len(line))]
    top = (SF, 0.0, u + 0.10)
    k = part()
    k.sweep(line, h, (-0.060, 0.060), W_, 0.016)
    for z in (0.32, -0.08):
        k.cyl((SF, -0.064, u + z), (SF, 0.064, u + z), 0.050, K, 14)
    shank = k.mesh("RipperShank", (SF, 0.0, u + 0.10))
    (f0, u0), (f1, u1) = line[-2], line[-1]
    TT = (f1, 0.0, u1)
    dv = Vector((f1 - f0, u1 - u0)).normalized()
    nv = Vector((-dv.y, dv.x))
    pt = lambda y, z: (f1 + dv.x * y + nv.x * z, u1 + dv.y * y + nv.y * z)
    tip = Vector((RIP_TIP[0] - f1, RIP_TIP[2] - u1))
    t = part()
    t.prism([pt(-0.16, -0.115), pt(-0.16, 0.115), pt(0.05, 0.100), (RIP_TIP[0] + 0.012, RIP_TIP[2] + 0.012), (RIP_TIP[0] - 0.012, RIP_TIP[2] - 0.0), pt(0.05, -0.100)], (-0.078, 0.078), S, 0.012)
    t.cyl((*(lambda c: (c[0], -0.088, c[1]))(pt(-0.06, 0)),), (*(lambda c: (c[0], 0.088, c[1]))(pt(-0.06, 0)),), 0.026, "track_steel", 12)
    # the shank's front guard
    gp = [line[i] for i in (9, 11, 13)]
    t.sweep([(a[0] + 0.105, a[1] + 0.03) for a in gp], [0.075, 0.075, 0.06], (-0.070, 0.070), S, 0.010)
    tooth = t.mesh("RipperTooth", TT)
    for i, x in enumerate(SHANKS):
        o = node(f"RipperShank_{i + 1}", shank, frame, (top[0], x, top[2]), B0)
        node(f"RipperTooth_{i + 1}", tooth, o, (TT[0], x, TT[2]), (top[0], x, top[2]))
    return arms, frame


# ================================================================== collision: simple convex solids, apart from the visual meshes
def collision_solids():
    """(name, the object it moves with, hull points (f, l, u))."""
    out = []
    box = lambda f, l, u: [(a, b, c) for a in f for b in l for c in u]
    for n, s in SIDES:
        pr = hull2([(f, u) for f, u in BELT.pts[::12]])
        mid = (0.0, 0.85)
        pr = [(mid[0] + (f - mid[0]) * 1.05, max(0.02, mid[1] + (u - mid[1]) * 1.16)) for f, u in pr]
        out.append((n + "Track", "Undercarriage", [(f, (TRACK_L + k * SHOE_W / 2) * s, u) for f, u in pr[::2] for k in (-1, 1)]))
        out.append((n + "PushArm", n + "PushArm", [(TRUNNION[0] + f, TRUNNION[1] * s + l, TRUNNION[2] + u) for f in (-0.24, 5.02) for l in (-0.15, 0.15) for u in (-0.23, 0.25)]))
        out.append((n + "Fender", "MainBody", [(f, l * s, u) for f, u in ((-2.52, 2.30), (-2.52, 2.60), (0.30, 2.60), (1.30, 2.00), (1.30, 1.82), (0.0, 2.14)) for l in (0.77, 1.70)]))
    out.append(("Belly", "Undercarriage", box((-2.92, 2.60), (-0.86, 0.86), (0.56, 1.32))))
    out.append(("Hood", "MainBody", [(f, l, u) for f, u in ((0.30, 1.22), (2.60, 1.22), (2.60, 2.78), (0.30, 2.95)) for l in (-0.88, 0.88)]))
    out.append(("Case", "Counterweight", box((-3.05, -0.30), (-0.90, 0.90), (1.30, 2.45))))
    out.append(("Tank", "MainBody", box((-2.50, -1.40), (-0.82, 0.82), (2.40, 3.02))))
    out.append(("Cabin", "Cabin", [(f, l, u) for u in (2.40, 4.20) for f, l in ((-1.44, -0.84), (-1.44, 0.84), (0.0, 0.84), (0.42, 0.58), (0.42, -0.58), (0.0, -0.84))]))
    # the blade is hollow in front: five upright slabs round its curve and the two side plates, so that it can hold things
    for i, (a, b) in enumerate(((-1.45, -0.45), (-0.45, 0.45), (0.45, 1.45), (1.45, 2.0), (2.0, BLADE_HW), (-2.0, -1.45), (-BLADE_HW, -2.0))):
        for j, (x, y) in enumerate(((0.0, 0.34), (0.34, 0.68), (0.68, 1.0))):
            out.append((f"Blade_{i + 1}{'abc'[j]}", "BladeBody", [mold(l, s, o) for l in (a, b) for s in (x, y) for o in (0.0, 0.14)]))
    side = [(5.24, 0.03), (5.12, 0.42), (4.49, 2.32), (4.36, 2.32), (3.98, 1.62), (3.92, 1.10), (4.16, 0.16)]
    for n, s in SIDES:
        out.append((f"Blade_Side{n}", "BladeBody", [(f, l * s, u) for f, u in side for l in (BLADE_HW - 0.02, BLADE_HW + 0.07)]))
    f, u = RIP_B[0], RIP_B[2]
    out.append(("RipperFrame", "RipperFrame", box((f - 0.96, f - 0.17), (-1.27, 1.27), (u - 0.27, u + 0.29))))
    for i, x in enumerate(SHANKS):
        out.append((f"RipperShank_{i + 1}", "RipperFrame", [(a, l, b) for a, b in ((f - 0.90, u + 0.40), (f - 0.50, u + 0.40), (f - 0.88, u - 0.60), (f - 0.50, u - 0.60), (f - 0.68, u - 1.10), RIP_TIP[::2]) for l in (x - 0.07, x + 0.07)]))
    return out


def build_collision():
    """The solids as wire-drawn objects in their own collection, following their parts; not in the .glb (the game makes its
    colliders from shapes, not from drawn meshes): their points are in the .json."""
    col = bpy.data.collections.new("Collision")
    scene.collection.children.link(col)
    bpy.context.view_layer.update()
    rec = []
    for name, part_, pts in collision_solids():
        o = bpy.data.objects[part_].matrix_world.translation
        PIV = (-o.y, o.x, o.z)
        bm = bmesh.new()
        vs = [bm.verts.new(P(*x) - P(*PIV)) for x in pts]
        bmesh.ops.convex_hull(bm, input=vs)
        bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
        bmesh.ops.dissolve_limit(bm, angle_limit=math.radians(1), verts=bm.verts, edges=bm.edges)
        me = bpy.data.meshes.new("COL_" + name)
        bm.to_mesh(me)
        vol = bm.calc_volume()
        bm.free()
        ob = node("COL_" + name, me, bpy.data.objects[part_], PIV, PIV, col)
        ob.display_type, ob.hide_render, ob.show_in_front = "WIRE", True, True
        rec.append({"name": "COL_" + name, "node": part_, "shape": "convex_hull", "points": [[round(v.co.x, 4), round(v.co.z, 4), round(-v.co.y, 4)] for v in me.vertices], "volume": round(abs(vol), 3)})
    return rec


# ================================================================== poses, clips, checks
def set_pose(lift=0.0, pitch=0.0, tilt=0.0, ripper=RIP_REST, ripper_tilt=0.0):
    """Joint angles in degrees; the defaults: as modelled."""
    ob = bpy.data.objects
    ob["BladeMounts"].rotation_euler.x = -math.radians(lift)
    ob["BladeBody"].rotation_euler.x = math.radians(pitch)
    ob["BladeBody"].rotation_euler.y = -math.radians(tilt)
    ob["RipperArms"].rotation_euler.x = math.radians(ripper - RIP_REST)
    ob["RipperFrame"]["tilt"] = float(ripper_tilt)
    ob["RipperFrame"].update_tag()
    ob["RipperArms"].update_tag()
    bpy.context.view_layer.update()
    return bpy.context.evaluated_depsgraph_get()


TRACK_PERIOD, TRACK_FRAMES = 3, 24
TRUTH = {}  # (clip, frame) -> where each moving part is, with the constraints: verify() holds the .glb's clips to it


def animate():
    ob = bpy.data.objects
    pitch_ = BELT.length / SHOES
    for n, s in SIDES:  # each track on its own: three shoes on, then the same again
        c = n.lower() + "_track_forward"
        for i in range(SHOES):
            locs, rots, last = [], [], None
            for fr in range(0, TRACK_FRAMES + 1, 2):
                (f, u), a = BELT.link(i, SHOES, -TRACK_PERIOD * fr / TRACK_FRAMES)  # driving forward the upper run goes forward
                r = math.pi - a
                if last is not None:
                    r += round((last - r) / (2 * math.pi)) * 2 * math.pi
                last = r
                locs.append((fr, P(f, 0, u)))
                rots.append((fr, (r, 0, 0)))
            clip(ob[f"{n}Shoe_{i:02d}"], c, location=locs, rotation_euler=rots)
        d = TRACK_PERIOD * pitch_
        for w, r in WHEELS(n):
            z = ob[w].rotation_euler.z
            sg = 1 if s > 0 else -1  # the right side's wheels are turned round
            clip(ob[w], c, rotation_euler=[(fr, (sg * d / r * fr / TRACK_FRAMES, 0, z)) for fr in range(0, TRACK_FRAMES + 1, 4)])
    # the joints; the arms and cylinders that follow are baked in, for viewers without constraints
    follow = {"blade": ["LeftPushArm", "RightPushArm"] + [s + k + e for s, _ in SIDES for k in ("Lift", "Tilt") for e in ("Cylinder", "Rod")],
              "ripper": [s + k + e for s, _ in SIDES for k in ("RipperLift", "RipperTilt") for e in ("Cylinder", "Rod")]}
    lo, hi = RANGE["lift"]
    r0, r1 = RANGE["ripper"]
    CL = {"blade_lift": ("blade", ["BladeMounts"], [(0, {}), (30, {"lift": hi}), (78, {"lift": lo}), (96, {})]),
          "blade_tilt": ("blade", ["BladeBody"], [(0, {}), (24, {"tilt": RANGE["tilt"][1]}), (72, {"tilt": RANGE["tilt"][0]}), (96, {})]),
          "blade_pitch": ("blade", ["BladeBody"], [(0, {}), (24, {"pitch": RANGE["pitch"][1]}), (72, {"pitch": RANGE["pitch"][0]}), (96, {})]),
          "ripper_dig": ("ripper", ["RipperArms", "RipperFrame"], [(0, {}), (48, {"ripper": r0}), (72, {"ripper": r0, "ripper_tilt": RANGE["ripper_tilt"][1]}), (96, {"ripper": r0}), (144, {})])}
    late = []
    base = {"lift": 0.0, "pitch": 0.0, "tilt": 0.0, "ripper": RIP_REST, "ripper_tilt": 0.0}
    done = {}
    for name, (grp, joints, poses) in CL.items():
        keys = {n: [] for n in joints + follow[grp]}
        for fr in range(0, poses[-1][0] + 1, 2):
            a, b = next((x, y) for x, y in zip(poses, poses[1:]) if x[0] <= fr <= y[0])
            t = (fr - a[0]) / (b[0] - a[0])
            t = t * t * (3 - 2 * t)
            A, B_ = {**base, **a[1]}, {**base, **b[1]}
            dg = set_pose(**{k: A[k] + (B_[k] - A[k]) * t for k in base})
            for n in keys:
                e = ob[n].evaluated_get(dg)
                m = e.parent.matrix_world.inverted() @ e.matrix_world
                last = keys[n][-1:] and Euler(keys[n][-1][1], ob[n].rotation_mode)
                keys[n].append((fr, tuple(m.to_euler(ob[n].rotation_mode, last) if last else m.to_euler(ob[n].rotation_mode))))
            TRUTH[name, fr] = {n: ob[n].evaluated_get(dg).matrix_world.copy() for n in keys}
        done[name] = keys
    set_pose()
    for name, keys in done.items():
        for n, k in keys.items():
            if n == "RipperFrame":
                late.append((name, k))  # driven: written for the export only
            else:
                clip(ob[n], name, rotation_euler=k)
    return late


WHEELS = lambda n: [(n + "Sprocket", R_SPROCKET), (n + "FrontIdler", R_IDLER), (n + "RearIdler", R_IDLER)] + [(f"{n}Roller_{i + 1}", R_ROLLER) for i in range(len(ROLLERS))] + [(f"{n}Carrier_{i + 1}", R_CARRIER) for i in range(len(CARRIERS))]


def stash(ob, clip, keep):
    ad = ob.animation_data
    for layer in ad.action.layers:
        for strip in layer.strips:
            for bag in strip.channelbags:
                for fc in bag.fcurves:
                    for k in fc.keyframe_points:
                        k.interpolation = "LINEAR"
    t = ad.nla_tracks.new()
    t.name = clip
    t.strips.new(clip, 0, ad.action)
    ad.action = None
    for path, v in keep.items():
        setattr(ob, path, v)


def clip(ob, name, **paths):
    keep = {p: getattr(ob, p).copy() for p in paths}
    ob.animation_data_create()
    ob.animation_data.action = bpy.data.actions.new(f"{name}:{ob.name}")
    for path, keys in paths.items():
        for fr, v in keys:
            setattr(ob, path, v)
            ob.keyframe_insert(path, frame=fr)
    stash(ob, name, keep)


def coplanar(me):
    """Overlapping faces in one plane, facing the same way, in two materials: they would flicker."""
    by = {}
    for p in me.polygons:
        if p.area > 4e-4:
            n = p.normal
            by.setdefault(tuple(round(v, 2) for v in n) + (round(n.dot(p.center), 3),), []).append(p)
    def inside(pt, poly):
        c = False
        for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):
            if (y0 > pt[1]) != (y1 > pt[1]) and pt[0] < (x1 - x0) * (pt[1] - y0) / (y1 - y0) + x0:
                c = not c
        return c
    out = []
    for k, ps in by.items():
        if len({p.material_index for p in ps}) < 2:
            continue
        ax = max(range(3), key=lambda a: abs(k[a]))
        ij = [a for a in range(3) if a != ax]
        q = [(p, [(me.vertices[v].co[ij[0]], me.vertices[v].co[ij[1]]) for v in p.vertices]) for p in ps]
        for i, (a, pa) in enumerate(q):
            for b, pb in q[i + 1:]:
                if a.material_index != b.material_index and any(inside(tuple(m * f + sum(v[j] for v in x) / len(x) * (1 - f) for j, m in enumerate(u)), y) for x, y in ((pa, pb), (pb, pa)) for u in x for f in (0.0, 0.5, 0.95)):
                    out.append((round(a.center.x, 2), round(-a.center.y, 2), round(a.center.z, 2)))
    return out


def visual():
    return [o for o in bpy.data.objects if o.name not in bpy.data.collections["Collision"].objects]


def bounds(dg, obs):
    lo, hi = np.full(3, 1e9), np.full(3, -1e9)
    for o in obs:
        if o.type == "MESH" and len(o.data.vertices):
            m = np.array(o.evaluated_get(dg).matrix_world)
            v = np.empty(len(o.data.vertices) * 3)
            o.data.vertices.foreach_get("co", v)
            v = v.reshape(-1, 3) @ m[:3, :3].T + m[:3, 3]
            lo, hi = np.minimum(lo, v.min(0)), np.maximum(hi, v.max(0))
    return lo, hi


def check():
    ob, rep = bpy.data.objects, {}
    dg = set_pose()
    lo, hi = bounds(dg, visual())
    rep["size_m"] = {"length": round(float(hi[1] - lo[1]), 2), "width": round(float(hi[0] - lo[0]), 2), "height": round(float(hi[2] - lo[2]), 2), "lowest": round(float(lo[2]), 3)}
    blo, bhi = bounds(dg, [o for o in visual() if o.name in ("BladeBody", "CuttingEdge", "CornerBitLeft", "CornerBitRight")])
    rep["blade_m"] = {"width": round(float(bhi[0] - blo[0]), 2), "height": round(float(bhi[2] - blo[2]), 2)}
    print(rep)
    assert 9 <= hi[1] - lo[1] <= 11 and 4.5 <= hi[0] - lo[0] <= 5.2 and 4.0 <= hi[2] - lo[2] <= 4.4, rep
    assert abs(lo[2]) < 0.03, rep
    # over the whole of the joints' range, together: cylinders within their stroke, eyes in line, the arms on their pins
    stroke, gap, arm = {n: [9.0, 0.0] for n in CYLINDERS}, 0.0, 0.0
    L_ARM = math.dist((TRUNNION[0], TRUNNION[2]), (PIN[0], PIN[2]))
    lin = lambda k, n: [float(v) for v in np.linspace(*RANGE[k], n)]
    grid = [dict(lift=a, pitch=b, tilt=c) for a in lin("lift", 7) for b in lin("pitch", 3) for c in lin("tilt", 5)] + [dict(ripper=a, ripper_tilt=b) for a in lin("ripper", 9) for b in lin("ripper_tilt", 3)]
    for q in grid:
        dg = set_pose(**q)
        W = lambda n: ob[n].evaluated_get(dg).matrix_world
        for n, c in CYLINDERS.items():
            A, B_ = W(c["base"]).translation, W(c["end"]).translation
            d = (B_ - A).length
            stroke[n] = [min(stroke[n][0], d), max(stroke[n][1], d)]
            for o in (n, c["rod"]):
                gap = max(gap, (W(o).to_3x3() @ Vector((0, -1, 0)) - (B_ - A).normalized()).length)
        for n, _ in SIDES:
            arm = max(arm, abs((W(n + "BladePin").translation - W(n + "PushArm").translation).length - L_ARM))
    rep["cylinders_m"] = {n: {"closed": round(a, 3), "open": round(b, 3)} for n, (a, b) in stroke.items()}
    rep["cylinder_misalignment"], rep["push_arm_play_at_full_tilt_m"] = round(gap, 5), round(arm, 4)
    print(json.dumps(rep, indent=1))
    assert gap < 2e-3 and arm < 0.03, (gap, arm)
    for n, (a, b) in stroke.items():
        c = CYLINDERS[n]
        assert b - c["rod_length"] <= c["barrel"] - 0.06, (n, "the rod leaves its barrel", b)
        assert a - c["rod_length"] >= -c["above"] - 0.02, (n, "the rod goes through its barrel's end", a)
        assert a >= c["barrel"] + 0.05, (n, "the barrel reaches the rod's eye", a)
    # nothing runs into anything at the joints' ends and between
    def tree(n):
        m = ob[n].evaluated_get(dg).matrix_world
        return BVHTree.FromPolygons([m @ v.co for v in ob[n].data.vertices], [p.vertices[:] for p in ob[n].data.polygons])
    hits = set()
    fixed = ["EngineCompartment", "MainBody", "LeftTrack", "Cabin", "Undercarriage", "Counterweight"] + [f"LeftShoe_{i:02d}" for i in range(SHOES)] + ["LeftFrontIdler", "LeftRearIdler"]
    dg = set_pose()
    F = {n: tree(n) for n in fixed}
    for q in [dict(lift=a, pitch=b, tilt=c) for a in lin("lift", 4) for b in lin("pitch", 2) for c in lin("tilt", 3)]:
        dg = set_pose(**q)
        T = {n: tree(n) for n in ("BladeBody", "CuttingEdge", "LeftPushArm", "LeftLiftCylinder", "LeftLiftRod", "LeftTiltCylinder", "LeftTiltRod")}
        w = tuple(round(v) for v in q.values())
        for n, t in T.items():
            for m, g in F.items():
                if (n, m) in (("LeftPushArm", "LeftTrack"), ("LeftLiftCylinder", "EngineCompartment")):
                    continue  # their own hinges
                if t.overlap(g):
                    hits.add((n, m, w))
        for a, b in (("LeftLiftCylinder", "BladeBody"), ("LeftTiltCylinder", "BladeBody"), ("LeftLiftCylinder", "LeftTiltCylinder"), ("LeftLiftRod", "LeftTiltCylinder"), ("LeftLiftRod", "LeftPushArm")):
            if T[a].overlap(T[b]):
                hits.add((a, b, w))
    for q in [dict(ripper=a, ripper_tilt=b) for a in lin("ripper", 5) for b in lin("ripper_tilt", 3)]:
        dg = set_pose(**q)
        T = {n: tree(n) for n in ("RipperFrame", "RipperShank_2", "LeftRipperLiftCylinder", "LeftRipperLiftRod", "LeftRipperTiltCylinder", "LeftRipperTiltRod", "RipperArms")}
        w = tuple(round(v) for v in q.values())
        for n, t in T.items():
            for m, g in F.items():
                if m == "Counterweight" and n in ("LeftRipperLiftCylinder", "LeftRipperTiltCylinder", "RipperArms"):
                    continue
                if t.overlap(g):
                    hits.add((n, m, w))
        for a, b in (("LeftRipperLiftCylinder", "RipperArms"), ("LeftRipperTiltCylinder", "RipperArms"), ("LeftRipperLiftCylinder", "LeftRipperTiltCylinder"), ("LeftRipperTiltCylinder", "RipperFrame"), ("LeftRipperLiftCylinder", "RipperFrame")):
            if T[a].overlap(T[b]):
                hits.add((a, b, w))
    rep["poses_checked_for_contact"] = 24 + 15
    if hits:
        by = {}
        for a, b, w in hits:
            by.setdefault((a, re.sub(r"_\d+", "", b)), []).append(w)
        for k, v in by.items():
            print("HIT", k, len(v), sorted(v)[:6])
        assert "--draft" in sys.argv, "parts run into each other"
    dg = set_pose(lift=RANGE["lift"][0])
    rep["blade_below_ground_m"] = round(-float(bounds(dg, [ob["CuttingEdge"]])[0][2]), 2)
    dg = set_pose(lift=RANGE["lift"][1])
    rep["blade_raised_m"] = round(float(bounds(dg, [ob["CuttingEdge"]])[0][2]), 2)
    dg = set_pose(ripper=RANGE["ripper"][0])
    rep["ripper_below_ground_m"] = round(-float(bounds(dg, [ob["RipperTooth_2"]])[0][2]), 2)
    set_pose()
    ms, drawn = {}, 0
    for o in visual():
        if o.type == "MESH":
            t = sum(len(p.vertices) - 2 for p in o.data.polygons)
            ms[o.data.name] = t
            drawn += t
    rep["triangles_drawn"], rep["triangles_stored"] = drawn, sum(ms.values())
    rep["triangles_by_mesh"] = dict(sorted(ms.items(), key=lambda x: -x[1]))
    rep["coplanar (l, f, u from the pivot)"] = {m.name: x[:10] for m in {o.data for o in visual() if o.type == "MESH"} if (x := coplanar(m))}
    return rep


# ================================================================== metadata: what the game's dozer loader and machine need
def metadata(rep, solids):
    v3 = lambda x: [round(x[1], 4), round(x[2], 4), round(x[0], 4)]  # (f, l, u) to the game's x, y, z
    yz = lambda x: [round(x[-1], 4), round(x[0], 4)]
    W = rep["blade_m"]["width"]
    capacity = 0.8 * W * BLADE_H ** 2   # the usual rating of a U-blade's heap
    contacts = [[round(TRACK_L * s, 3), 0, round(f, 3)] for _, s in SIDES for f in ROLLERS + [IDLER[0], REAR_IDLER[0]]]
    loop = [[round(u, 4), round(f, 4)] for f, u in (BELT.at(BELT.length * k / 96) for k in range(96))]
    J = lambda k, speed, accel: {"start": 32.0 if k == "ripper" else 0.0, "min": RANGE[k][0], "max": RANGE[k][1], "speed": speed, "accel": accel}
    return {
        "name": "HEAVY BULLDOZER", "model": "BZ-72", "asset": NAME + ".glb", "generator": NAME + ".py",
        "status": "the native game's BZ-72 (native/src/machines/dozer72_rig.hpp holds these numbers; nothing reads this file); keys follow DozerSpec and DozerRig (src/dozerModel.ts, native/src/machines/dozer_rig.hpp); the ripper follows the grader's (native/src/machines/grader.hpp)",
        "axes": "+x the driver's left, +y up, +z forward (towards the blade); metres; origin on the ground under the middle of the tracks",
        "spec": {"mass": 72000, "power_hp": 580, "ride": 0.5, "z_mid": 0.0,
                 "trunnion": yz(TRUNNION), "pin": yz(PIN), "edge": yz(MOLD[0]),
                 "cylinders": [{"top": v3((LIFT_CYL[0][0], LIFT_CYL[0][1] * s, LIFT_CYL[0][2])), "eye": v3((LIFT_CYL[1][0], LIFT_CYL[1][1] * s, LIFT_CYL[1][2])), "barrel": n + "LiftCylinder", "rod": n + "LiftRod"} for n, s in SIDES],
                 "half_span": TRACK_L, "shoe_w": SHOE_W,
                 "idler": {"y": IDLER[1], "z": IDLER[0], "r": 0.65}, "sprocket": {"y": REAR_IDLER[1], "z": REAR_IDLER[0], "r": 0.65},
                 "blade_half_w": BLADE_HW, "blade_h": BLADE_H,
                 "hull": [{"half": [0.86, 0.40, 2.75], "at": [0, 0.95, 0], "mass": 30000}, {"half": [0.88, 0.80, 1.15], "at": [0, 2.05, 1.45], "mass": 13000}, {"half": [1.60, 0.90, 1.40], "at": [0, 2.70, -1.10], "mass": 11000}],
                 "frame_mass": 7000, "blade_mass": 11000, "travel": {"max_speed": 2.8, "turn_speed": 0.9, "motor_force": 480000, "power": 330000},
                 "lift_min": RANGE["lift"][0], "lift_max": RANGE["lift"][1], "arm_force": 900000, "capacity": round(capacity, 1),
                 "note": "starting values, to be tuned in the game; the masses add up to 72 t, the ripper's 5.5 t within the last hull. The sprocket is raised here: the loader's 'sprocket' is the rear end of the chain on the ground, so the rear idler."},
        "size": rep["size_m"], "blade": {**rep["blade_m"], "capacity_m3": round(capacity, 1), "cuts_below_ground_m": rep["blade_below_ground_m"], "raised_m": rep["blade_raised_m"]},
        "joints_deg": {"lift": J("lift", 10, 45), "pitch": J("pitch", 8, 30), "tilt": J("tilt", 6, 25), "ripper": J("ripper", 14, 50), "ripper_tilt": J("ripper_tilt", 8, 30),
                       "convention": "game axes. BladeMounts.rotation.x = -lift; BladeBody = pitch about x, then tilt about z (DozerRig::pose); RipperArms.rotation.x = ripper - 32; RipperFrame.rotation.x = ripper_tilt - RipperArms.rotation.x (it keeps its attitude)"},
        "nodes": {"lift": "BladeMounts", "blade": "BladeBody", "edge": "CuttingEdge", "corner_bits": ["CornerBitLeft", "CornerBitRight"], "push_arms": ["LeftPushArm", "RightPushArm"],
                  "ripper": "RipperArms", "ripper_frame": "RipperFrame", "shanks": [f"RipperShank_{i + 1}" for i in range(3)], "single_shank": "hide RipperShank_1 and RipperShank_3",
                  "cab": "Cabin", "doors": ["LeftDoor", "RightDoor"], "engine": "EngineCompartment", "counterweight": "Counterweight", "exhaust": "Exhaust", "lights": "Lights", "tracks": ["LeftTrack", "RightTrack"]},
        "loader_parts": {"body": ["MainBody", "Counterweight", "EngineCompartment", "Exhaust", "Lights", "Cabin", "CabinInterior", "LeftDoor", "RightDoor", "Undercarriage"], "glass": ["CabinGlass", "LeftDoorGlass", "RightDoorGlass"],
                         "tracks": ["LeftTrack", "RightTrack", "and their wheels"], "beltL": "LeftShoe_*", "beltR": "RightShoe_*", "arms": ["LeftPushArm", "RightPushArm"], "moldboard": ["BladeBody", "CuttingEdge", "CornerBitLeft", "CornerBitRight"],
                         "note": "the parts load_dozer_rig() asks for, and the nodes that make each"},
        "pivots": {"trunnion": v3(TRUNNION), "bladePin": v3(PIN), "liftTop": v3(LIFT_CYL[0]), "liftEye": v3(LIFT_CYL[1]), "tiltBase": v3(TILT_CYL[0]), "tiltEye": v3(TILT_CYL[1]),
                   "ripperArm": v3(RIP_A), "ripperFrame": v3(RIP_B), "ripperTip": v3(RIP_TIP)},
        "ripper": {"shanks": 3, "spacing_m": SHANKS[0], "depth_m": rep["ripper_below_ground_m"]},
        "cylinders": {n: {**c, "closed_m": rep["cylinders_m"][n]["closed"], "open_m": rep["cylinders_m"][n]["open"]} for n, c in CYLINDERS.items()},
        "tracks": {"halfSpan": TRACK_L, "shoeWidth": SHOE_W, "pitch": round(BELT.length / SHOES, 5), "shoes": SHOES, "length": round(BELT.length, 4), "contacts": contacts,
                   "wheel_radius": {"Sprocket": R_SPROCKET, "Idler": R_IDLER, "Roller": R_ROLLER, "Carrier": R_CARRIER}},
        "belt": {"L": loop, "R": loop},
        "clips": ["left_track_forward", "right_track_forward", "blade_lift", "blade_tilt", "blade_pitch", "ripper_dig"],
        "materials": sorted({m.name for o in visual() if o.type == "MESH" for m in o.data.materials}),
        "triangles": {"drawn": rep["triangles_drawn"], "stored": rep["triangles_stored"]},
        "lod": "none: the game's vehicle loaders have no levels of detail (only its terrain does); shoes, wheels, shanks and cylinders share their meshes",
        "collision": {"frame": "points from the node's own origin, in the game's axes", "solids": solids},
    }


# ================================================================== the file read back
def verify(want, mats, tris):
    b = open(os.path.join(OUT, NAME + ".glb"), "rb").read()
    j = json.loads(b[20:20 + struct.unpack("<I", b[12:16])[0]])
    nodes = {n["name"]: i for i, n in enumerate(j["nodes"])}
    par = {c: i for i, n in enumerate(j["nodes"]) for c in n.get("children", [])}
    def local(n):
        r = n.get("rotation", (0, 0, 0, 1))
        return Matrix.LocRotScale(Vector(n.get("translation", (0, 0, 0))), Quaternion((r[3], r[0], r[1], r[2])), Vector(n.get("scale", (1, 1, 1))))
    def world(i):
        m = local(j["nodes"][i])
        while i in par:
            i = par[i]
            m = local(j["nodes"][i]) @ m
        return m
    Z = Matrix(((1, 0, 0, 0), (0, 0, 1, 0), (0, -1, 0, 0), (0, 0, 0, 1)))
    err = {}
    for n, (m, parent) in want.items():
        assert n in nodes, f"{n} is not in the .glb"
        got = j["nodes"][par[nodes[n]]]["name"] if nodes[n] in par else None
        assert got == parent, (n, got, parent)
        err[n] = max(abs(a - c) for r1, r2 in zip(Z @ m @ Z.inverted(), world(nodes[n])) for a, c in zip(r1, r2))
    assert max(err.values()) < 1e-3, sorted(err.items(), key=lambda x: -x[1])[:5]
    # every clip, played from the file alone: each moving part where the constraints had it
    blob = b[28 + struct.unpack("<I", b[12:16])[0]:]
    def numbers(k):
        a = j["accessors"][k]
        v = j["bufferViews"][a["bufferView"]]
        return np.frombuffer(blob, np.float32, a["count"] * {"SCALAR": 1, "VEC3": 3, "VEC4": 4}[a["type"]], v.get("byteOffset", 0) + a.get("byteOffset", 0)).reshape(a["count"], -1)
    off = {}
    for an in j["animations"]:
        ch = {}
        for c in an["channels"]:
            q = an["samplers"][c["sampler"]]
            ch.setdefault(c["target"]["node"], {})[c["target"]["path"]] = (numbers(q["input"])[:, 0], numbers(q["output"]))
        def played(i, t):
            n = dict(j["nodes"][i])
            for path, (ts, v) in ch.get(i, {}).items():
                k = int(np.clip(np.searchsorted(ts, t, side="right") - 1, 0, max(len(ts) - 2, 0)))
                u = float(np.clip((t - ts[k]) / (ts[k + 1] - ts[k]), 0, 1)) if len(ts) > 1 else 0.0
                x, y = v[k], v[min(k + 1, len(v) - 1)]
                n[path] = tuple(float(w) for w in x + ((-y if path == "rotation" and x @ y < 0 else y) - x) * u)
            m = local(n)
            return played(par[i], t) @ m if i in par else m
        for (name, fr), at in TRUTH.items():
            if name == an["name"]:
                for n, m in at.items():
                    off[name, n] = max(off.get((name, n), 0), max(abs(a - c) for r1, r2 in zip(Z @ m @ Z.inverted(), played(nodes[n], fr / 24)) for a, c in zip(r1, r2)))
    assert {n for n, _ in off} == {n for n, _ in TRUTH}
    assert max(off.values()) < 2e-3, sorted(off.items(), key=lambda x: -x[1])[:8]
    # and by Blender's own importer: meshes, materials, size
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=os.path.join(OUT, NAME + ".glb"))
    ms = [o for o in bpy.data.objects if o.type == "MESH" and o.name in want]
    got = {m.name.split(".")[0] for m in bpy.data.materials if m.users}
    assert mats <= got, mats - got
    t = sum(sum(len(p.vertices) - 2 for p in o.data.polygons) for o in ms)
    assert abs(t - tris) <= tris * 0.002, (t, tris)
    return {"nodes": len(j["nodes"]), "meshes": len(j["meshes"]), "materials": len(j["materials"]), "images": len(j["images"]), "clips": {a["name"]: len(a["channels"]) for a in j["animations"]},
            "extensions": j.get("extensionsUsed", []), "worst_placement_error_m": round(max(err.values()), 6), "worst_clip_error": round(max(off.values()), 6), "reimported_objects": len([o for o in bpy.data.objects if o.name in want]), "reimported_triangles": t}


if __name__ == "__main__":
    os.makedirs(TEXTURES, exist_ok=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.name = NAME
    M = Materials()
    part = lambda: Part(M)
    root = node("HeavyBulldozer", None, None, (0, 0, 0))
    under = build_undercarriage(root)
    body, lights = build_body(root)
    build_cab(body, lights)
    node("Lights", lights.mesh("Lights"), body, (0, 0, 0))
    front = node("FrontBlade", None, root, (0, 0, 0))
    lift, blade = build_blade(front)
    rear = node("RearRipper", None, root, (0, 0, 0))
    arms, frame = build_ripper(rear)
    O = (PIN[0], 0.0, PIN[2])
    hyd = node("RipperHydraulics", None, rear, (0, 0, 0))
    build_cylinder("Lift", LIFT_CYL[0], front, (0, 0, 0), LIFT_CYL[1], blade, O, 0.110, 0.42, 0.10, 1.36, rod_len=2.12)
    on_arm = lambda side: (bpy.data.objects[side + "PushArm"], (TRUNNION[0], TRUNNION[1] * (1 if side == "Left" else -1), TRUNNION[2]))
    build_cylinder("Tilt", TILT_CYL[0], on_arm, None, TILT_CYL[1], blade, O, 0.105, 1.30, 0.105)
    build_cylinder("RipperLift", RIP_LIFT[0], hyd, (0, 0, 0), RIP_LIFT[1], frame, (RIP_B[0], 0, RIP_B[2]), 0.088, 1.16, 0.085, rod_len=1.27)
    build_cylinder("RipperTilt", RIP_TILT[0], hyd, (0, 0, 0), RIP_TILT[1], frame, (RIP_B[0], 0, RIP_B[2]), 0.092, 0.95, 0.090)
    solids = build_collision()
    rep = check()
    root["pivots"] = "each node's origin; +x left, +y up, +z forward"
    root["metadata"] = NAME + ".json"
    for k, v in RANGE.items():
        root[k + "_deg"] = list(v)
    late = animate()
    scene.render.fps = 24
    scene.frame_start, scene.frame_end = 0, 144
    scene.frame_set(0)
    for o in bpy.data.objects:  # the clips play on demand, not all at once
        if o.animation_data:
            for t in o.animation_data.nla_tracks:
                t.mute = True
    set_pose()
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, NAME + ".blend"), compress=True)
    dg = bpy.context.evaluated_depsgraph_get()
    vis = visual()
    want = {o.name: (o.evaluated_get(dg).matrix_world.copy(), o.parent.name if o.parent else None) for o in vis}
    mats = {m.name for o in vis if o.type == "MESH" for m in o.data.materials}
    meta = metadata(rep, solids)
    flat = lambda s: re.sub(r"\[\s+([-\d.,\s]+?)\s+\]", lambda m: "[" + re.sub(r"\s+", " ", m[1]) + "]", s)
    with open(os.path.join(OUT, NAME + ".json"), "w") as f:
        f.write(flat(json.dumps(meta, indent=1)) + "\n")
    # for the export only: the arms and cylinders move by their keys alone. The exporter samples one object's clip at a
    # time: a constraint still on would aim it at a blade left in another clip's pose.
    for o in vis:
        if o.constraints:
            e = o.evaluated_get(dg)
            m = e.parent.matrix_world.inverted() @ e.matrix_world
            o.constraints.clear()
            o.rotation_euler = m.to_euler(o.rotation_mode)
    # and the ripper frame's driver becomes keys
    bpy.data.objects["RipperFrame"].driver_remove("rotation_euler", 0)
    for name, k in late:
        clip(bpy.data.objects["RipperFrame"], name, rotation_euler=k)
    for o in bpy.data.objects:
        if o.animation_data:
            for t in o.animation_data.nla_tracks:
                t.mute = False
        o.select_set(o in vis)
    bpy.ops.export_scene.gltf(filepath=os.path.join(OUT, NAME + ".glb"), export_format="GLB", use_selection=True, export_extras=True, export_yup=True,
                              export_animation_mode="NLA_TRACKS", export_image_format="JPEG", export_image_quality=88, export_apply=False,
                              export_force_sampling=False, export_optimize_animation_size=True)
    rep["glb"] = verify(want, mats, rep["triangles_drawn"])
    rep["blade_capacity_m3"] = meta["spec"]["capacity"]
    for x in ("blend", "glb", "json"):
        rep[x + "_mb"] = round(os.path.getsize(os.path.join(OUT, f"{NAME}.{x}")) / 1e6, 2)
    print(flat(json.dumps(rep, indent=1)))
