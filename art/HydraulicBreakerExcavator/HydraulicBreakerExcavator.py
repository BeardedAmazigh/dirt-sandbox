"""HydraulicBreakerExcavator for Dirt Sandbox: a 36-tonne-class tracked excavator with a hydraulic rock breaker, built from
scratch with the modelling kit of the game's own 90-tonne excavator (art/HeavyExcavator_90T).

    blender --background --python HydraulicBreakerExcavator.py
or, with the bpy module:  python HydraulicBreakerExcavator.py [out dir]

writes, beside this file (or in the out dir): HydraulicBreakerExcavator.blend, .glb, .json and textures/. Every moving part is an
object whose origin is its pivot. Then it reads the .glb back and compares it with the .blend; any failed check stops it.

Everything is written in the machine's own axes, metres: f forward (towards the bucket), l to the driver's left, u up. In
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
from mathutils import Matrix, Quaternion, Vector
from mathutils.bvhtree import BVHTree

NAME = "HydraulicBreakerExcavator"
ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [a for a in sys.argv[1:] if not a.startswith("-") and not a.endswith(".py")]
OUT = os.path.abspath(ARGS[0]) if ARGS else os.path.dirname(os.path.abspath(__file__))
TEXTURES = os.path.join(OUT, "textures")


SC = 0.765  # everything below is drawn at the design's size; meshes, pivots and numbers leave this file at SC of it, in metres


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
        coat("paint_red", (0.70, 0.055, 0.045), (0.42, 0.20, 0.13), (0.38, 0.33, 0.30), 0.36, 0.26, bump=0.15, worn=0.6)
        coat("tool_steel", (0.40, 0.40, 0.41), (0.33, 0.27, 0.21), (0.70, 0.69, 0.67), 0.30, 0.30, metal=0.90, bump=0.6, worn=0.9)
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
        self._plain("rubber", (0.018, 0.018, 0.019), 0.0, 0.72)
        self._plain("chrome", (0.72, 0.73, 0.74), 1.0, 0.14)
        self._plain("aluminium", (0.50, 0.51, 0.52), 0.9, 0.38)
        self._plain("interior", (0.035, 0.036, 0.040), 0.0, 0.8)
        self._plain("glass", (0.012, 0.016, 0.018), 0.0, 0.05, alpha=0.72)
        self._plain("lamp_clear", (0.85, 0.86, 0.84), 0.1, 0.12, emit=0.25)
        self._plain("marking_white", (0.78, 0.78, 0.76), 0.0, 0.45)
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
        bmesh.ops.scale(bm, verts=bm.verts, vec=(SC, SC, SC))
        bm.normal_update()
        uv = bm.loops.layers.uv.new("UVMap")
        for f in bm.faces:
            n = f.normal
            k = max(range(3), key=lambda a: abs(n[a]))
            a, b = ((1, 2), (0, 2), (0, 1))[k]
            for lp in f.loops:
                c = lp.vert.co + P(*pivot) * SC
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
    ob.location = (P(*pivot) - P(*parent_pivot)) * SC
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
SWING = (0.0, 0.0, 1.52)
FOOT = (1.15, 0.0, 2.10)         # boom on the platform
STICK = (6.43, 0.0, 5.60)        # stick on the boom
BUCKET = (8.36, 0.0, 3.53)       # breaker on the stick
# The arm is drawn over the reference sheet, whose boom and stick are a little shorter: each is drawn there, then turned and
# grown about its own foot so that its pins land on STICK and BUCKET. The bucket and its linkage only move along.
STICK0, BUCKET0 = (7.06, 0.0, 3.66), (8.90, 0.0, 1.72)
side = lambda a, b: complex(b[0] - a[0], b[2] - a[2])
GROW_BOOM, GROW_STICK = side(FOOT, STICK) / side(FOOT, STICK0), side(STICK, BUCKET) / side(STICK0, BUCKET0)


def grown(q, foot0, foot, k):
    z = side(foot0, q) * k
    return (foot[0] + z.real, q[1], foot[2] + z.imag)


on_boom = lambda q: grown(q, FOOT, FOOT, GROW_BOOM)
on_stick = lambda q: grown(q, STICK0, STICK, GROW_STICK)
on_bucket = lambda q: (q[0] + BUCKET[0] - BUCKET0[0], q[1], q[2] + BUCKET[2] - BUCKET0[2])
ROCKER0, LINK_J0, LINK_B0 = (8.70, 0.0, 2.20), (9.55, 0.0, 2.18), (9.46, 0.0, 1.56)
ROCKER, LINK_J, LINK_B = (on_bucket(q) for q in (ROCKER0, LINK_J0, LINK_B0))  # rocker on the stick; rocker, link and rod together; link on the bucket
ROCKER_S = grown(ROCKER, STICK, STICK0, 1 / GROW_STICK)  # the rocker's pin where the stick is drawn
BOOM_CYL0, STICK_CYL0, BUCKET_CYL_A0 = ((1.95, 0.62, 1.70), (3.33, 0.62, 4.02)), ((3.95, 0.0, 4.72), (7.12, 0.0, 4.62)), (8.04, 0.0, 4.17)
BOOM_CYL, STICK_CYL, BUCKET_CYL_A = (BOOM_CYL0[0], on_boom(BOOM_CYL0[1])), (on_boom(STICK_CYL0[0]), on_stick(STICK_CYL0[1])), on_stick(BUCKET_CYL_A0)
TIP = (BUCKET[0], 0.0, 0.0)          # the chisel's point, straight under the pin as modelled
TRACK_L, SHOE_W, SHOES = 1.70, 0.78, 54
IDLER, SPROCKET = (2.72, 0.64), (-2.72, 0.64)   # f, u
ROLLERS = [-2.03 + 0.58 * k for k in range(8)]
CARRIERS = [-0.95, 0.95]
BELT = Belt([(*IDLER, 0.47), (*SPROCKET, 0.47)] + [(f, 0.345, 0.195) for f in ROLLERS] + [(f, 1.025, 0.185) for f in CARRIERS])
# The game's joint conventions (src/excavator.ts): the boom's chord above level, the stick's chord from the boom's, the
# breaker's (pin to the chisel's point) from the stick's. Degrees.
pitch = lambda a, b: math.degrees(math.atan2(b[2] - a[2], b[0] - a[0]))
REST = {"boom": pitch(FOOT, STICK)}
REST["stick"] = pitch(STICK, BUCKET) - REST["boom"]
REST["bucket"] = pitch(BUCKET, TIP) - REST["boom"] - REST["stick"]
# As far as nothing touches, in any combination (check() tries them)
RANGE = {"boom": (-42.0, 58.0), "stick": (-125.0, -32.0), "bucket": (-92.0, 40.0)}
BOOM_HW, STICK_HW = 0.35, 0.26    # half widths
Y, K, U, S = "paint_yellow", "paint_black", "undercarriage", "steel_worn"
R_, T_, W_ = "paint_red", "tool_steel", "marking_white"
SIDES = (("Left", 1), ("Right", -1))
both = lambda a, b, s: tuple(sorted((a * s, b * s)))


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


# ================================================================== undercarriage
def build_undercarriage(root):
    p = part()
    # the car body: a box under the slewing ring, four legs out to the track frames
    p.prism_f([(-0.80, 0.66), (0.80, 0.66), (0.95, 0.80), (0.95, 1.10), (0.78, 1.26), (-0.78, 1.26), (-0.95, 1.10), (-0.95, 0.80)], (-1.10, 1.10), U, 0.025, 2)
    p.cyl((0, 0, 1.24), (0, 0, 1.40), 1.02, U, 40, bevel=0.015)
    p.cyl((0, 0, 1.40), (0, 0, 1.505), 0.90, S, 40, bevel=0.01)
    bolts(p, [(0.965 * math.cos(a), 0.965 * math.sin(a), 1.40) for a in (2 * math.pi * k / 24 for k in range(24))], (0, 0, 1), r=0.024, h=0.022)
    for _, s in SIDES:
        for k in (-1, 1):
            a = [(k * 0.42, 0.84 * s, 0.70), (k * 1.08, 0.84 * s, 0.70), (k * 1.08, 0.84 * s, 1.18), (k * 0.42, 0.84 * s, 1.18)]
            b = [(k * 0.72, 1.50 * s, 0.58), (k * 1.52, 1.50 * s, 0.58), (k * 1.52, 1.50 * s, 0.90), (k * 0.72, 1.50 * s, 0.90)]
            p.loft(a, b, U, 0.02)
    p.box((-0.55, 0.55), (-0.45, 0.45), (0.635, 0.665), U, 0.008)
    bolts(p, [(f, l, 0.636) for f in (-0.48, 0.48) for l in (-0.38, 0.38)], (0, 0, -1), r=0.02)
    under = node("Undercarriage", p.mesh("Undercarriage"), root, (0, 0, 0))

    # one track frame, for the left; the right is its mirror image
    def frame(s):
        p = part()
        L = lambda a, b: both(TRACK_L + a, TRACK_L + b, s)
        x = lambda a: (TRACK_L + a) * s
        prof = [(-2.24, 0.46), (2.10, 0.46), (2.22, 0.56), (2.22, 0.78), (2.02, 0.90), (-2.08, 0.90), (-2.24, 0.80)]
        p.prism(prof, L(-0.21, 0.21), U, 0.022, 2)
        p.prism([(-1.9, 0.90), (1.9, 0.90), (1.75, 0.965), (-1.75, 0.965)], L(-0.15, 0.15), U, 0.012)
        # side plates over the rollers, with their doors, ribs and lifting holes
        for k in (1, -1):
            d = 0.21 * k
            p.prism([(-2.12, 0.40), (2.06, 0.40), (2.12, 0.50), (2.12, 0.70), (-2.18, 0.70), (-2.18, 0.48)], L(*sorted((d, d + 0.035 * k))), U, 0.010)
        for f in (-1.45, 0.05, 1.45):
            p.box((f - 0.20, f + 0.20), L(0.243, 0.262), (0.735, 0.855), U, 0.008)
            p.box((f - 0.20, f + 0.20), L(0.205, 0.246), (0.725, 0.865), U, 0.006)
            bolts(p, [(f + a, x(0.262), u) for a in (-0.16, 0.16) for u in (0.765, 0.825)], (0, s, 0), r=0.015)
        for f in (-0.72, 0.78):
            p.cyl((f, x(0.20), 0.80), (f, x(0.232), 0.80), 0.055, U, 16, bevel=0.006)
            p.cyl((f, x(0.225), 0.80), (f, x(0.236), 0.80), 0.032, "rubber", 12)
        bolts(p, [(ROLLERS[0] + 0.29 * k, x(0.245), 0.635) for k in range(15)], (0, s, 0), r=0.018)
        for f in (-2.0, 2.0):  # guards round the wheels' roots
            p.box((f - 0.05, f + 0.05), L(0.24, 0.275), (0.42, 0.74), U, 0.01)
        # the idler's yoke and its tensioner
        for k in (1, -1):
            d = 0.155 * k
            p.prism([(2.05, 0.50), (2.62, 0.48), (2.86, 0.56), (2.86, 0.72), (2.62, 0.80), (2.05, 0.80)], L(*sorted((d, d + 0.05 * k))), U, 0.015)
        p.cyl((IDLER[0], x(-0.225), IDLER[1]), (IDLER[0], x(0.225), IDLER[1]), 0.085, S, 16, bevel=0.01)
        # the final drive: the motor's housing behind the sprocket, its cover outside
        p.cyl((SPROCKET[0], x(-0.30), SPROCKET[1]), (SPROCKET[0], x(-0.07), SPROCKET[1]), 0.28, U, 28, bevel=0.02)
        p.cyl((SPROCKET[0], x(-0.42), SPROCKET[1]), (SPROCKET[0], x(-0.29), SPROCKET[1]), 0.17, U, 20, bevel=0.02)
        p.prism([(-2.62, 0.42), (-2.10, 0.46), (-2.10, 0.86), (-2.62, 0.86)], L(-0.27, -0.12), U, 0.02)
        # the carrier rollers' stands
        for f in CARRIERS:
            p.prism([(f - 0.12, 0.94), (f + 0.12, 0.94), (f + 0.05, 1.08), (f - 0.05, 1.08)], L(-0.19, -0.13), U, 0.008)
        # a step on the frame, to climb up by
        p.box((0.35, 0.95), L(0.262, 0.40), (0.88, 0.905), U, 0.006)
        for f in (0.38, 0.92):
            p.box((f - 0.012, f + 0.012), L(0.20, 0.39), (0.80, 0.885), U, 0.004)
        return p

    def wheel(kind):
        w = part()
        if kind == "Sprocket":
            teeth, prof = 21, []
            for k in range(teeth):
                a, h = 2 * math.pi * k / teeth, math.pi / teeth
                for da, r in ((-0.70 * h, 0.395), (-0.30 * h, 0.475), (0.30 * h, 0.475), (0.70 * h, 0.395)):
                    prof.append((r * math.cos(a + da), r * math.sin(a + da)))
            w.prism(prof, (-0.045, 0.045), S, 0)
            w.cyl((0, 0.04, 0), (0, 0.17, 0), 0.30, U, 28, bevel=0.018)
            w.cyl((0, 0.165, 0), (0, 0.225, 0), 0.215, U, 28, bevel=0.018)
            w.cyl((0, 0.22, 0), (0, 0.24, 0), 0.06, U, 12, bevel=0.006)
            bolts(w, [(0.258 * math.cos(a), 0.17, 0.258 * math.sin(a)) for a in (2 * math.pi * k / 16 for k in range(16))], (0, 1, 0), r=0.018, h=0.018)
            bolts(w, [(0.17 * math.cos(a), 0.225, 0.17 * math.sin(a)) for a in (2 * math.pi * k / 8 for k in range(8))], (0, 1, 0), r=0.015)
        elif kind == "Idler":
            w.cyl((0, -0.105, 0), (0, 0.105, 0), 0.41, S, 36, bevel=0.012)
            w.cyl((0, -0.045, 0), (0, 0.045, 0), 0.448, S, 36, bevel=0.012)
            for s in (-1, 1):
                w.cyl((0, 0.10 * s, 0), (0, 0.125 * s, 0), 0.32, U, 28, bevel=0.012)
                w.cyl((0, 0.12 * s, 0), (0, 0.15 * s, 0), 0.15, U, 20, bevel=0.01)
        else:
            r, h = (0.135, 0.17) if kind == "Roller" else (0.125, 0.15)
            w.cyl((0, -h - 0.004, 0), (0, h + 0.004, 0), r * 0.72, U, 16)
            for s in (-1, 1):
                w.cyl((0, 0.06 * s, 0), (0, 0.125 * s, 0), r, S, 20, bevel=0.008)
                w.cyl((0, 0.125 * s, 0), (0, 0.15 * s, 0), r * 1.16, S, 20, bevel=0.008)
        return w.mesh("Track" + kind)

    def shoe():
        """One link with its shoe, lying flat, the outside up, the pins at u = 0."""
        k, p = part(), BELT.length / SHOES
        for y in (-0.095, 0.095):  # the chain's rails
            k.prism([(-p / 2 - 0.03, -0.045), (p / 2 + 0.03, -0.045), (p / 2 + 0.03, 0.03), (p / 2 - 0.03, 0.062), (-p / 2 + 0.03, 0.062), (-p / 2 - 0.03, 0.03)], (y - 0.028, y + 0.028), S, 0)
        k.cyl((p / 2, -0.135, 0), (p / 2, 0.135, 0), 0.026, S, 8)
        h = SHOE_W / 2
        k.prism([(-p / 2 + 0.008, 0.070), (p / 2 - 0.045, 0.046), (p / 2 + 0.050, 0.046), (p / 2 + 0.050, 0.060), (p / 2 + 0.004, 0.066), (p / 2 + 0.004, 0.092), (p / 2 - 0.02, 0.092), (-p / 2 + 0.008, 0.098)], (-h, h), "track_steel", 0.004)
        for f, t in ((-0.088, 0.150), (0.0, 0.142), (0.088, 0.142)):  # three grousers, as on machines this size
            k.prism([(f - 0.019, 0.09), (f + 0.019, 0.09), (f + 0.010, t), (f - 0.010, t)], (-h, h), "track_steel", 0.0)
        bolts(k, [(f, y, 0.093) for f in (-0.045, 0.045) for y in (-0.095, 0.095)], (0, 0, 1), r=0.017, h=0.014)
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
        put(name + "Idler", meshes["Idler"], *IDLER)
        for i, f in enumerate(ROLLERS):
            put(f"{name}Roller_{i + 1}", meshes["Roller"], f, 0.345)
        for i, f in enumerate(CARRIERS):
            put(f"{name}Carrier_{i + 1}", meshes["Carrier"], f, 1.025)
        for i in range(SHOES):
            (f, u), a = BELT.link(i, SHOES)
            put(f"{name}Shoe_{i:02d}", shoe_mesh, f, u).rotation_euler.x = math.pi - a
    return under


# ================================================================== upper structure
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


def build_upper(root):
    p = part()
    W = 1.75
    # ---- the platform: main frame, side decks, skirt
    p.box((-3.60, 1.35), (-0.95, 0.95), (1.51, 1.76), K, 0.02)
    p.cyl((0, 0, 1.495), (0, 0, 1.53), 1.06, K, 36, bevel=0.01)
    p.prism_u([(-3.70, -W), (1.52, -W), (1.52, -0.56), (-3.70, -0.56)], (1.60, 1.74), Y, 0.018)
    p.prism_u([(-3.70, 0.56), (1.42, 0.56), (1.42, W), (-3.70, W)], (1.60, 1.74), Y, 0.018)
    for _, s in SIDES:
        p.box((-3.68, 1.32), both(W - 0.10, W - 0.015, s), (1.535, 1.61), K, 0.012)
        bolts(p, [(-3.4 + 0.52 * k, (W - 0.015) * s, 1.572) for k in range(9)], (0, s, 0), r=0.014)
    # ---- the boom's seat: two strong plates carrying the foot and the lift cylinders
    for _, s in SIDES:
        seat = [(-0.35, 1.72), (2.10, 1.50), (2.17, 1.62), (2.12, 1.80), (1.95, 1.88), (1.52, 1.98)] + disc((FOOT[0], FOOT[2]), 0.27, 8, -10, 140) + [(0.45, 2.10), (-0.35, 1.90)]
        p.prism(seat, both(0.415, 0.485, s), Y, 0.012)
        p.prism([(1.36, 1.50), (2.12, 1.46), (2.19, 1.62), (2.14, 1.82), (1.90, 1.90), (1.36, 1.80)], both(0.755, 0.815, s), K, 0.012)
        p.box((1.32, 1.92), both(0.40, 0.80, s), (1.48, 1.55), K, 0.012)
        p.cyl((FOOT[0], 0.36 * s, FOOT[2]), (FOOT[0], 0.53 * s, FOOT[2]), 0.17, K, 20, bevel=0.01)
        bolts(p, [(FOOT[0] + 0.12 * math.cos(a), 0.53 * s, FOOT[2] + 0.12 * math.sin(a)) for a in (0.4, 2.5, 4.6)], (0, s, 0), r=0.02)
        p.cyl((BOOM_CYL[0][0], 0.45 * s, BOOM_CYL[0][2]), (BOOM_CYL[0][0], 0.84 * s, BOOM_CYL[0][2]), 0.085, S, 16, bevel=0.01)
    p.cyl((FOOT[0], -0.42, FOOT[2]), (FOOT[0], 0.42, FOOT[2]), 0.11, S, 18)
    # ---- right front: the tool locker, with its steps up to the walkway
    p.box((-0.30, 1.46), (-W + 0.01, -0.60), (1.73, 2.36), Y, 0.03, 2)
    p.box((-0.32, 0.50), (-W + 0.01, -0.60), (2.34, 2.66), Y, 0.03, 2)
    panel(p, (0.62, 1.36), (1.82, 2.28), W - 0.01, -1, "grille_black")
    panel(p, (-0.22, 0.52), (1.82, 2.28), W - 0.01, -1)
    for a, b, u in ((0.56, 1.42, 2.36), (-0.26, 0.44, 2.66)):  # tread plates
        p.box((a, b), (-W + 0.07, -0.66), (u - 0.004, u + 0.010), K, 0)
        n = int((b - a) / 0.09)
        for k in range(n):
            f = a + 0.045 + k * 0.09
            p.box((f - 0.010, f + 0.010), (-W + 0.10, -0.69), (u + 0.009, u + 0.018), S, 0)
    for u in (1.36, 1.05):  # hanging steps
        p.box((1.00, 1.42), (-W - 0.06, -W + 0.14), (u, u + 0.03), K, 0.006)
    for f in (1.01, 1.41):
        p.tube([(f, -W + 0.04, 1.62), (f, -W + 0.04, 1.05)], 0.018, K, 6, 0)
    # ---- the middle: tanks right and left, the pump bay between them
    p.box((-2.08, -0.30), (-W, -0.52), (1.73, 2.90), Y, 0.035, 2)
    p.box((-2.08, -0.66), (0.60, W), (1.73, 2.84), Y, 0.035, 2)
    p.box((-2.08, -0.55), (-0.54, 0.62), (1.73, 2.52), Y, 0.02)
    panel(p, (-1.16, -0.40), (1.83, 2.78), W, -1)
    panel(p, (-2.00, -1.24), (1.83, 2.78), W, -1)
    panel(p, (-1.99, -0.76), (1.83, 2.74), W, 1)
    for f, l, u in ((-0.70, -1.05, 2.90), (-1.55, -1.30, 2.90)):  # fillers
        p.cyl((f, l, u - 0.01), (f, l, u + 0.05), 0.10, K, 18, bevel=0.012)
        p.cyl((f, l, u + 0.045), (f, l, u + 0.075), 0.05, S, 12, bevel=0.008)
    for f in (-0.72, -1.17, -1.62):  # lids on the left tank, treads between
        p.box((f - 0.40, f), (0.70, 1.62), (2.835, 2.858), Y, 0.007)
        bolts(p, [(f + a, l, 2.857) for a in (-0.36, -0.04) for l in (0.76, 1.56)], (0, 0, 1), r=0.014)
    p.box((-2.02, -1.75), (-1.66, -0.62), (2.895, 2.912), K, 0)
    p.box((-1.34, -0.86), (-0.96, -0.62), (2.895, 2.912), K, 0)
    # work lamps at the front of the body, amber beacon
    for f, l, u in ((1.40, -1.60, 2.44), (1.40, -0.76, 2.44)):
        p.box((f - 0.10, f), (l - 0.10, l + 0.10), (u - 0.07, u + 0.07), K, 0.012)
        p.box((f - 0.002, f + 0.006), (l - 0.08, l + 0.08), (u - 0.05, u + 0.05), "lamp_clear", 0)
    # lower edge lamps, reflectors at the rear are on the counterweight
    up = node("UpperStructure", p.mesh("UpperStructure", SWING), root, SWING)

    # ---- pumps, valve block and plumbing in the middle bay, seen from above and the front
    h = part()
    h.box((-0.52, 0.55), (-0.38, 0.38), (1.76, 1.98), K, 0.02)
    h.box((-0.42, 0.10), (-0.30, 0.30), (1.97, 2.26), S, 0.02)
    for k in range(6):
        h.cyl((-0.36 + 0.085 * k, 0.29, 2.06), (-0.36 + 0.085 * k, 0.37, 2.06), 0.026, S, 8)
        h.cyl((-0.36 + 0.085 * k, 0.29, 2.18), (-0.36 + 0.085 * k, 0.35, 2.18), 0.020, "rubber", 8)
    for l in (-0.20, 0.20):  # twin pumps
        h.cyl((-1.75, l, 2.66), (-1.05, l, 2.66), 0.13, S, 18, bevel=0.015)
        h.cyl((-1.05, l, 2.66), (-0.85, l, 2.66), 0.095, K, 16, bevel=0.012)
        h.box((-1.62, -1.30), (l - 0.10, l + 0.10), (2.50, 2.58), K, 0.01)
        bolts(h, [(-1.05, l + 0.11 * math.cos(a), 2.66 + 0.11 * math.sin(a)) for a in (0.8, 2.4, 3.9, 5.5)], (1, 0, 0), r=0.014)
        h.tube([(-0.85, l, 2.66), (-0.62, l, 2.66), (-0.42, l * 0.9, 2.52), (-0.32, l * 0.8, 2.26)], 0.036, "rubber", 8, 4)
    for k, l in enumerate((-0.27, -0.16, -0.05, 0.06, 0.17, 0.28)):  # hoses from the valves up to the boom's foot
        h.tube([(-0.05, l, 2.24), (0.10, l, 2.46), (0.42, l, 2.60 + 0.02 * (k % 2)), (0.78, l, 2.50), (1.02, l, 2.30)], 0.030, "rubber", 8, 4)
    node("HydraulicPumps", h.mesh("HydraulicPumps", SWING), up, SWING, SWING)

    # ---- engine compartment
    e = part()
    E0, E1, TOP = -3.72, -2.06, 3.24
    prof = [(-W, 1.73), (W, 1.73), (W, TOP - 0.12), (W - 0.12, TOP), (-W + 0.12, TOP), (-W, TOP - 0.12)]
    e.prism_f(prof, (E0, E1), Y, 0.025, 2)
    panel(e, (-3.64, -2.90), (1.86, 2.86), W, 1, "grille_black")
    panel(e, (-2.82, -2.14), (1.86, 2.86), W, 1, "grille_black")
    panel(e, (-3.64, -2.90), (1.86, 2.86), W, -1, "grille_black")
    panel(e, (-2.82, -2.14), (1.86, 2.86), W, -1, "grille_black")
    for _, s in SIDES:
        for a, b in ((-3.62, -2.92), (-2.80, -2.16)):
            panel(e, (a, b), (2.92, 3.08), W, s, "grille_black", False, seam=False)
    e.box((E0 + 0.03, E1 - 0.05), (-1.55, 1.55), (TOP - 0.01, TOP + 0.055), K, 0.02)
    e.box((-3.02, -2.18), (-1.38, -0.50), (TOP + 0.05, TOP + 0.075), K, 0.008)
    e.box((-2.97, -2.23), (-1.33, -0.55), (TOP + 0.07, TOP + 0.079), "grille_black", 0)
    e.box((-3.02, -2.18), (-0.36, 0.52), (TOP + 0.05, TOP + 0.078), K, 0.008)
    bolts(e, [(f, l, TOP + 0.078) for f in (-2.97, -2.23) for l in (-0.31, 0.47)], (0, 0, 1), r=0.016)
    e.box((-2.98, -2.52), (0.72, 1.32), (TOP + 0.05, TOP + 0.20), Y, 0.025, 2)
    for f in (-3.58, -3.22):
        e.box((f, f + 0.26), (-1.40, 1.40), (TOP + 0.05, TOP + 0.066), K, 0.005)
    # the exhaust, its elbow to the rear, in a heat shield
    x = (-2.92, 0.28)
    e.cyl((x[0], x[1], TOP + 0.05), (x[0], x[1], TOP + 0.11), 0.17, K, 20, bevel=0.01)
    e.tube([(x[0], x[1], TOP + 0.08), (x[0], x[1], TOP + 0.34), (x[0] - 0.02, x[1], TOP + 0.45), (x[0] - 0.12, x[1], TOP + 0.54), (x[0] - 0.27, x[1], TOP + 0.565)], 0.105, K, 16, 4)
    e.cyl((x[0] - 0.268, x[1], TOP + 0.565), (x[0] - 0.274, x[1], TOP + 0.565), 0.088, "rubber", 16)
    # the air cleaner beside it
    e.cyl((-3.28, -0.95, TOP + 0.05), (-3.28, -0.95, TOP + 0.26), 0.14, K, 18, bevel=0.02)
    e.cyl((-3.28, -0.95, TOP + 0.25), (-3.28, -0.95, TOP + 0.31), 0.175, K, 18, bevel=0.02)
    for l in (-1.15, 1.15):
        e.tube([(-3.62, l, TOP + 0.04), (-3.62, l, TOP + 0.15), (-3.44, l, TOP + 0.15), (-3.44, l, TOP + 0.04)], 0.022, S, 6, 0)
    e.box((E1 - 0.02, E1 + 0.004), (-0.50, 0.55), (2.56, 3.10), "grille_black", 0)
    ENG = (-2.89, 0, 1.73)
    node("EngineCompartment", e.mesh("EngineCompartment", ENG), up, ENG, SWING)

    # ---- counterweight: a cast block, round at the back, with the cooling grille in it
    c = part()
    def plan(g):
        a = [(E0 + 0.0, -W + g), (E0, W - g)]
        r = [(-3.98 + g, W - 0.01 - g), (-4.16 + g, W - 0.10 - g * 0.8), (-4.30 + g, W - 0.34 - g * 0.5), (-4.37 + g, W - 0.80)]
        return a + r + [(f, -l) for f, l in r[::-1]]
    sect = [(1.50, 0.16), (1.62, 0.03), (1.76, 0.0), (2.92, 0.0), (3.10, 0.04), (3.20, 0.13)]
    t = bmesh.new()
    rows = [[t.verts.new(P(f - 0.008, l, u)) for f, l in plan(g)] for u, g in sect]
    for a, b in zip(rows, rows[1:]):
        for k in range(len(a)):
            t.faces.new((a[k], a[(k + 1) % len(a)], b[(k + 1) % len(a)], b[k]))
    t.faces.new(rows[0]); t.faces.new(rows[-1][::-1])
    for f in t.faces:
        f.material_index = 0
    c._add(t, Y, 0.012, 1, 25)
    c.box((-4.383, -4.34), (-1.02, 1.02), (2.00, 2.90), K, 0.012)
    c.box((-4.390, -4.37), (-0.96, 0.96), (2.06, 2.84), "grille_black", 0)
    for l in (-0.32, 0.32):
        c.box((-4.398, -4.362), (l - 0.012, l + 0.012), (2.055, 2.845), K, 0)
    for _, s in SIDES:
        c.box((-4.385, -4.33), both(0.62, 0.92, s), (1.80, 1.89), K, 0.008)
        c.box((-4.391, -4.36), both(0.64, 0.78, s), (1.815, 1.875), "lamp_red", 0)
        c.box((-4.391, -4.36), both(0.785, 0.90, s), (1.815, 1.875), "lamp_amber", 0)
        eye = [(-4.10, 3.12), (-3.80, 3.12), (-3.83, 3.30), (-3.95, 3.36), (-4.07, 3.30)]  # lifting eyes
        c.prism(eye, both(1.05, 1.12, s), Y, 0.012)
        c.cyl((-3.95, 1.045 * s, 3.265), (-3.95, 1.125 * s, 3.265), 0.045, "rubber", 14)
        c.box((-4.19, -3.76), both(W - 0.30, W - 0.16, s), (1.485, 1.52), K, 0.006)
    for k in range(13):  # a hazard band, red and white
        l = -0.60 + 0.10 * k
        c.prism_f([(l - 0.05, 1.80), (l + 0.05, 1.80), (l + 0.03, 1.89), (l - 0.07, 1.89)], (-4.386, -4.36), "lamp_red" if k % 2 else W_, 0)
    CW = (-3.72, 0, 1.50)
    node("Counterweight", c.mesh("Counterweight", CW), up, CW, SWING)

    # ---- walkways and handrails
    r = part()
    rail(r, [(1.38, -1.66, 2.36), (1.38, -0.72, 2.36)], 2.95, 2.66)
    rail(r, [(1.34, -1.68, 2.36), (0.92, -1.68, 2.36), (0.56, -1.68, 2.36)], 2.95, 2.66)
    rail(r, [(0.40, -1.66, 2.66), (-0.24, -1.66, 2.66)], 3.42, 3.05)
    rail(r, [(-0.42, -1.66, 2.90), (-1.18, -1.66, 2.90), (-1.96, -1.66, 2.90)], 3.52, 3.22)
    rail(r, [(-0.80, 1.67, 2.84), (-1.38, 1.67, 2.84), (-1.96, 1.67, 2.84)], 3.56, 3.20)
    rail(r, [(-2.20, 1.56, 3.24), (-3.00, 1.56, 3.24), (-3.60, 1.56, 3.24)], 3.62)
    rail(r, [(-2.20, -1.56, 3.24), (-3.00, -1.56, 3.24), (-3.60, -1.56, 3.24)], 3.62)
    for f in (1.02, 1.46):  # rails beside the front steps
        r.tube([(f, -W - 0.005, 1.66), (f, -W - 0.09, 1.70), (f, -W - 0.09, 2.28), (f, -W + 0.01, 2.32)], 0.018, K, 6, 0)
    # the walkway outside the cab and along the left side
    r.box((-2.05, 1.30), (W, W + 0.22), (1.64, 1.675), K, 0.006)
    for k in range(18):
        r.box((-1.99 + k * 0.187, -1.965 + k * 0.187), (W + 0.015, W + 0.205), (1.674, 1.684), S, 0)
    for f in (-1.9, -0.8, 0.3, 1.2):
        r.prism_f([(W - 0.02, 1.56), (W + 0.18, 1.64), (W - 0.02, 1.64)], (f - 0.015, f + 0.015), K, 0)
    for u, l in ((1.36, W + 0.12), (1.06, W + 0.12)):
        r.box((-0.62, -0.16), (l - 0.09, l + 0.09), (u, u + 0.028), K, 0.006)
    for f in (-0.61, -0.17):
        r.tube([(f, W + 0.12, 1.65), (f, W + 0.12, 1.06)], 0.018, K, 6, 0)
    r.tube([(-0.70, W + 0.01, 1.95), (-0.70, W + 0.10, 1.98), (-0.70, W + 0.10, 2.68), (-0.70, W + 0.01, 2.71)], 0.017, K, 6, 0)
    node("Handrails", r.mesh("Handrails", SWING), up, SWING, SWING)
    return up


# ================================================================== cab
def build_cab(up):
    F0, F1, L0, L1, U0, U1 = -0.62, 1.40, 0.56, 1.78, 1.74, 3.98
    p, g, d, dg, n = part(), part(), part(), part(), part()
    H = U1 - U0
    kw = dict(mat=K, glass_part=g, thick=0.05, gasket=0.026)
    p.box((F0, F1), (L0, L1), (1.70, U0 + 0.002), K, 0.01)
    # front: the windscreen and the window under it
    p.wall((F1 + 0.004, L0 + 0.004, U0), (0, 1, 0), (0, 0, 1), (L1 - L0 - 0.008, H), [(0.075, 0.12, L1 - L0 - 0.075, 0.70), (0.075, 0.78, L1 - L0 - 0.075, H - 0.09)], **kw)
    # left: a fixed window behind, a frame round the door ahead
    HINGE, DOOR = (0.24, L1, 0), (0.24, 1.34)
    p.wall((F0 + 0.86, L1, U0), (-1, 0, 0), (0, 0, 1), (0.86, H), [[(0.075, 0.86), (0.76, 1.06), (0.76, H - 0.10), (0.075, H - 0.10)]], **kw)
    p.wall((F1, L1, U0), (-1, 0, 0), (0, 0, 1), (0.06, H), [], **kw)
    p.wall((DOOR[1], L1, U1 - 0.06), (-1, 0, 0), (0, 0, 1), (DOOR[1] - DOOR[0], 0.06), [], **kw)
    # right side, towards the boom, and the back
    p.wall((F0, L0, U0), (1, 0, 0), (0, 0, 1), (F1 - F0, H), [(0.12, 1.16, 0.94, H - 0.10), (1.04, 0.50, F1 - F0 - 0.08, H - 0.10)], **kw)
    p.wall((F0 - 0.004, L1 - 0.004, U0), (0, -1, 0), (0, 0, 1), (L1 - L0 - 0.008, H), [(0.10, 1.24, L1 - L0 - 0.10, H - 0.12)], **kw)
    # yellow: the panel behind the door running up in a slant, the sill, the roof with its visor
    p.prism([(F0 - 0.012, U0 - 0.02), (F0 + 0.845, U0 - 0.02), (F0 + 0.845, U0 + 0.20), (F0 + 0.56, U0 + 0.78), (F0 - 0.012, U0 + 0.98)], (L1 - 0.01, L1 + 0.016), Y, 0.008)
    p.box((F0 - 0.016, F0 + 0.004), (L0 + 0.03, L1 + 0.012), (U0 - 0.02, U0 + 1.14), Y, 0.006)
    p.box((F1 - 0.004, F1 + 0.022), (L0 + 0.005, L1 - 0.005), (U0 - 0.03, U0 + 0.075), Y, 0.008)
    roof = [(F0 - 0.05, L0 - 0.03), (F1 + 0.07, L0 - 0.03), (F1 + 0.10, L0 + 0.06), (F1 + 0.10, L1 - 0.04), (F1 + 0.05, L1 + 0.05), (F0 - 0.05, L1 + 0.05)]
    p.loft([(f, l, U1 - 0.005) for f, l in roof], [(f - 0.03 if f > 0 else f + 0.05, 1.18 + (l - 1.18) * 0.93, U1 + 0.105) for f, l in roof], Y, 0.022, 2)
    p.box((0.05, 0.75), (0.85, 1.52), (U1 + 0.10, U1 + 0.125), K, 0.01)
    # lamps on the roof, beacon, aerial
    for f, l, k in ((F1 + 0.02, 0.76, 1), (F1 + 0.02, 1.02, 1), (F1 + 0.02, 1.36, 1), (F1 + 0.02, 1.62, 1), (F0 - 0.0, 0.80, -1), (F0 - 0.0, 1.58, -1)):
        x = sorted((f, f + 0.085 * k))
        p.box(x, (l - 0.088, l + 0.088), (U1 + 0.095, U1 + 0.205), "rubber", 0.012)
        y = sorted((f + 0.083 * k, f + 0.092 * k))
        p.box(y, (l - 0.070, l + 0.070), (U1 + 0.112, U1 + 0.188), "lamp_clear", 0)
    p.cyl((-0.36, 1.40, U1 + 0.09), (-0.36, 1.40, U1 + 0.13), 0.075, K, 16)
    p.cyl((-0.36, 1.40, U1 + 0.13), (-0.36, 1.40, U1 + 0.25), 0.062, "lamp_amber", 16, r2=0.052, bevel=0.012)
    p.tube([(-0.42, 0.76, U1 + 0.08), (-0.44, 0.76, U1 + 0.75)], 0.006, "rubber", 5, 0)
    # falling-object bars over the windscreen's top, wiper, mirrors on their arms
    p.tube([(F1 + 0.022, 0.95, U0 + 0.74), (F1 + 0.034, 1.05, U0 + 1.20), (F1 + 0.030, 1.13, U0 + 1.70)], 0.009, "rubber", 5, 0)
    p.tube([(F1 + 0.032, 1.19, U0 + 1.25), (F1 + 0.030, 1.09, U0 + 1.90)], 0.011, "rubber", 5, 0)
    p.tube([(F1 - 0.02, L1 + 0.01, U1 - 0.18), (F1 + 0.10, L1 + 0.20, U1 - 0.18), (F1 + 0.10, L1 + 0.20, U1 - 0.72), (F1 - 0.02, L1 + 0.01, U1 - 0.72)], 0.012, K, 6, 0)
    p.box((F1 + 0.075, F1 + 0.125), (L1 + 0.10, L1 + 0.27), (U1 - 0.64, U1 - 0.26), "rubber", 0.018, 2)
    p.box((F1 + 0.068, F1 + 0.077), (L1 + 0.12, L1 + 0.25), (U1 - 0.61, U1 - 0.29), "chrome", 0)
    p.tube([(F0 + 0.10, L1 + 0.012, U0 + 0.34), (F0 + 0.10, L1 + 0.09, U0 + 0.36), (F0 + 0.10, L1 + 0.09, U0 + 1.34), (F0 + 0.10, L1 + 0.012, U0 + 1.36)], 0.015, K, 6, 0)
    # the door, hinged at its rear edge
    w = DOOR[1] - DOOR[0] - 0.012
    d.wall((DOOR[1] - 0.006, L1 + 0.010, U0 + 0.012), (-1, 0, 0), (0, 0, 1), (w, H - 0.078), [(0.075, 0.12, w - 0.075, 0.72), (0.075, 0.82, w - 0.075, H - 0.15)], K, 0.05, 0.026, glass_part=dg)
    d.box((DOOR[1] - 0.13, DOOR[1] - 0.05), (L1 + 0.008, L1 + 0.045), (U0 + 0.745, U0 + 0.785), S, 0.008)
    for u in (0.18, 0.98, 1.86):
        d.cyl((HINGE[0] + 0.004, L1 + 0.022, U0 + u), (HINGE[0] + 0.004, L1 + 0.022, U0 + u + 0.12), 0.019, K, 8)
    # inside: lining, seat, consoles and levers, pedals, screen
    I = "interior"
    n.box((F0 + 0.055, F1 - 0.055), (L0 + 0.055, L1 - 0.055), (U0 + 0.001, U0 + 0.035), I, 0)
    n.box((F0 + 0.055, F0 + 0.18), (L0 + 0.06, L1 - 0.06), (U0 + 0.035, U0 + 1.204), I, 0.02)
    n.box((0.05, 0.58), (0.92, 1.44), (U0 + 0.035, U0 + 0.448), I, 0.04)
    n.box((0.02, 0.62), (0.90, 1.46), (U0 + 0.448, U0 + 0.625), I, 0.05, 2)
    n.prism([(-0.02, U0 + 0.566), (0.16, U0 + 0.566), (0.05, U0 + 1.369), (-0.09, U0 + 1.369)], (0.92, 1.44), I, 0.05, 2)
    n.prism([(-0.08, U0 + 1.381), (0.03, U0 + 1.381), (0.00, U0 + 1.652), (-0.09, U0 + 1.652)], (1.04, 1.32), I, 0.04, 2)
    for l in (0.79, 1.57):
        n.box((0.10, 0.76), (l - 0.065, l + 0.065), (U0 + 0.590, U0 + 0.732), I, 0.025)
        n.cyl((0.70, l, U0 + 0.708), (0.73, l, U0 + 0.944), 0.013, S, 6)
        n.cyl((0.728, l, U0 + 0.920), (0.745, l, U0 + 1.086), 0.028, "rubber", 8, bevel=0.008)
    for l in (1.08, 1.28):
        n.tube([(1.02, l, U0 + 0.035), (1.00, l, U0 + 0.354), (0.96, l, U0 + 0.649)], 0.012, S, 6, 2)
        n.box((0.96, 1.20), (l - 0.05, l + 0.05), (U0 + 0.071, U0 + 0.094), "rubber", 0.006)
    n.box((1.16, 1.20), (0.70, 0.90), (U0 + 0.968, U0 + 1.251), "rubber", 0.012)
    n.tube([(1.18, 0.70, U0 + 0.708), (1.18, 0.78, U0 + 0.991)], 0.012, I, 6, 0)
    C = (0.0, 1.18, U0)
    cab = node("Cabin", p.mesh("Cabin", C), up, C, SWING)
    node("CabinGlass", g.mesh("CabinGlass", C), cab, C, C)
    node("CabinInterior", n.mesh("CabinInterior", C), cab, C, C)
    door = node("CabinDoor", d.mesh("CabinDoor", HINGE), cab, HINGE, C)
    node("CabinDoorGlass", dg.mesh("CabinDoorGlass", HINGE), door, HINGE, HINGE)
    return cab


# ================================================================== boom
BOOM_LINE = spline([(1.15, 2.10, 0.50), (1.45, 2.62, 0.86), (2.02, 3.24, 1.10), (2.72, 3.72, 1.14), (3.45, 3.92, 1.12), (4.25, 3.90, 0.99), (5.30, 3.78, 0.80), (6.10, 3.69, 0.66), (6.62, 3.65, 0.56)], 3)


def edges(line, side, off=0.0):
    """The upper (+1) or lower (-1) edge of a (f, u, height) line, moved out by off."""
    out = []
    for i, (f, u, h) in enumerate(line):
        a, b = line[max(i - 1, 0)], line[min(i + 1, len(line) - 1)]
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = (-(b[1] - a[1]) / d, (b[0] - a[0]) / d)
        out.append((f + n[0] * side * (h / 2 + off), u + n[1] * side * (h / 2 + off)))
    return out


def build_boom(up):
    p = part()
    W = BOOM_HW
    line = BOOM_LINE
    p.sweep([(f, u) for f, u, h in line], [h for f, u, h in line], (-W + 0.03, W - 0.03), Y, 0)
    for side in (1, -1):  # flanges: the top and bottom plates stand a little proud of the webs
        e = edges(line, side, 0.0)
        p.sweep(e, [0.044] * len(e), (-W, W), Y, 0.008)
    p.cyl((FOOT[0], -0.355, FOOT[2]), (FOOT[0], 0.355, FOOT[2]), 0.25, Y, 24, bevel=0.012)
    # the fork at the end, holding the stick
    q = (STICK0[0], STICK0[2])
    for _, s in SIDES:
        cheek = hull2([(6.05, 3.42), (6.05, 3.96), (6.55, 3.93), (6.55, 3.39)] + disc(q, 0.27, 16))
        p.prism(cheek, both(0.29, 0.365, s), Y, 0.012)
        p.cyl((q[0], 0.36 * s, q[1]), (q[0], 0.425 * s, q[1]), 0.19, Y, 22, bevel=0.012)
        p.cyl((q[0], 0.42 * s, q[1]), (q[0], 0.45 * s, q[1]), 0.12, K, 18, bevel=0.008)
        bolts(p, [(q[0] + 0.155 * math.cos(a), 0.425 * s, q[1] + 0.155 * math.sin(a)) for a in (0.5, 1.55, 2.6, 3.65, 4.7, 5.75)], (0, s, 0), r=0.016)
        # the lift cylinders' boss through the boom
        c = (BOOM_CYL0[1][0], BOOM_CYL0[1][2])
        p.prism(disc(c, 0.36, 24), both(W - 0.035, W - 0.005, s), Y, 0.008)
        p.cyl((c[0], 0.32 * s, c[1]), (c[0], 0.50 * s, c[1]), 0.20, Y, 24, bevel=0.015)
        p.cyl((c[0], 0.49 * s, c[1]), (c[0], 0.745 * s, c[1]), 0.088, S, 18, bevel=0.01)
        p.cyl((c[0], 0.735 * s, c[1]), (c[0], 0.765 * s, c[1]), 0.135, K, 18, bevel=0.01)
        bolts(p, [(c[0] + 0.095 * math.cos(a), 0.765 * s, c[1] + 0.095 * math.sin(a)) for a in (0.5, 2.6, 4.7)], (0, s, 0), r=0.018)
        # weld lines across the webs, where its plates join
        for i in (8, 15, 20):
            a, b = edges(line, 1)[i], edges(line, -1)[i]
            p.sweep([a, b], [0.022, 0.022], both(W - 0.034, W - 0.024, s), Y, 0)
        # work lamp on its bracket
        p.box((4.42, 4.54), both(W - 0.02, W + 0.10, s), (3.86, 3.99), K, 0.014)
        p.box((4.536, 4.546), both(W + 0.0, W + 0.085, s), (3.875, 3.975), "lamp_clear", 0)
        # pipes along the web, clamped, from the foot to the fork
        for j, off in enumerate((0.13, 0.205)):
            e = edges(line, 1, -off)
            path = [(f, (W + 0.012) * s, u) for f, u in e[4:-2:2]]
            p.tube(path, 0.024, K, 7, 2)
        e, e2 = edges(line, 1, -0.09), edges(line, 1, -0.245)
        for i in (6, 11, 15, 19, 22):
            p.sweep([e[i], e2[i]], [0.05, 0.05], both(W - 0.03, W + 0.046, s), K, 0.005)
            m = ((e[i][0] + e2[i][0]) / 2, (W + 0.046) * s, (e[i][1] + e2[i][1]) / 2)
            p.bolt(m, (0, s, 0), r=0.016)
        # hoses from the pipes' ends round the fork to the stick's pivot, and at the foot
        for j in range(2):
            z = 0.075 * j
            a = edges(line, 1, -0.13 - z)[-4]
            p.tube([(a[0], (W + 0.012) * s, a[1]), (a[0] + 0.32, (W + 0.05) * s, a[1] - 0.03), (6.72 - z, (W + 0.13) * s, 3.62 - z * 2), (6.90, (W + 0.12) * s, 3.40 - z), (7.10, (W + 0.05) * s, 3.44 - z), (7.17, (W - 0.02) * s, 3.52 - z)], 0.027, "rubber", 8, 4)
            b = edges(line, 1, -0.13 - z)[4]
            p.tube([(b[0], (W + 0.012) * s, b[1]), (b[0] - 0.24, (W + 0.01) * s, b[1] - 0.34), (1.02 - z, (W - 0.06) * s, 2.72), (0.96 - z, (W - 0.12) * s, 2.36)], 0.027, "rubber", 8, 4)
    # the stick cylinder's lugs on the back
    a = (STICK_CYL0[0][0], STICK_CYL0[0][2])
    for s in (-1, 1):
        p.prism([(3.62, 4.42), (4.42, 4.36), (4.20, 4.60)] + disc(a, 0.14, 8, 10, 170) + [(3.72, 4.60)], both(0.13, 0.19, s), Y, 0.012)
        p.cyl((a[0], 0.185 * s, a[1]), (a[0], 0.225 * s, a[1]), 0.095, K, 16, bevel=0.008)
    p.cyl((a[0], -0.20, a[1]), (a[0], 0.20, a[1]), 0.07, S, 16)
    # hoses to the stick cylinder, on the back of the boom
    for s in (-1, 1):
        p.tube([(2.30, 0.10 * s, 3.92), (2.75, 0.13 * s, 4.42), (3.30, 0.22 * s, 4.62), (3.80, 0.27 * s, 4.60), (4.30, 0.22 * s, 4.66), (4.55, 0.10 * s, 4.70)], 0.030, "rubber", 8, 4)
    p.box((2.24, 2.40), (-0.18, 0.18), (3.86, 3.99), K, 0.012)
    assembly = node("BoomAssembly", None, up, FOOT, SWING)
    node("HydraulicCylinders", None, assembly, SWING, FOOT)  # the lift cylinders turn on the house; the others on the boom and the stick
    return node("Boom", p.mesh("Boom", FOOT, grow=GROW_BOOM), assembly, FOOT, FOOT)


# ================================================================== stick
def build_stick(boom):
    p = part()
    W = STICK_HW
    body = [(6.90, 3.44), (6.83, 3.62), (6.86, 3.86), (6.99, 4.12), (7.10, 4.34), (7.70, 4.34), (7.93, 4.06), (8.92, 2.06), (9.02, 1.86), (8.74, 1.60), (8.56, 1.68), (7.42, 2.92), (7.08, 3.36)]
    p.prism(body, (-W + 0.025, W - 0.025), Y, 0)
    # its plates round the edge, proud of the webs
    front = [(7.10, 4.35), (7.70, 4.35), (7.94, 4.06), (8.60, 2.72), (8.90, 2.10)]
    back = [(6.92, 3.40), (7.08, 3.35), (7.42, 2.91), (8.02, 2.25), (8.54, 1.69)]
    for q in (front, back):
        p.sweep(q, [0.04] * len(q), (-W, W), Y, 0.007)
    for c, r, w in (((STICK0[0], STICK0[2]), 0.235, 0.282), ((BUCKET0[0], BUCKET0[2]), 0.20, 0.285), ((ROCKER_S[0], ROCKER_S[2]), 0.15, 0.285)):
        p.cyl((c[0], -w, c[1]), (c[0], w, c[1]), r, Y, 24, bevel=0.012)
    p.cyl((STICK0[0], -0.40, STICK0[2]), (STICK0[0], 0.40, STICK0[2]), 0.10, S, 16)
    # ears for the stick cylinder's rod, above; and for the bucket cylinder, in front
    e, b = (STICK_CYL0[1][0], STICK_CYL0[1][2]), (BUCKET_CYL_A0[0], BUCKET_CYL_A0[2])
    for s in (-1, 1):
        p.prism(hull2([(6.94, 4.02), (7.66, 4.28), (7.45, 4.50)] + disc(e, 0.17, 14)), both(0.125, 0.20, s), Y, 0.012)
        p.cyl((e[0], 0.195 * s, e[1]), (e[0], 0.24 * s, e[1]), 0.105, K, 16, bevel=0.008)
        p.prism(hull2([(7.56, 4.30), (7.72, 3.98), (8.06, 3.74), (7.90, 3.90)] + disc(b, 0.145, 14)), both(0.125, 0.19, s), Y, 0.012)
        p.cyl((b[0], 0.185 * s, b[1]), (b[0], 0.23 * s, b[1]), 0.095, K, 16, bevel=0.008)
        # reinforcing plates on the webs, bolts at the joints
        p.prism([(7.02, 3.90), (7.24, 4.22), (7.60, 4.20), (7.72, 3.95), (7.40, 3.30), (7.20, 3.42)], both(W - 0.028, W - 0.008, s), Y, 0.007)
        p.prism([(8.18, 2.96), (8.36, 3.02), (8.72, 2.30), (8.42, 1.98), (8.02, 2.44)], both(W - 0.028, W - 0.010, s), Y, 0.007)
        # hoses: from the pivot up to the bucket cylinder
        for j in range(2):
            z = 0.07 * j
            p.tube([(7.17, (W + 0.02) * s, 3.52 - z), (7.38, (W + 0.05) * s, 3.60 - z), (7.56, (W + 0.035) * s, 3.86 - z), (7.72, (W + 0.03) * s, 4.12 - z), (7.86, (W - 0.01) * s, 4.42 - z), (8.06, 0.17 * s, 4.44 - z), (8.22, 0.09 * s, 4.15 - z)], 0.026, "rubber", 8, 4)
        p.box((7.52, 7.60), both(W - 0.02, W + 0.07, s), (3.72, 3.94), K, 0.008)
        p.bolt((7.56, (W + 0.07) * s, 3.83), (0, s, 0), r=0.018)
    p.cyl((e[0], -0.21, e[1]), (e[0], 0.21, e[1]), 0.075, S, 16)
    p.cyl((b[0], -0.21, b[1]), (b[0], 0.21, b[1]), 0.07, S, 16)
    # wear bars along the back edge, near the bucket
    for l in (-0.16, 0.0, 0.16):
        p.sweep([(7.62, 2.665), (8.42, 1.785)], [0.03, 0.03], (l - 0.03, l + 0.03), Y, 0.005)
    stick = node("Stick", p.mesh("Stick", STICK0, grow=GROW_STICK), boom, STICK, FOOT)
    node("HydraulicHoses", None, stick, STICK, STICK)

    # ---- the linkage: rocker arms outside the stick, the link between them and the bucket's lugs
    r = part()
    R, J, L = [(x[0], x[2]) for x in (ROCKER0, LINK_J0, LINK_B0)]
    for s in (-1, 1):
        r.prism(hull2(disc(R, 0.14, 14) + disc(J, 0.125, 14)), both(0.295, 0.365, s), K, 0.014)
        for c, q in ((R, 0.085), (J, 0.08)):
            r.cyl((c[0], 0.36 * s, c[1]), (c[0], 0.395 * s, c[1]), q, S, 16, bevel=0.008)
    r.cyl((R[0], -0.37, R[1]), (R[0], 0.37, R[1]), 0.07, S, 16)
    r.cyl((J[0], -0.37, J[1]), (J[0], 0.37, J[1]), 0.07, S, 16)
    rocker = node("BreakerRocker", r.mesh("BreakerRocker", ROCKER0), stick, ROCKER, STICK)
    k = part()
    for s in (-1, 1):
        k.prism(hull2(disc(J, 0.13, 14) + disc(L, 0.13, 14)), both(0.155, 0.275, s), K, 0.014)
    mid = ((J[0] + L[0]) / 2, (J[1] + L[1]) / 2)
    k.box((mid[0] - 0.07, mid[0] + 0.07), (-0.17, 0.17), (mid[1] - 0.09, mid[1] + 0.05), K, 0.015)
    link = node("BreakerLink", k.mesh("BreakerLink", LINK_B0), None, LINK_B)
    return stick, rocker, link


# ================================================================== the hydraulic breaker
STROKE = 0.12                                   # the chisel's travel
CHISEL_AT = (BUCKET[0], 0.0, BUCKET[2] - 2.62)   # its origin: on its axis, at the tool holder's mouth
HOSE_N = 14                                     # pieces a hose


def build_breaker(stick):
    """The hammer, hung by its bracket: everything is given from the bracket's pin, u downwards negative."""
    tool = node("HydraulicBreaker", None, stick, BUCKET, STICK)
    F, V = BUCKET[0], BUCKET[2]
    q = lambda f, l, u: (F + f, l, V + u)
    sq = lambda pts: [(F + f, V + u) for f, u in pts]

    # ---- the mounting bracket: two profiled plates with bosses at the pins, on a bolted flange
    p = part()
    A, L = (0.0, 0.0), (LINK_B[0] - F, LINK_B[2] - V)
    for s in (-1, 1):
        cheek = hull2(disc(A, 0.20, 16) + disc(L, 0.175, 16) + [(-0.36, -0.44), (0.40, -0.44)])
        p.prism(sq(cheek), both(0.292, 0.372, s), K, 0.014)
        for c, r in ((A, 0.14), (L, 0.12)):
            p.cyl(q(c[0], 0.365 * s, c[1]), q(c[0], 0.42 * s, c[1]), r, K, 18, bevel=0.01)
            p.cyl(q(c[0], 0.415 * s, c[1]), q(c[0], 0.44 * s, c[1]), r * 0.64, S, 14, bevel=0.006)
            bolts(p, [q(c[0] + r * 0.82 * math.cos(a), 0.42 * s, c[1] + r * 0.82 * math.sin(a)) for a in (0.6, 2.7, 4.8)], (0, s, 0), r=0.014)
        for f in (-0.26, 0.02, 0.30):  # gussets down to the flange
            p.prism_f([(0.368 * s, V - 0.16), (0.40 * s, V - 0.16), (0.47 * s, V - 0.44), (0.368 * s, V - 0.44)], (F + f - 0.018, F + f + 0.018), K, 0)
        # a round lightening hole, blind
        p.cyl(q(-0.02, 0.36 * s, -0.30), q(-0.02, 0.378 * s, -0.30), 0.075, "rubber", 16)
    p.cyl(q(0, -0.38, 0), q(0, 0.38, 0), 0.085, S, 16)
    p.cyl(q(L[0], -0.38, L[1]), q(L[0], 0.38, L[1]), 0.075, S, 16)
    p.box((F - 0.10, F + 0.14), (-0.30, 0.30), (V - 0.44, V - 0.33), K, 0.01)  # the web between them
    p.box((F - 0.47, F + 0.47), (-0.48, 0.48), (V - 0.515, V - 0.435), K, 0.014)
    ring = [(f, l) for f in (-0.40, -0.20, 0.0, 0.20, 0.40) for l in (-0.42, 0.42)]
    bolts(p, [q(f, l, -0.435) for f, l in ring], (0, 0, 1), r=0.036, h=0.034)
    node("MountingBracket", p.mesh("MountingBracket", BUCKET), tool, BUCKET, BUCKET)

    # ---- the housing: a flange, two thick side plates with their openings, front and back plates; the hammer shows inside
    h = part()
    TOP, LOW = -0.60, -2.52
    wide = lambda u, a, b: a + (b - a) * (TOP - u) / (TOP - LOW)
    hf, hl = (lambda u: wide(u, 0.375, 0.285)), (lambda u: wide(u, 0.355, 0.275))   # half depth and half width at a height
    h.box((F - 0.47, F + 0.47), (-0.48, 0.48), (V - 0.595, V - 0.517), R_, 0.012)
    bolts(h, [q(f, l, -0.595) for f, l in ring], (0, 0, -1), r=0.036, h=0.03)
    SLOTS = ((-0.86, -1.30, 0.15), (-1.52, -1.92, 0.13))   # openings in the sides: upper and lower edge, half width
    for s in (-1, 1):
        def slab(u0, u1, f0, f1, t=0.05):
            """A piece of the leaning side plate, between two heights and two fore-and-aft lines (functions of the height)."""
            ring_ = lambda d: [q(f0(u0), (hl(u0) - d) * s, u0), q(f1(u0), (hl(u0) - d) * s, u0), q(f1(u1), (hl(u1) - d) * s, u1), q(f0(u1), (hl(u1) - d) * s, u1)]
            h.loft(ring_(0.0), ring_(t), R_, 0)
        edge0, edge1 = (lambda u: -hf(u)), (lambda u: hf(u))
        cuts = [TOP] + [x for a, b, w in SLOTS for x in (a, b)] + [LOW]
        for i, (a, b) in enumerate(zip(cuts, cuts[1:])):
            if i % 2 == 0:
                slab(a, b, edge0, edge1)
            else:
                w = SLOTS[i // 2][2]
                slab(a, b, edge0, lambda u, w=w: -w)
                slab(a, b, lambda u, w=w: w, edge1)
                # a rim round the opening
                y = lambda u: (hl(u) + 0.012) * s
                h.tube([q(-w, y(a), a), q(w, y(a), a), q(w, y(b), b), q(-w, y(b), b), q(-w, y(a), a)], 0.018, R_, 6, 0)
        # stiffeners down both edges, the tie bolts through them
        for g in (-1, 1):
            st = lambda d: [q(g * (hf(u) - f), (hl(u) + d) * s, u) for u, f in ((-0.66, 0.0), (-0.66, 0.085), (-2.44, 0.085), (-2.44, 0.0))]
            h.loft(st(0.0), st(0.026), R_, 0.0)
            bolts(h, [q(g * (hf(u) - 0.043), (hl(u) + 0.026) * s, u) for u in (-0.78, -1.08, -1.40, -1.72, -2.02, -2.32)], (0, s, 0), r=0.030, h=0.026)
        # wear plate at the foot, with a chevron marking above it
        wp = lambda d: [q(f * (hf(u) - 0.10), (hl(u) + d) * s, u) for f, u in ((-1, -2.24), (1, -2.24), (1, -2.50), (-1, -2.50))]
        h.loft(wp(-0.002), wp(0.02), K, 0)
        bolts(h, [q(f, (hl(u) + 0.02) * s, u) for f in (-0.12, 0.12) for u in (-2.30, -2.44)], (0, s, 0), r=0.024, h=0.02)
        for k in range(3):
            z = -2.075 - 0.058 * k
            m = lambda d: [q(f, (hl(u) + d) * s, u) for f, u in ((-0.16, z), (0.16, z + 0.10), (0.16, z + 0.132), (-0.16, z + 0.032))]
            h.loft(m(-0.002), m(0.004), W_, 0)
        # lifting eye
        h.prism(sq(hull2(disc((0.0, -0.70), 0.075, 12) + [(-0.09, -0.80), (0.09, -0.80)])), both(hl(-0.72) - 0.01, hl(-0.72) + 0.03, s), R_, 0.006)
        h.cyl(q(0.0, (hl(-0.70) + 0.02) * s, -0.70), q(0.0, (hl(-0.70) + 0.036) * s, -0.70), 0.034, "rubber", 12)
    for g in (-1, 1):  # front and back plates, between the sides
        fp = lambda d: [q(g * (hf(u) - d), l * (hl(u) - 0.045), u) for l, u in ((-1, TOP), (1, TOP), (1, LOW), (-1, LOW))]
        h.loft(fp(0.015), fp(0.065), R_, 0)
        for u in (-1.02, -1.46, -1.90, -2.34):  # ribs across
            r_ = lambda d: [q(g * (hf(v) + d), l * (hl(v) - 0.05), v) for l, v in ((-1, u + 0.035), (1, u + 0.035), (1, u - 0.035), (-1, u - 0.035))]
            h.loft(r_(-0.02), r_(0.018), R_, 0)
    hood = [(F + f * k, l * k, V + u) for k, u in ((1.0, LOW),) for f, l in ((-0.285, -0.275), (0.285, -0.275), (0.285, 0.275), (-0.285, 0.275))]
    foot = [(F + f, l, V + LOW - 0.07) for f, l in ((-0.25, -0.24), (0.25, -0.24), (0.25, 0.24), (-0.25, 0.24))]
    h.loft(hood, foot, K, 0.0)
    # the hammer itself, inside: valve head, cylinder, front head, held by four tie rods, on rubber
    h.box((F - 0.22, F + 0.22), (-0.24, 0.24), (V - 0.98, V - 0.62), K, 0.02)
    h.cyl(q(0, 0, -0.96), q(0, 0, -1.62), 0.20, S, 22, bevel=0.012)
    h.box((F - 0.20, F + 0.20), (-0.21, 0.21), (V - 1.80, V - 1.60), K, 0.02)
    h.cyl(q(0, 0, -1.78), q(0, 0, -2.50), 0.19, K, 20, bevel=0.012)
    for f in (-0.165, 0.165):
        for l in (-0.18, 0.18):
            h.cyl(q(f, l, -0.90), q(f, l, -1.98), 0.034, S, 10)
    node("HammerHousing", h.mesh("HammerHousing", BUCKET), tool, BUCKET, BUCKET)

    # ---- the tool holder: the lower bushing under the housing, with its retaining pins and grease point
    t = part()
    at = q(0, 0, LOW - 0.07)
    t.cyl(q(0, 0, -2.45), q(0, 0, -2.64), 0.215, K, 24, bevel=0.012)
    t.cyl(q(0, 0, -2.63), q(0, 0, -2.75), 0.180, S, 24, bevel=0.016)
    t.cyl(q(0, 0, -2.74), q(0, 0, -2.768), 0.135, "rubber", 20)  # the dust seal
    for s in (-1, 1):
        t.cyl(q(0.09 * s, 0.10 * s, -2.69), q(0.09 * s, 0.205 * s, -2.69), 0.030, S, 10, bevel=0.005)
    t.cyl(q(0.17, 0, -2.69), q(0.215, 0, -2.69), 0.020, S, 8)
    node("ToolHolder", t.mesh("ToolHolder", at), tool, at, BUCKET)

    # ---- the chisel: a round bar with its retaining flats, drawn to a four-sided point; it slides along u
    c = part()
    r = 0.098
    c.cyl(q(0, 0, -2.10), q(0, 0, -3.10), r, T_, 20, bevel=0.006)
    c.cyl(q(0, 0, -2.80), q(0, 0, -2.815), r + 0.004, S, 20)
    sec = lambda k, u, sq_: [q(k * math.cos(a) / max(1e-3, (max(abs(math.cos(a)), abs(math.sin(a)))) if sq_ else 1), k * math.sin(a) / ((max(abs(math.cos(a)), abs(math.sin(a)))) if sq_ else 1), u) for a in (2 * math.pi * i / 16 + math.pi / 16 for i in range(16))]
    c.loft(sec(r, -3.10, False), sec(0.071, -3.24, True), T_, 0)
    c.loft(sec(0.071, -3.24, True), sec(0.009, -BUCKET[2], True), T_, 0)
    node("Chisel", c.mesh("Chisel", CHISEL_AT, smooth=28), tool, CHISEL_AT, BUCKET)

    # ---- hydraulic connections: the ports on the back plate, their elbows and the block that feeds them
    k = part()
    k.box((F - 0.42, F - 0.34), (-0.26, 0.26), (V - 1.14, V - 0.88), K, 0.012)
    bolts(k, [q(-0.42, l, u) for l in (-0.225, 0.0, 0.225) for u in (-0.915, -1.105)], (-1, 0, 0), r=0.018, h=0.016)
    for s in (-1, 1):
        e = HOSE_B[s]
        k.cyl(q(-0.40, 0.13 * s, -1.02), q(-0.47, 0.13 * s, -1.02), 0.050, S, 6)
        k.tube([q(-0.46, 0.13 * s, -1.02), q(-0.53, 0.135 * s, -1.02), q(-0.56, 0.14 * s, -0.965), q(-0.56, 0.14 * s, -0.90)], 0.036, S, 8, 3)
        k.cyl(q(-0.56, 0.14 * s, -0.93), q(-0.56, 0.14 * s, -0.84), 0.047, S, 6)
    node("HydraulicConnections", k.mesh("HydraulicConnections", BUCKET), tool, BUCKET, BUCKET)
    # their other ends, on the stick: a clamp and a fitting each side, fed by pipes down the webs
    w = part()
    for s in (-1, 1):
        a = HOSE_A0[s]
        w.tube([(7.56, (STICK_HW + 0.03) * s, 3.78), (7.72, (STICK_HW + 0.03) * s, 3.50), (a[0] - 0.02, (STICK_HW + 0.04) * s, a[2] + 0.13), (a[0], a[1], a[2])], 0.026, K, 7, 3)
        w.box((7.70, 7.80), both(STICK_HW - 0.02, STICK_HW + 0.065, s), (3.40, 3.52), K, 0.006)
        w.cyl((a[0] - 0.03, a[1], a[2] + 0.04), (a[0] + 0.02, a[1], a[2] - 0.05), 0.043, S, 6)
        w.box((a[0] - 0.07, a[0] + 0.05), both(STICK_HW - 0.02, STICK_HW + 0.05, s), (a[2] + 0.03, a[2] + 0.13), K, 0.006)
    node("BreakerLines", w.mesh("BreakerLines", STICK0, grow=GROW_STICK), stick, STICK, STICK)
    return tool


HOSE_A0 = {s: (7.98, 0.335 * s, 2.96) for s in (-1, 1)}
HOSE_A = {s: on_stick(HOSE_A0[s]) for s in (-1, 1)}                            # a hose leaves the stick here, down along it,
HOSE_B = {s: (BUCKET[0] - 0.56, 0.14 * s, BUCKET[2] - 0.86) for s in (-1, 1)}  # and enters the breaker here, from above
HOSE_REACH = 1.10


def build_hoses(stick):
    """The two hoses between the stick and the breaker: short pieces, laid along a curve in every pose (lay_hoses)."""
    p = part()
    p.cyl((0, 0, 0.5), (0, 0, -0.5), 0.034, "rubber", 10)   # a unit long, along u
    p.cyl((0, 0, 0.5), (0, 0, 0.44), 0.037, "rubber", 10)
    me = p.mesh("BreakerHose")
    me.transform(Matrix.Diagonal((1, 1, 1 / SC, 1)))
    hoses = bpy.data.objects["HydraulicHoses"]
    for n, s in SIDES:
        for i in range(HOSE_N):
            node(f"BreakerHose_{n[0]}_{i + 1:02d}", me, hoses, STICK, STICK)


def hose_curve(a, da, b, db):
    """Points of a hose from a, leaving along da, to b, arriving along db: a cubic, slack when the ends come together."""
    d = (b - a).length
    k = max(0.45 * d, (HOSE_REACH * SC) * 1.05 - 0.35 * d)
    c1, c2 = a + da * k * 0.9, b - db * k * 0.75
    return [a * (1 - t) ** 3 + c1 * 3 * t * (1 - t) ** 2 + c2 * 3 * t * t * (1 - t) + b * t ** 3 for t in (i / HOSE_N for i in range(HOSE_N + 1))]


def lay_hoses(dg):
    ob = bpy.data.objects
    if "BreakerHose_L_01" not in ob:
        return
    stick = ob["Stick"].evaluated_get(dg).matrix_world
    tool = stick.inverted() @ ob["HydraulicBreaker"].evaluated_get(dg).matrix_world
    for n, s in SIDES:
        a = (P(*HOSE_A[s]) - P(*STICK)) * SC
        da = (P(*BUCKET) - P(*STICK)).normalized() + Vector((0.0, 0.35, 0.0))
        b = tool @ ((P(*HOSE_B[s]) - P(*BUCKET)) * SC)
        db = (tool.to_3x3() @ Vector((0, 0.25, -1))).normalized()
        q = hose_curve(a, da.normalized(), b, db)
        for i, (x, y) in enumerate(zip(q, q[1:])):
            o = ob[f"BreakerHose_{n[0]}_{i + 1:02d}"]
            o.location = (x + y) / 2
            o.rotation_euler = Vector((0, 0, -1)).rotation_difference((y - x).normalized()).to_euler("XYZ")
            o.scale = (1, 1, (y - x).length * 1.06)


# ================================================================== hydraulic cylinders: barrel and rod, each aimed at the other's eye
CYLINDERS = {}


def build_cylinder(name, a, parent_a, pa, b, parent_b, pb, r, barrel, w, sides=(("", 1),)):
    c = part()
    c.cyl((0, -w, 0), (0, w, 0), r * 1.12, K, 20, bevel=0.008)
    c.cyl((r * 0.7, 0, 0), (barrel, 0, 0), r, K, 24, bevel=0.008)
    c.cyl((barrel - 0.17, 0, 0), (barrel + 0.02, 0, 0), r * 1.16, K, 24, bevel=0.012)
    c.cyl((r * 0.8, 0, 0), (r * 1.5, 0, 0), r * 1.08, K, 24, bevel=0.01)
    bolts(c, [(barrel + 0.02, r * 0.92 * math.cos(q), r * 0.92 * math.sin(q)) for q in (2 * math.pi * k / 8 + 0.2 for k in range(8))], (1, 0, 0), r=0.015, h=0.014)
    for f in (r * 2.4, barrel - 0.24):
        c.box((f - 0.05, f + 0.05), (-0.05, 0.05), (r * 0.85, r + 0.06), S, 0.008)
    c.tube([(r * 2.4, 0, r + 0.05), (r * 2.4 + 0.10, 0, r + 0.075), (barrel - 0.36, 0, r + 0.075), (barrel - 0.24, 0, r + 0.05)], 0.022, S, 7, 0)
    for f in (barrel * 0.36, barrel * 0.68):
        c.cyl((f - 0.02, 0, 0), (f + 0.02, 0, 0), r * 1.05, K, 24)
        c.box((f - 0.02, f + 0.02), (-0.035, 0.035), (r, r + 0.10), K, 0.004)
    rod = part()
    rod.cyl((0, -w, 0), (0, w, 0), r * 0.98, K, 20, bevel=0.008)
    rod.cyl((-r * 0.6, 0, 0), (-r * 1.5, 0, 0), r * 0.80, K, 18, bevel=0.01)
    rod.cyl((-r * 1.4, 0, 0), (-(barrel - 0.06), 0, 0), r * 0.62, "chrome", 20)
    meshes = c.mesh(name + "Cylinder"), rod.mesh(name + "Rod")
    for side, s in sides:
        A, Bq = (a[0], a[1] * s, a[2]), (b[0], b[1] * s, b[2])
        eye_a = node(f"{name}Cylinder{side}_Base", None, parent_a, A, pa)
        eye_b = node(f"{name}Rod{side}_End", None, parent_b, Bq, pb)
        cyl = node(f"{name}Cylinder{side}", meshes[0], parent_a, A, pa)
        r_ = node(f"{name}Rod{side}", meshes[1], parent_b, Bq, pb)
        for ob, target, axis in ((cyl, eye_b, "TRACK_NEGATIVE_Y"), (r_, eye_a, "TRACK_Y")):
            k = ob.constraints.new("DAMPED_TRACK")
            k.target, k.track_axis = target, axis
        CYLINDERS[name + "Cylinder" + side] = {"rod": name + "Rod" + side, "base": eye_a.name, "end": eye_b.name, "barrel": round(barrel * SC, 4)}


def drive_linkage(bucket, rocker, link):
    """The bucket's four-bar linkage, closed for any bucket angle by two drivers (plain maths: they run without scripts allowed)."""
    R, J, L, A = [np.array((x[0], x[2])) for x in (ROCKER, LINK_J, LINK_B, BUCKET)]
    rr, rl, v, o = math.dist(R, J), math.dist(J, L), L - A, A - R
    lv, g = math.hypot(*v), math.atan2(v[1], v[0])
    c0, c1, c2 = o @ o + v @ v, 2 * lv * math.hypot(*o), math.atan2(o[1], o[0])
    ang = lambda q: math.atan2(q[1], q[0])
    # d = the lug seen from the rocker's pin; the bucket's turn x lowers angles by x
    d2 = f"({c0:.5f}+{c1:.5f}*cos({g - c2:.5f}-x))"
    da = f"atan2({o[1]:.5f}+{lv:.5f}*sin({g:.5f}-x),{o[0]:.5f}+{lv:.5f}*cos({g:.5f}-x))"
    d = L - R
    up = 1 if d[0] * (J - R)[1] - d[1] * (J - R)[0] > 0 else -1
    rk = f"{ang(J - R):.5f}-{da}-({up})*acos(({rr * rr - rl * rl:.5f}+{d2})/({2 * rr:.5f}*sqrt({d2})))"
    # the link's angle, from the lug: the way back to the rocker's pin, less the triangle's angle there
    base = ang(J - L)
    lk = f"{base:.5f}-{da}-({up})*({math.pi:.5f}-acos(({rl * rl - rr * rr:.5f}+{d2})/({2 * rl:.5f}*sqrt({d2}))))"
    wrap = lambda e: f"atan2(sin({e}),cos({e}))"
    for ob, e in ((rocker, rk), (link, lk + "-x")):  # the link rides on the bucket
        f = ob.driver_add("rotation_euler", 0).driver
        f.type = "SCRIPTED"
        x = f.variables.new()
        x.name, x.type = "x", "SINGLE_PROP"
        x.targets[0].id, x.targets[0].data_path = bucket, "rotation_euler[0]"
        f.expression = e if len(e) < 256 else ""
        assert f.expression, len(e)


# ================================================================== collision: simple convex solids, apart from the visual meshes
def collision_solids():
    """(name, the object it moves with, kind, data): a box [centre, half sizes, turn about x], or a hull of (f, l, u) points."""
    out = []
    for n, s in SIDES:  # a capsule in the game's excavator; here the frame with its belt
        pr = hull2([(f, u) for f, u in BELT.pts[::12]])
        pr = [(f * 1.045, max(0.02, 0.68 + (u - 0.68) * 1.20)) for f, u in pr]
        out.append((n + "Track", "Undercarriage", [(f, (TRACK_L + k * SHOE_W / 2) * s, u) for f, u in pr[::2] for k in (-1, 1)]))
    box = lambda f, l, u: [(a, b, c) for a in f for b in l for c in u]
    out.append(("CarBody", "Undercarriage", box((-1.15, 1.15), (-1.30, 1.30), (0.62, 1.45))))
    out.append(("House", "UpperStructure", box((-3.75, 1.45), (-1.75, 1.75), (1.50, 2.70))))
    out.append(("Engine", "UpperStructure", box((-3.75, -0.35), (-1.75, 1.75), (2.70, 3.30))))
    out.append(("Counterweight", "UpperStructure", [(f, l, u) for u in (1.50, 3.20) for f, l in ((-3.70, -1.75), (-3.70, 1.75), (-4.16, 1.65), (-4.38, 0.90), (-4.38, -0.90), (-4.16, -1.65))]))
    out.append(("Cabin", "UpperStructure", box((-0.66, 1.50), (0.52, 1.84), (1.70, 4.14))))
    B_ = [(f, u, h) for f, u, h in BOOM_LINE]
    top, low = edges(B_, 1, 0.03), edges(B_, -1, 0.03)
    for i, (a, b) in enumerate(((0, 6), (6, 12), (12, 18), (18, 24))):
        q = top[a:b + 1] + low[a:b + 1]
        if b == 24:
            q += disc((STICK0[0], STICK0[2]), 0.27, 8)
        out.append((f"Boom_{i + 1}", "Boom", [(f, l, u) for f, u in hull2(q) for l in (-0.37, 0.37)]))
    out.append(("Stick_1", "Stick", [(f, l, u) for f, u in hull2([(6.80, 3.62), (6.92, 3.40), (7.42, 2.89), (7.96, 3.98), (7.72, 4.36), (7.26, 4.76), (7.0, 4.74)]) for l in (-0.30, 0.30)]))
    out.append(("Stick_2", "Stick", [(f, l, u) for f, u in hull2([(7.42, 2.89), (7.96, 4.02), (9.08, 1.90), (8.90, 1.52), (8.56, 1.65)]) for l in (-0.30, 0.30)]))
    bf, bu = BUCKET[0], BUCKET[2]
    out.append(("Breaker_Bracket", "HydraulicBreaker", box((bf - 0.40, bf + 0.42), (-0.42, 0.42), (bu - 0.72, bu + 0.10))))
    out.append(("Breaker_Housing", "HydraulicBreaker", [(bf + f, l, bu + u) for u, h, w in ((-0.62, 0.40, 0.37), (-2.72, 0.30, 0.29)) for f in (-h, h) for l in (-w, w)]))
    out.append(("Chisel", "Chisel", box((bf - 0.09, bf + 0.09), (-0.09, 0.09), (0.0, 0.85))))
    move = {"Boom": on_boom, "Stick": on_stick}
    return [(n, o, [move.get(o, lambda q: q)(q) for q in pts]) for n, o, pts in out]


def build_collision():
    """The solids as wire-drawn objects in their own collection, following their parts; not in the .glb (the game makes its
    colliders from shapes, not from drawn meshes): their points are in the .json."""
    col = bpy.data.collections.new("Collision")
    scene.collection.children.link(col)
    PIV = {"Undercarriage": (0, 0, 0), "UpperStructure": SWING, "Boom": FOOT, "Stick": STICK, "HydraulicBreaker": BUCKET, "Chisel": CHISEL_AT}
    rec = []
    for name, part_, pts in collision_solids():
        bm = bmesh.new()
        vs = [bm.verts.new((P(*x) - P(*PIV[part_])) * SC) for x in pts]
        bmesh.ops.convex_hull(bm, input=vs)
        bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
        bmesh.ops.dissolve_limit(bm, angle_limit=math.radians(1), verts=bm.verts, edges=bm.edges)
        me = bpy.data.meshes.new("COL_" + name)
        bm.to_mesh(me)
        vol = bm.calc_volume()
        bm.free()
        ob = node("COL_" + name, me, bpy.data.objects[part_], PIV[part_], PIV[part_], col)
        ob.display_type, ob.hide_render, ob.show_in_front = "WIRE", True, True
        rec.append({"name": "COL_" + name, "node": part_, "shape": "convex_hull", "points": [[round(v.co.x, 4), round(v.co.z, 4), round(-v.co.y, 4)] for v in me.vertices], "volume": round(abs(vol), 3)})
    return rec


# ================================================================== poses, clips, checks
def set_pose(boom=None, stick=None, bucket=None, swing=0.0):
    """Joint angles in the game's conventions (degrees); None: as modelled."""
    ob = bpy.data.objects
    for n, k, v in (("Boom", "boom", boom), ("Stick", "stick", stick), ("HydraulicBreaker", "bucket", bucket)):
        ob[n].rotation_euler.x = 0 if v is None else -math.radians(v - REST[k])
    ob["UpperStructure"].rotation_euler.z = math.radians(swing)
    bpy.context.view_layer.update()
    dg = bpy.context.evaluated_depsgraph_get()
    lay_hoses(dg)
    bpy.context.view_layer.update()
    return bpy.context.evaluated_depsgraph_get()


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


TRACK_PERIOD, TRACK_FRAMES = 3, 24
AIMED = ["BoomCylinder_L", "BoomCylinder_R", "BoomRod_L", "BoomRod_R", "StickCylinder", "StickRod", "BreakerCylinder", "BreakerRod", "BreakerRocker", "BreakerLink"]


def animate():
    ob = bpy.data.objects
    pitch_ = BELT.length / SHOES
    for n, s in SIDES:  # each track on its own: three shoes on, then the same again
        c = n.lower() + "_track_forward"
        for i in range(SHOES):
            o = ob[f"{n}Shoe_{i:02d}"]
            locs, rots, last = [], [], None
            for fr in range(0, TRACK_FRAMES + 1, 2):
                (f, u), a = BELT.link(i, SHOES, -TRACK_PERIOD * fr / TRACK_FRAMES)  # driving forward the upper run goes forward
                r = math.pi - a
                if last is not None:
                    r += round((last - r) / (2 * math.pi)) * 2 * math.pi
                last = r
                locs.append((fr, P(f, 0, u) * SC))
                rots.append((fr, (r, 0, 0)))
            clip(o, c, location=locs, rotation_euler=rots)
        d = TRACK_PERIOD * pitch_
        wheels = [(n + "Sprocket", 0.47), (n + "Idler", 0.47)] + [(f"{n}Roller_{i + 1}", 0.195) for i in range(8)] + [(f"{n}Carrier_{i + 1}", 0.185) for i in range(2)]
        for w, r in wheels:
            z = ob[w].rotation_euler.z
            sg = 1 if s > 0 else -1  # the right side's wheels are turned round
            clip(ob[w], c, rotation_euler=[(fr, (sg * d / r * fr / TRACK_FRAMES, 0, z)) for fr in range(0, TRACK_FRAMES + 1, 4)])
    clip(ob["UpperStructure"], "swing", rotation_euler=[(fr, (0, 0, 2 * math.pi * fr / 192)) for fr in range(0, 193, 12)])
    # set the chisel on the rock, hammer, lift off, reach on, back: cylinders, linkage and hoses baked in, for viewers without constraints
    R = REST
    poses = [(0, R["boom"], R["stick"], R["bucket"]), (36, 38, -70, -56), (66, 27, -70, -46), (114, 24, -70, -43), (138, 44, -60, -72), (174, 30, -106, -14), (216, R["boom"], R["stick"], R["bucket"])]
    hoses = {o.name: [] for o in ob if o.name.startswith("BreakerHose_")}
    keys = {n: [] for n in AIMED + ["Boom", "Stick", "HydraulicBreaker"]}
    for fr in range(0, 217, 4):
        a, b = next((x, y) for x, y in zip(poses, poses[1:]) if x[0] <= fr <= y[0])
        t = (fr - a[0]) / (b[0] - a[0])
        t = t * t * (3 - 2 * t)
        dg = set_pose(*(x + (y - x) * t for x, y in zip(a[1:], b[1:])))
        for n in keys:
            e = ob[n].evaluated_get(dg)
            keys[n].append((fr, tuple((e.parent.matrix_world.inverted() @ e.matrix_world).to_euler("XYZ"))))
        for n, k in hoses.items():
            o = ob[n]
            r = o.rotation_euler.copy()
            if k:
                r.make_compatible(k[-1][2])
            k.append((fr, o.location.copy(), r, o.scale.copy()))
    set_pose()
    for n, k in keys.items():
        if n in ("BreakerRocker", "BreakerLink"):
            continue  # driven: written below
        clip(ob[n], "work_cycle", rotation_euler=k)
    for n, k in hoses.items():
        clip(ob[n], "work_cycle", location=[(a, l) for a, l, r, c in k], rotation_euler=[(a, r) for a, l, r, c in k], scale=[(a, c) for a, l, r, c in k])
    # the hammer: the chisel driven in and thrown back, six blows a second
    at = ob["Chisel"].location.copy()
    clip(ob["Chisel"], "hammer", location=[(fr, at + Vector((0, 0, STROKE * SC if fr % 4 == 2 else 0.0))) for fr in range(0, 25, 2)])
    return {n: keys[n] for n in ("BreakerRocker", "BreakerLink")}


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
    assert 9.5 <= hi[1] - lo[1] <= 11.5 and 3.0 <= hi[0] - lo[0] <= 3.4 and 4.2 <= hi[2] - lo[2] <= 5.4, rep
    assert abs(lo[2]) < 0.02, rep
    # cylinders stay in their barrels, eyes in line, and the linkage closed, over the whole of every joint's range
    stroke, gap = {n: [9.0, 0.0] for n in CYLINDERS}, 0.0
    sweep_ = [(b, None, None) for b in np.linspace(*RANGE["boom"], 14)] + [(None, s, None) for s in np.linspace(*RANGE["stick"], 14)] + [(None, None, k) for k in np.linspace(*RANGE["bucket"], 30)]
    for q in sweep_:
        dg = set_pose(*(None if v is None else float(v) for v in q))
        W = lambda n: ob[n].evaluated_get(dg).matrix_world
        for n, c in CYLINDERS.items():
            A, B_ = W(c["base"]).translation, W(c["end"]).translation
            d = (B_ - A).length
            stroke[n] = [min(stroke[n][0], d), max(stroke[n][1], d)]
            for o in (n, c["rod"]):
                gap = max(gap, (W(o).to_3x3() @ Vector((0, -1, 0)) - (B_ - A).normalized()).length)
        j1 = W("BreakerRocker") @ ((P(*LINK_J) - P(*ROCKER)) * SC)
        j2 = W("BreakerLink") @ ((P(*LINK_J) - P(*LINK_B)) * SC)
        gap = max(gap, (j1 - j2).length)
    # nothing runs into anything: the arm's meshes at every joint's ends and between, but for the hinges themselves
    def clear(a, b, but, reach):
        def tree(n):
            m = ob[n].evaluated_get(dg).matrix_world
            vs = [m @ v.co for v in ob[n].data.vertices]
            return BVHTree.FromPolygons(vs, [p.vertices[:] for p in ob[n].data.polygons if all((vs[i] - but).yz.length > reach for i in p.vertices)])
        return not tree(a).overlap(tree(b))
    hits = []
    for b_ in np.linspace(*RANGE["boom"], 5):
        for s_ in np.linspace(*RANGE["stick"], 6):
            for k_ in np.linspace(*RANGE["bucket"], 6):
                dg = set_pose(float(b_), float(s_), float(k_))
                at = lambda n: ob[n].evaluated_get(dg).matrix_world.translation
                q = (round(float(b_)), round(float(s_)), round(float(k_)))
                hits += [(a, b, q) for a, b, c, d in (("Stick", "HammerHousing", at("HydraulicBreaker"), 0.0), ("Stick", "MountingBracket", at("HydraulicBreaker"), 0.42), ("Boom", "HammerHousing", at("HydraulicBreaker"), 0.0),
                         ("Boom", "Chisel", at("HydraulicBreaker"), 0.0), ("Boom", "Stick", at("Stick"), 0.48), ("StickCylinder", "Stick", at("StickRod"), 0.28), ("BreakerCylinder", "Stick", at("BreakerCylinder"), 0.28),
                         ("BreakerRod", "MountingBracket", at("BreakerRod"), 0.0), ("BoomCylinder_L", "Boom", at("BoomRod_L"), 0.28), ("BoomCylinder_L", "Cabin", at("BoomCylinder_L"), 0.0), ("Boom", "Cabin", at("Boom"), 0.0),
                         ("Boom", "Undercarriage", at("Boom"), 0.0), ("BoomCylinder_L", "LeftTrack", at("BoomCylinder_L"), 0.0)) if not clear(a, b, c, d)]
    rep["arm_poses_checked"] = 180
    assert not hits, hits[:6]
    set_pose()
    rep["cylinders_m (closed, open, barrel)"] = {n: [round(a, 3), round(b, 3), CYLINDERS[n]["barrel"]] for n, (a, b) in stroke.items()}
    rep["linkage_gap_m"] = round(gap, 5)
    assert gap < 2e-3, gap
    for n, (a, b) in stroke.items():
        L = CYLINDERS[n]["barrel"]
        assert a > L + 0.045 and b < 2 * L - 0.09, (n, a, b, L)
    # the chisel slides in its holder: at its full stroke still through it, and clear of the housing
    top = max(v.co.z for v in ob["Chisel"].data.vertices) + ob["Chisel"].location.z
    rep["chisel"] = {"stroke_m": round(STROKE * SC, 3), "in_the_holder_m": round(top - (min(v.co.z for v in ob["ToolHolder"].data.vertices) + ob["ToolHolder"].location.z), 3)}
    assert rep["chisel"]["in_the_holder_m"] > 0.25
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


# ================================================================== metadata: what the game's excavator loader and machine need
def metadata(rep, solids):
    v3 = lambda x: [round(x[1] * SC, 4), round(x[2] * SC, 4), round(x[0] * SC, 4)]  # (f, l, u) to the game's x, y, z
    rel = lambda a, b: v3(tuple(p - q for p, q in zip(a, b)))
    J = lambda k, speed, accel: {"start": {"boom": 28.0, "stick": -100.0, "bucket": -30.0}[k], "min": RANGE[k][0], "max": RANGE[k][1], "speed": speed, "accel": accel}
    m = lambda x: round(x * SC, 4)
    contacts = [[m(TRACK_L * s), 0, m(f)] for _, s in SIDES for f in ROLLERS + [IDLER[0], SPROCKET[0]]]
    return {
        "name": "ROCK BREAKER", "model": "RB-36", "asset": NAME + ".glb", "generator": NAME + ".py",
        "status": "the native game's RB-36 (native/src/machines/breaker_rig.hpp and Driven::breaker_spec hold these numbers; nothing reads this file); keys follow ExcavatorSpec, the Joint table and RigTracks of src/excavator.ts, src/excavatorModel.ts and native/src/machines/excavator*.hpp",
        "axes": "+x the driver's left, +y up, +z forward (towards the breaker); metres; origin on the ground under the slewing centre; the game's machine frame puts the track bottoms at y = -0.5",
        "spec": {"mass": 36000, "arm_mass": 5200, "arm_force": 230000, "swing_torque": 130000, "bucket_open": RANGE["bucket"][1], "note": "mass with the arm (5.2 t) and the breaker (3 t)"},
        "size": rep["size_m"],
        "joints_deg": {"boom": J("boom", 17, 32), "stick": J("stick", 22, 40), "bucket": J("bucket", 36, 70), "swing": {"start": 0, "min": None, "max": None, "speed": 23, "accel": 20},
                       "convention": "boom: pitch of foot to stick pin; stick: pitch of stick pin to breaker pin, less the boom's; bucket: pitch of breaker pin to the chisel's point, less the stick's; node.rotation.x = -(angle - rest)"},
        "rest_deg": {k: round(v, 3) for k, v in REST.items()},
        "nodes": {"under": "Undercarriage", "house": "UpperStructure", "boom": "Boom", "stick": "Stick", "bucket": "HydraulicBreaker", "rocker": "BreakerRocker", "hlink": "BreakerLink", "chisel": "Chisel",
                  "cab": "Cabin", "door": "CabinDoor", "engine": "EngineCompartment", "counterweight": "Counterweight", "tracks": ["LeftTrack", "RightTrack"]},
        "pivots": {"swing": v3(SWING), "boomFoot": v3(FOOT), "boomStick": v3(STICK), "bucket": v3(BUCKET), "rocker": v3(ROCKER), "linkJ": v3(LINK_J), "linkB": v3(LINK_B), "chisel": v3(CHISEL_AT)},
        "breaker": {"tipLocal": rel(TIP, BUCKET), "axis": [0, -1, 0], "stroke_m": m(STROKE), "blows_per_second": 6, "chisel_radius_m": m(0.098),
                    "hoses": {"pieces": HOSE_N, "on_the_stick": [rel(HOSE_A[s], STICK) for s in (1, -1)], "on_the_breaker": [rel(HOSE_B[s], BUCKET) for s in (1, -1)]}},
        "cylinders": {n: {**c, "closed_m": rep["cylinders_m (closed, open, barrel)"][n][0], "open_m": rep["cylinders_m (closed, open, barrel)"][n][1], "base_at": at, "end_at": to}
                      for (n, c), (at, to) in zip(CYLINDERS.items(), [(v3((a[0], a[1] * s, a[2])), v3((b[0], b[1] * s, b[2]))) for a, b, s in ((*BOOM_CYL, 1), (*BOOM_CYL, -1), (*STICK_CYL, 1), (BUCKET_CYL_A, LINK_J, 1))])},
        "tracks": {"halfSpan": m(TRACK_L), "shoeWidth": m(SHOE_W), "pitch": m(BELT.length / SHOES), "shoes": SHOES, "length": m(BELT.length),
                   "idler": {"y": m(IDLER[1]), "z": m(IDLER[0]), "r": m(0.62)}, "sprocket": {"y": m(SPROCKET[1]), "z": m(SPROCKET[0]), "r": m(0.62)}, "contacts": contacts,
                   "belt_pins_yz": [[m(u), m(f)] for f, u in (BELT.at(BELT.length * k / 96) for k in range(96))],
                   "wheel_radius": {"Sprocket": m(0.47), "Idler": m(0.47), "Roller": m(0.195), "Carrier": m(0.185)}},
        "clips": ["left_track_forward", "right_track_forward", "swing", "work_cycle", "hammer"],
        "materials": sorted({x.name for o in visual() if o.type == "MESH" for x in o.data.materials}),
        "triangles": {"drawn": rep["triangles_drawn"], "stored": rep["triangles_stored"]},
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
    # and by Blender's own importer: meshes, materials, size
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=os.path.join(OUT, NAME + ".glb"))
    ms = [o for o in bpy.data.objects if o.type == "MESH" and o.name in want]
    got = {m.name.split(".")[0] for m in bpy.data.materials if m.users}
    assert mats <= got, mats - got
    t = sum(sum(len(p.vertices) - 2 for p in o.data.polygons) for o in ms)
    assert abs(t - tris) <= tris * 0.002, (t, tris)
    return {"nodes": len(j["nodes"]), "meshes": len(j["meshes"]), "materials": len(j["materials"]), "images": len(j["images"]), "clips": {a["name"]: len(a["channels"]) for a in j["animations"]},
            "extensions": j.get("extensionsUsed", []), "worst_placement_error_m": round(max(err.values()), 6), "reimported_objects": len([o for o in bpy.data.objects if o.name in want]), "reimported_triangles": t}


if __name__ == "__main__":
    os.makedirs(TEXTURES, exist_ok=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.name = NAME
    M = Materials()
    part = lambda: Part(M)
    root = node(NAME, None, None, (0, 0, 0))
    build_undercarriage(root)
    upper = build_upper(root)
    build_cab(upper)
    boom = build_boom(upper)
    stick, rocker, link = build_stick(boom)
    bucket = build_breaker(stick)
    link.parent = bucket
    link.location = (P(*LINK_B) - P(*BUCKET)) * SC
    LR = (("_L", 1), ("_R", -1))
    build_cylinder("Boom", BOOM_CYL[0], bpy.data.objects["HydraulicCylinders"], SWING, BOOM_CYL[1], boom, FOOT, 0.155, 1.86, 0.085, LR)
    build_cylinder("Stick", STICK_CYL[0], boom, FOOT, STICK_CYL[1], stick, STICK, 0.150, 2.42, 0.115)
    build_cylinder("Breaker", BUCKET_CYL_A, stick, STICK, LINK_J, rocker, ROCKER, 0.135, 1.80, 0.115)
    drive_linkage(bucket, rocker, link)
    build_hoses(stick)
    solids = build_collision()
    rep = check()
    root["pivots"] = "each node's origin; +x left, +y up, +z forward; the arm's joints turn about x (positive lowers), the house about y"
    root["metadata"] = NAME + ".json"
    root["boom_deg"], root["stick_deg"], root["breaker_deg"] = (list(RANGE[k]) for k in ("boom", "stick", "bucket"))
    linkage = animate()
    scene.render.fps = 24
    scene.frame_start, scene.frame_end = 0, 216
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
    with open(os.path.join(OUT, NAME + ".json"), "w") as f:
        s = json.dumps(meta, indent=1)
        f.write(re.sub(r"\[\s+([-\d.,\s]+?)\s+\]", lambda m: "[" + re.sub(r"\s+", " ", m[1]) + "]", s) + "\n")
    # for the export only: the linkage's drivers become keys
    for n, k in linkage.items():
        bpy.data.objects[n].driver_remove("rotation_euler", 0)
        clip(bpy.data.objects[n], "work_cycle", rotation_euler=k)
    for o in bpy.data.objects:
        if o.animation_data:
            for t in o.animation_data.nla_tracks:
                t.mute = False
        o.select_set(o in vis)
    bpy.ops.export_scene.gltf(filepath=os.path.join(OUT, NAME + ".glb"), export_format="GLB", use_selection=True, export_extras=True, export_yup=True,
                              export_animation_mode="NLA_TRACKS", export_image_format="JPEG", export_image_quality=88, export_apply=False,
                              export_force_sampling=False, export_optimize_animation_size=True)
    rep["glb"] = verify(want, mats, rep["triangles_drawn"])
    rep["breaker"] = meta["breaker"]
    for x in ("blend", "glb", "json"):
        rep[x + "_mb"] = round(os.path.getsize(os.path.join(OUT, f"{NAME}.{x}")) / 1e6, 2)
    print(re.sub(r"\[\s+([-\d.,\s]+?)\s+\]", lambda m: "[" + re.sub(r"\s+", " ", m[1]) + "]", json.dumps(rep, indent=1)))
