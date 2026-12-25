"""The modelling kit of the Heavy Rock Handler 50T and its two grapples: textures, materials, mesh parts, tracks, cylinders,
clips, checks and export. It is the kit of the game's other machines made here (art/HydraulicBreakerExcavator), in a module of
its own because three assets share it.

Everything is written in the machine's own axes: f forward, l to the driver's left, u up. In Blender that is (l, -f, u), which
the glTF exporter turns into the game's axes: +x left, +y up, +z forward. Drawn at the design's size; what is written out is at
SC of it, in metres.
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

SC = 0.86
OUT = TEXTURES = M = None


def out_dir():
    a = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [a for a in sys.argv[1:] if not a.startswith("-") and not a.endswith(".py")]
    return os.path.abspath(a[0]) if a else os.path.dirname(os.path.abspath(__file__))


def begin(name):
    """An empty scene with the materials in it."""
    global OUT, TEXTURES, M
    OUT = out_dir()
    TEXTURES = os.path.join(OUT, "textures")
    os.makedirs(TEXTURES, exist_ok=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.name = name
    M = Materials()


def part():
    return Part(M)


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
        coat("grapple_steel", (0.225, 0.225, 0.230), (0.34, 0.27, 0.20), (0.60, 0.58, 0.55), 0.44, 0.40, metal=0.65, bump=0.7, worn=0.9)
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
        self._plain("interior", (0.035, 0.036, 0.040), 0.0, 0.8)
        self._plain("glass", (0.012, 0.016, 0.018), 0.0, 0.05, alpha=0.72)
        self._plain("lamp_clear", (0.85, 0.86, 0.84), 0.1, 0.12, emit=0.25)
        self._plain("lamp_warm", (0.95, 0.62, 0.22), 0.0, 0.15, emit=2.2)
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


Y, K, U, S = "paint_yellow", "paint_black", "undercarriage", "steel_worn"
G_, T_, W_ = "grapple_steel", "tool_steel", "marking_white"
SIDES = (("Left", 1), ("Right", -1))
both = lambda a, b, s: tuple(sorted((a * s, b * s)))
v3 = lambda x: [round(x[1] * SC, 4), round(x[2] * SC, 4), round(x[0] * SC, 4)]  # (f, l, u) to the game's x, y, z
rel = lambda a, b: v3(tuple(p - q for p, q in zip(a, b)))
met = lambda x: round(x * SC, 4)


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


def edges(line, side, off=0.0):
    """The upper (+1) or lower (-1) edge of a (f, u, height) line, moved out by off."""
    out = []
    for i, (f, u, h) in enumerate(line):
        a, b = line[max(i - 1, 0)], line[min(i + 1, len(line) - 1)]
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = (-(b[1] - a[1]) / d, (b[0] - a[0]) / d)
        out.append((f + n[0] * side * (h / 2 + off), u + n[1] * side * (h / 2 + off)))
    return out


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


def visual():
    c = bpy.data.collections.get("Collision")
    return [o for o in bpy.data.objects if c is None or o.name not in c.objects]


def col_solid(name, on, pivot, pts, col):
    """A convex solid that follows a part: wire-drawn, in the Collision collection; not in the .glb, its points are in the .json."""
    bm = bmesh.new()
    vs = [bm.verts.new((P(*x) - P(*pivot)) * SC) for x in pts]
    bmesh.ops.convex_hull(bm, input=vs)
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
    bmesh.ops.dissolve_limit(bm, angle_limit=math.radians(1), verts=bm.verts, edges=bm.edges)
    me = bpy.data.meshes.new("COL_" + name)
    bm.to_mesh(me)
    vol = bm.calc_volume()
    bm.free()
    ob = node("COL_" + name, me, bpy.data.objects[on], pivot, pivot, col)
    ob.display_type, ob.hide_render, ob.show_in_front = "WIRE", True, True
    return {"name": "COL_" + name, "node": on, "shape": "convex_hull", "points": [[round(v.co.x, 4), round(v.co.z, 4), round(-v.co.y, 4)] for v in me.vertices], "volume": round(abs(vol), 3)}


def triangles(obs):
    ms, drawn = {}, 0
    for o in obs:
        if o.type == "MESH":
            ms[o.data.name] = t = sum(len(p.vertices) - 2 for p in o.data.polygons)
            drawn += t
    return drawn, ms


def compact(x):
    return re.sub(r"\[\s+([-\d.,\s]+?)\s+\]", lambda m: "[" + re.sub(r"\s+", " ", m[1]) + "]", json.dumps(x, indent=1))


def clear(dg, a, b, but=None, reach=0.0):
    """No face of mesh a cuts one of b, but for a's faces within `reach` of the hinge `but` (seen from the side)."""
    ob = bpy.data.objects
    def tree(n):
        m = ob[n].evaluated_get(dg).matrix_world
        vs = [m @ v.co for v in ob[n].data.vertices]
        return BVHTree.FromPolygons(vs, [p.vertices[:] for p in ob[n].data.polygons if but is None or all((vs[i] - but).yz.length > reach for i in p.vertices)])
    return not tree(a).overlap(tree(b))


def save_all(name, meta, vis, frames, before_export=lambda: None):
    """The .blend (clips muted: they play on demand), the .json and the .glb, which is read back and compared."""
    scene = bpy.context.scene
    scene.render.fps, scene.frame_start, scene.frame_end = 24, 0, frames
    scene.frame_set(0)
    def mute(on):
        for o in bpy.data.objects:
            if o.animation_data:
                for t in o.animation_data.nla_tracks:
                    t.mute = on
    mute(True)
    bpy.context.view_layer.update()
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, name + ".blend"), compress=True)
    dg = bpy.context.evaluated_depsgraph_get()
    want = {o.name: (o.evaluated_get(dg).matrix_world.copy(), o.parent.name if o.parent else None) for o in vis}
    mats = {m.name for o in vis if o.type == "MESH" for m in o.data.materials}
    tris = triangles(vis)[0]
    with open(os.path.join(OUT, name + ".json"), "w") as f:
        f.write(compact(meta) + "\n")
    before_export()
    mute(False)
    names = {o.name for o in vis}
    for o in bpy.data.objects:
        o.select_set(o.name in names)
    bpy.ops.export_scene.gltf(filepath=os.path.join(OUT, name + ".glb"), export_format="GLB", use_selection=True, export_extras=True, export_yup=True,
                              export_animation_mode="NLA_TRACKS", export_image_format="JPEG", export_image_quality=88, export_apply=False,
                              export_force_sampling=False, export_optimize_animation_size=True)
    rep = verify(name, want, mats, tris)
    for x in ("blend", "glb", "json"):
        rep[x + "_mb"] = round(os.path.getsize(os.path.join(OUT, f"{name}.{x}")) / 1e6, 2)
    return rep


def verify(name, want, mats, tris):
    """The .glb read back: every node in its place under its parent, then through Blender's own importer."""
    b = open(os.path.join(OUT, name + ".glb"), "rb").read()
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
    bpy.ops.import_scene.gltf(filepath=os.path.join(OUT, name + ".glb"))
    ms = [o for o in bpy.data.objects if o.type == "MESH" and o.name in want]
    got = {m.name.split(".")[0] for m in bpy.data.materials if m.users}
    assert mats <= got, mats - got
    t = sum(sum(len(p.vertices) - 2 for p in o.data.polygons) for o in ms)
    assert abs(t - tris) <= tris * 0.002, (t, tris)
    return {"nodes": len(j["nodes"]), "meshes": len(j["meshes"]), "materials": len(j["materials"]), "images": len(j.get("images", [])), "clips": {a["name"]: len(a["channels"]) for a in j.get("animations", [])},
            "extensions": j.get("extensionsUsed", []), "worst_placement_error_m": round(max(err.values()), 6), "reimported_objects": len([o for o in bpy.data.objects if o.name in want]), "reimported_triangles": t}
