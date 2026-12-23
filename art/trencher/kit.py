"""Modelling helpers for build_trencher.py: primitives gathered into one mesh per moving part, PBR materials, UVs.

Everything is written in the machine's own axes, metres: f forward (towards the digging end), l to the driver's left,
u up. In Blender that is (l, -f, u), which the glTF exporter turns into the game's axes: +x left, +y up, +z forward.
"""
import math
import bpy  # before bmesh: it brings it, when run as a module
import bmesh
import numpy as np
from mathutils import Matrix, Vector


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
    im.pack()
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


class Materials:
    """The machine's materials, by name; index = slot order."""

    def __init__(self, n=512):
        self.list = []
        big, mid, fine = _noise(n, 1, 6, 1), _noise(n, 6, 40, 2), _noise(n, 40, 200, 3)
        dirt = _smooth(big * 0.6 + mid * 0.4, 0.5, 0.75)
        chips = _smooth(mid * 0.7 + fine * 0.3, 0.90, 0.93)

        def coat(name, col, dirt_col, chip_col, rough, amount, metal=0.0, bump=2.0):
            c = np.array(col)[None, None] * (0.94 + 0.12 * _grey(big))
            c = c + (np.array(dirt_col) - c) * _grey(dirt) * amount
            c = c + (np.array(chip_col) - c) * _grey(chips) * 0.8
            orm = np.dstack([np.ones_like(big), np.clip(rough + dirt * 0.25 + (fine - 0.5) * 0.12, 0.05, 1), np.clip(metal + chips * 0.6, 0, 1)])
            self._pbr(name, _image(name + "_color", c), _image(name + "_orm", orm, True), _image(name + "_normal", _normal(fine * 0.25 + mid * 0.3 - chips * 0.2, bump), True))

        # sRGB values
        coat("paint_yellow", (0.97, 0.69, 0.03), (0.74, 0.52, 0.12), (0.40, 0.35, 0.28), 0.34, 0.16, bump=0.12)
        coat("paint_black", (0.135, 0.137, 0.142), (0.30, 0.26, 0.21), (0.42, 0.41, 0.40), 0.50, 0.16, bump=0.3)
        coat("steel_worn", (0.40, 0.385, 0.37), (0.27, 0.20, 0.14), (0.66, 0.65, 0.63), 0.42, 0.55, metal=0.85, bump=0.9)
        coat("track_steel", (0.17, 0.168, 0.165), (0.33, 0.27, 0.20), (0.50, 0.49, 0.47), 0.55, 0.35, metal=0.45, bump=0.9)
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
        self._plain("glass", (0.012, 0.016, 0.018), 0.0, 0.05, alpha=0.62)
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

    def mesh(self, name, pivot=(0, 0, 0), smooth=35, tile=1.0):
        """The finished mesh, its origin at the pivot: UVs projected from each face's own side, only the materials used."""
        bm = self.bm
        bmesh.ops.translate(bm, verts=bm.verts, vec=-P(*pivot))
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


class Loop:
    """A belt round two wheels (f, u, r) in the side plane; arc length runs up over the top towards the back wheel."""

    def __init__(self, front, back):
        (f0, u0, r0), (f1, u1, r1) = front, back
        d = math.hypot(f1 - f0, u1 - u0)
        base = math.atan2(u1 - u0, f1 - f0)
        g = math.acos((r0 - r1) / d)
        self.front, self.back = front, back
        # tangent points: angle of the normal, on the upper and lower sides (looking along +l, f to the left or right alike)
        self.up, self.dn = base - g, base + g
        if math.sin(self.up) < math.sin(self.dn):
            self.up, self.dn = self.dn, self.up
        self.run = math.sqrt(d * d - (r0 - r1) ** 2)
        wrap = lambda a: a % (2 * math.pi)
        self.a_back = wrap(self.dn - self.up)      # round the back wheel, top to bottom through behind
        self.a_front = 2 * math.pi - self.a_back
        self.length = 2 * self.run + r1 * self.a_back + r0 * self.a_front

    def at(self, s):
        """The point (f, u) at arc length s."""
        s %= self.length
        (f0, u0, r0), (f1, u1, r1) = self.front, self.back
        c = lambda w, a: (w[0] + w[2] * math.cos(a), w[1] + w[2] * math.sin(a))
        mix = lambda p, q, t: (p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t)
        if s < self.run:
            return mix(c(self.front, self.up), c(self.back, self.up), s / self.run)
        s -= self.run
        if s < r1 * self.a_back:
            return c(self.back, self.up + s / r1)
        s -= r1 * self.a_back
        if s < self.run:
            return mix(c(self.back, self.dn), c(self.front, self.dn), s / self.run)
        s -= self.run
        return c(self.front, self.dn + s / r0)

    def link(self, i, n, shift=0.0):
        """Link i of n: its middle (f, u) and its pitch angle, from the pins at both its ends."""
        p = self.length / n
        a, b = self.at((i + shift) * p), self.at((i + 1 + shift) * p)
        return ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2), math.atan2(b[1] - a[1], b[0] - a[0])
