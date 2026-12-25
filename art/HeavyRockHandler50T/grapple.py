"""What the two grapples of the Heavy Rock Handler 50T share: the coupling that bolts to the machine's AttachmentMount, the
rotator, the upper housing, the jaws' hinges and cylinders, and the checks. RockGrapple.py and SortingGrapple.py give the jaws.

A grapple's origin is the middle of its coupling flange, on the rotator's axis; it hangs down from there (u negative). The jaws
swing in the f-u plane while the rotator is at 0: LeftJaw is the forward one, RightJaw the one towards the cab. A jaw's node at
rotation 0 is closed; opening turns LeftJaw by -open and RightJaw by +open about x.
"""
import kit
from kit import *

PORT = (-0.44, 0.15, -0.13)  # where a hose of the machine enters, each side (f, l, u)
HINGE = (0.45, -0.88)      # f (each side), u
HORN = (0.55, -0.50)       # the cylinder's rod end on the jaw, closed
CYL_BASE = (0.46, -0.54)   # its other end on the housing, across the middle
CYL_L = 0.22               # f-ward jaw's cylinder at +l, the other's at -l
RING_U = -0.20             # the rotator turns below this
RING = [(0.40 * math.cos(a), 0.40 * math.sin(a)) for a in (2 * math.pi * (k + 0.5) / 12 for k in range(12))]  # the coupling's bolts (f, l)
JAWS = (("LeftJaw", 1), ("RightJaw", -1))


def off(c, q):
    return (c[0] + q[0], c[1] + q[1], c[2] + q[2])


class Grapple:
    def __init__(self, name, parent, c, c_parent, jaw, open_deg, barrel, mass):
        """`jaw(p, teeth, extra, q, s)` draws a jaw on the side s of the axis; c: the coupling, in the machine's axes."""
        self.name, self.c, self.open_deg, self.mass = name, c, open_deg, mass
        self.prefix = "Rock" if name.startswith("Rock") else "Sorting"
        n = lambda x: self.prefix + x
        q = lambda f, l, u: off(c, (f, l, u))
        before = set(CYLINDERS)
        # ---- the coupling's lower half: flange, the rotator's fixed body, its motor, the ports
        p = part()
        p.cyl(q(0, 0, 0), q(0, 0, -0.065), 0.47, K, 40, bevel=0.012)
        bolts(p, [q(f, l, -0.065) for f, l in RING], (0, 0, -1), r=0.030, h=0.028)
        p.cyl(q(0, 0, -0.06), q(0, 0, -0.195), 0.33, K, 36, bevel=0.012)
        for a in (0.9, 2.24, 4.04, 5.38):  # ribs under the flange
            d, e = (math.cos(a), math.sin(a)), (-math.sin(a) * 0.014, math.cos(a) * 0.014)
            tri = [(0.31, -0.06), (0.45, -0.06), (0.31, -0.18)]
            p.loft([q(r * d[0] + e[0], r * d[1] + e[1], u) for r, u in tri], [q(r * d[0] - e[0], r * d[1] - e[1], u) for r, u in tri], K, 0)
        for s in (-1, 1):  # the oil's ways in: the machine's hoses end here
            f, l, u = PORT
            p.box((c[0] + f + 0.03, c[0] + f + 0.16), both(l - 0.055, l + 0.055, s), (c[2] - 0.185, c[2] - 0.075), K, 0.01)
            p.cyl(q(f + 0.04, l * s, u), q(f, l * s, u), 0.040, S, 6)
        self.root = node(name, p.mesh(name, c), parent, c, c_parent)
        # ---- the rotator: a slewing ring that turns with all below it
        R = q(0, 0, RING_U)
        r = part()
        r.cyl(q(0, 0, -0.20), q(0, 0, -0.225), 0.37, S, 36)
        r.cyl(q(0, 0, -0.222), q(0, 0, -0.335), 0.445, Y, 40, bevel=0.014)
        teeth = 48
        prof = [(c[0] + d * math.cos(a), d * math.sin(a)) for k in range(teeth) for a, d in ((2 * math.pi * (k + 0.1) / teeth, 0.395), (2 * math.pi * (k + 0.3) / teeth, 0.425), (2 * math.pi * (k + 0.6) / teeth, 0.425), (2 * math.pi * (k + 0.8) / teeth, 0.395))]
        r.prism_u([(f, l + c[1]) for f, l in prof], (c[2] - 0.222, c[2] - 0.200), S, 0)
        for k in range(16):
            a = 2 * math.pi * k / 16
            r.bolt(q(0.443 * math.cos(a), 0.443 * math.sin(a), -0.278), (math.cos(a), math.sin(a), 0), r=0.024, h=0.018)
        self.rot = node(n("Rotator"), r.mesh(n("Rotator"), R), self.root, R, c)
        # ---- the upper housing: a top plate, two cheeks with the hinges, a web between the cylinders
        h = part()
        h.cyl(q(0, 0, -0.333), q(0, 0, -0.395), 0.49, K, 40, bevel=0.012)
        bolts(h, [q(0.455 * math.cos(a), 0.455 * math.sin(a), -0.395) for a in (2 * math.pi * k / 12 for k in range(12))], (0, 0, -1), r=0.022)
        H, B = HINGE, CYL_BASE
        for s in (-1, 1):
            cheek = hull2(disc((H[0], H[1]), 0.21, 18) + disc((-H[0], H[1]), 0.21, 18) + [(-0.60, -0.50), (0.60, -0.50), (0.42, -0.385), (-0.42, -0.385)])
            sq = [(c[0] + f, c[2] + u) for f, u in cheek]
            h.prism(sq, both(0.335, 0.415, s), G_, 0.014)
            inner = [(c[0] + f, c[2] + u) for f, u in ((-0.22, -0.56), (0.22, -0.56), (0.17, -0.90), (-0.17, -0.90))]
            h.prism(inner, both(0.410, 0.432, s), G_, 0.008)  # a doubler with its bolts
            bolts(h, [q(f, 0.432 * s, u) for f, u in ((-0.16, -0.61), (0.16, -0.61), (-0.125, -0.85), (0.125, -0.85))], (0, s, 0), r=0.024, h=0.02)
            for g in (-1, 1):
                h.cyl(q(g * B[0], 0.33 * s, B[1]), q(g * B[0], 0.424 * s, B[1]), 0.085, K, 16, bevel=0.008)
                h.cyl(q(g * B[0], 0.42 * s, B[1]), q(g * B[0], 0.434 * s, B[1]), 0.052, S, 12, bevel=0.005)
                h.cyl(q(g * H[0], 0.410 * s, H[1]), q(g * H[0], 0.436 * s, H[1]), 0.185, K, 22, bevel=0.008)
        h.box((c[0] - 0.26, c[0] + 0.26), (-0.11, 0.11), (c[2] - 0.98, c[2] - 0.385), G_, 0.014)
        for g in (-1, 1):
            # the pin of the other jaw's cylinder: from the cheek to a lug on the web, clear of this side's horn
            h.cyl(q(g * B[0], -g * 0.36, B[1]), q(g * B[0], -g * 0.100, B[1]), 0.045, S, 14)
            lug = [(c[0] + f, c[2] + u) for f, u in hull2(disc((g * B[0], B[1]), 0.075, 12) + [(g * 0.22, -0.46), (g * 0.22, -0.70)])]
            h.prism(lug, both(0.108, 0.150, -g), G_, 0.006)
        h.box((c[0] - 0.24, c[0] + 0.24), (-0.36, 0.36), (c[2] - 1.02, c[2] - 0.965), G_, 0.012)  # the floor between the cheeks
        for g in (-1, 1):  # pipes from the swivel to the cylinders
            h.tube([q(-0.06 * g, 0.10 * g, -0.42), q(-0.07 * g, 0.140 * g, -0.45), q(-0.10 * g, 0.140 * g, -0.74), q(-0.24 * g, 0.140 * g, -0.74)], 0.020, S, 6, 3)
        self.housing = node(n("UpperHousing"), h.mesh(n("UpperHousing"), R), self.rot, R, R)
        # ---- the jaws, each on its hinge
        cyl = node(n("HydraulicCylinders"), None, self.housing, R, R)
        self.jaws = []
        for (jn, s) in JAWS:
            piv = q(s * H[0], 0, H[1])
            p, t, x = part(), part(), part()
            at = lambda f, l, u, s=s: q(s * f, l, u)
            # the hinge: a tube on its pin, the horn the cylinder pushes, keyed to the arms outside the cheeks
            p.cyl(at(H[0], -0.325, H[1]), at(H[0], 0.325, H[1]), 0.150, G_, 22, bevel=0.010)
            p.cyl(at(H[0], -0.66, H[1]), at(H[0], 0.66, H[1]), 0.080, S, 18)
            for k in (-1, 1):
                y = CYL_L * s
                horn = [(c[0] + s * f, c[2] + u) for f, u in hull2(disc(HORN, 0.088, 14) + disc(H, 0.150, 14))]
                p.prism(horn, tuple(sorted((y + k * 0.062, y + k * 0.098))), G_, 0.006)
            p.cyl(at(HORN[0], CYL_L * s - 0.105, HORN[1]), at(HORN[0], CYL_L * s + 0.105, HORN[1]), 0.042, S, 12)
            jaw(p, t, x, at, s)
            j = node(n(jn), p.mesh(n(jn), piv), self.housing, piv, R)
            node(n(jn) + ("Teeth" if self.prefix == "Rock" else "Tines"), t.mesh(n(jn) + "Teeth", piv), j, piv, piv)
            if len(x.bm.verts):
                node(n(jn) + "Wear", x.mesh(n(jn) + "Wear", piv), j, piv, piv)
            else:
                x.bm.free()
            self.jaws.append((j, s))
            build_cylinder(n(jn), q(-s * B[0], CYL_L * s, B[1]), cyl, R, q(s * HORN[0], CYL_L * s, HORN[1]), j, piv, 0.074, barrel, 0.055)
        self.cyl = [k for k in CYLINDERS if k not in before]

    def objects(self):
        return [self.root] + list(self.root.children_recursive)

    def pose(self, open_=None, turn=0.0):
        """Opening in degrees (0: closed), the rotator's turn."""
        for j, s in self.jaws:
            j.rotation_euler.x = -s * math.radians(self.open_deg * 0.45 if open_ is None else open_)
        self.rot.rotation_euler.z = math.radians(turn)
        bpy.context.view_layer.update()
        return bpy.context.evaluated_depsgraph_get()

    def check(self, tip):
        """Tried over the whole opening: cylinders in their barrels, nothing cutting anything. tip: (f, u) of the points, closed."""
        ob, rep = bpy.data.objects, {}
        stroke = {n: [9.0, 0.0] for n in self.cyl}
        n = lambda x: self.prefix + x
        for a in np.linspace(0, self.open_deg, 12):
            dg = self.pose(float(a))
            W = lambda k: ob[k].evaluated_get(dg).matrix_world
            for k in self.cyl:
                c = CYLINDERS[k]
                d = (W(c["end"]).translation - W(c["base"]).translation).length
                stroke[k] = [min(stroke[k][0], d), max(stroke[k][1], d)]
                for o in (k, c["rod"]):
                    v = (W(c["end"]).translation - W(c["base"]).translation).normalized()
                    assert (W(o).to_3x3() @ Vector((0, -1, 0)) - v).length < 2e-3, (o, a)
            hits = []
            for jn, s in JAWS:
                j = ob[n(jn)]
                at = W(n(jn)).translation
                kids = [j.name] + [o.name for o in j.children if o.type == "MESH" and not o.name.startswith("COL_") and not o.name.endswith("Rod")]
                for m in kids:
                    hits += [(m, x, round(float(a))) for x in (n("UpperHousing"), n("Rotator"), self.name) if not clear(dg, m, x, at, 0.30 * SC)]
                    hits += [(m, x, round(float(a))) for x in self.cyl if not clear(dg, m, x, at, 0.62 * SC)]
                if s > 0:
                    hits += [(m, o, round(float(a))) for m in kids for o in [x.replace("Left", "Right") for x in kids] if not clear(dg, m, o)]
            assert not hits, hits
        for k, (a, b) in stroke.items():
            L = CYLINDERS[k]["barrel"]
            assert a > L + 0.02 * SC and b < 2 * L - 0.08 * SC, (k, a, b, L)
        opening = lambda a: 2 * SC * (HINGE[0] + (tip[0] - HINGE[0]) * math.cos(math.radians(a)) - (tip[1] - HINGE[1]) * math.sin(math.radians(a)))
        rep["opening_m"] = {str(round(a)): round(opening(a), 2) for a in (0, self.open_deg / 2, self.open_deg)}
        rep["cylinders_m (closed, open, barrel)"] = {k: [round(a, 3), round(b, 3), CYLINDERS[k]["barrel"]] for k, (a, b) in stroke.items()}
        # the rotator: a full turn moves nothing off its axis
        for a in range(0, 360, 45):
            dg = self.pose(None, a)
            d = ob[n("Rotator")].evaluated_get(dg).matrix_world.translation - ob[self.name].evaluated_get(dg).matrix_world.translation
            assert abs(d.x) + abs(d.y) < 1e-5 or ob[self.name].parent, a
        self.pose()
        rep["rotator_deg_checked"] = "0-360"
        return rep

    def solids(self, jaw_solids, col):
        """The housing, and each jaw as convex pieces: jaw_solids = [(name, [(f, u)...], half width)] for the forward jaw."""
        c, n = self.c, lambda x: self.prefix + x
        R = off(c, (0, 0, RING_U))
        out = [col_solid(n("Housing"), n("UpperHousing"), R, [off(c, (f, l, u)) for u, a in ((-0.02, 0.47), (-0.40, 0.49), (-1.02, 0.42)) for f in (-a, a) for l in (-0.43, 0.43)], col)]
        for jn, s in JAWS:
            for k, pts, w in jaw_solids:
                out.append(col_solid(f"{n(jn)}_{k}", n(jn), off(c, (s * HINGE[0], 0, HINGE[1])), [off(c, (s * f, l, u)) for f, u in pts for l in (-w, w)], col))
        return out

    def animate(self):
        """Clips: `rotate`, a full turn; `jaws`, open, closed and back, the cylinders baked in for viewers without constraints."""
        ob = bpy.data.objects
        self.pose()
        clip(self.rot, "rotate", rotation_euler=[(fr, (0, 0, 2 * math.pi * fr / 96)) for fr in range(0, 97, 8)])
        half = self.open_deg * 0.45
        way = [(0, half), (24, self.open_deg), (60, 0.0), (72, 0.0), (96, half)]
        names = [j.name for j, _ in self.jaws] + [x for k in self.cyl for x in (k, CYLINDERS[k]["rod"])]
        keys = {k: [] for k in names}
        for fr in range(0, 97, 4):
            a, b = next((x, y) for x, y in zip(way, way[1:]) if x[0] <= fr <= y[0])
            t = (fr - a[0]) / (b[0] - a[0])
            dg = self.pose(a[1] + (b[1] - a[1]) * t * t * (3 - 2 * t))
            for k in names:
                e = ob[k].evaluated_get(dg)
                keys[k].append((fr, tuple((e.parent.matrix_world.inverted() @ e.matrix_world).to_euler("XYZ"))))
        self.pose()
        for k, v in keys.items():
            clip(ob[k], "jaws", rotation_euler=v)

    def meta(self, tip, grip, solids):
        n = lambda x: self.prefix + x
        c = self.c
        cyl = {}
        for (jn, s), k in zip(JAWS, self.cyl):
            cyl[k] = {**CYLINDERS[k], "base_from_the_coupling": v3((-s * CYL_BASE[0], CYL_L * s, CYL_BASE[1])), "end_from_the_coupling_closed": v3((s * HORN[0], CYL_L * s, HORN[1]))}
        return {
            "mount": {"node": "AttachmentMount", "origin": "the middle of the coupling flange, on the rotator's axis", "bolts_on_radius_m": met(0.40), "bolts": 12, "ports_from_the_coupling": [v3((PORT[0], PORT[1] * s, PORT[2])) for s in (1, -1)]},
            "mass_kg": self.mass,
            "nodes": {"root": self.name, "rotator": n("Rotator"), "housing": n("UpperHousing"), "left_jaw": n("LeftJaw"), "right_jaw": n("RightJaw")},
            "rotator": {"at": v3((0, 0, RING_U)), "axis": [0, 1, 0], "min": None, "max": None, "speed_deg": 60},
            "jaws": {"left_at": v3((HINGE[0], 0, HINGE[1])), "right_at": v3((-HINGE[0], 0, HINGE[1])), "axis": [1, 0, 0], "open_deg": self.open_deg, "speed_deg": 40,
                     "convention": "0: closed; LeftJaw.rotation.x = -open, RightJaw.rotation.x = +open", "tip_closed": v3((tip[0], 0, tip[1])), "grip_centre": v3((0, 0, grip))},
            "cylinders": cyl,
            "collision": {"frame": "points from the node's own origin, in the game's axes", "solids": solids},
        }


def standalone(name, make, tip, grip, jaw_solids, title):
    """A grapple alone: its .blend, .glb and .json."""
    kit.begin(name)
    col = bpy.data.collections.new("Collision")
    bpy.context.scene.collection.children.link(col)
    g = make(None, (0, 0, 0), (0, 0, 0))
    solids = g.solids(jaw_solids, col)
    rep = g.check(tip)
    vis = g.objects()
    vis = [o for o in vis if not o.name.startswith("COL_")]
    own = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(own)
    for o in vis:
        bpy.context.scene.collection.objects.unlink(o)
        own.objects.link(o)
    lo, hi = bounds(g.pose(0), vis)
    rep["size_closed_m"] = [round(float(x), 2) for x in (hi - lo)[[1, 0, 2]]]
    g.animate()
    drawn, ms = triangles(vis)
    rep["triangles"] = {"drawn": drawn, "by_mesh": dict(sorted(ms.items(), key=lambda x: -x[1])[:8])}
    rep["coplanar"] = {m.name: x[:6] for m in {o.data for o in vis if o.type == "MESH"} if (x := coplanar(m))}
    g.root["metadata"] = name + ".json"
    meta = {"name": title, "asset": name + ".glb", "generator": name + ".py",
            "axes": "+x the driver's left, +y up, +z forward; metres", **g.meta(tip, grip, solids), "opening_m": rep["opening_m"], "clips": ["rotate", "jaws"], "triangles": drawn,
            "materials": sorted({x.name for o in vis if o.type == "MESH" for x in o.data.materials})}
    rep["glb"] = save_all(name, meta, vis, 96)
    print(compact(rep))
