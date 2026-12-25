"""Walker Mk II, four-track industrial excavator: python3 Walker_MkII.py [folder]

The walker's own upper works (house, cab, arm, bucket: public/models/walker.glb, "Interplanetary Excavator" by Nordban, CC BY-NC
4.0) at the size the game has them, on a new chassis with four identical track modules, each on its own arm, spring and damper.
Writes Walker_MkII.blend, .glb, .json and textures/. export_game.py makes the game's model of the .blend.

Axes and helpers: ../HeavyRockHandler50T/kit.py (f forward, l left, u up; metres; the ground is u = 0, the slewing centre f = l = 0).
Each track module can be posed in Blender: the custom properties `heave` (m, up) and `pitch` (deg, nose up) of <corner>TrackModule.
"""
import json
import math
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "HeavyRockHandler50T"))
import kit  # noqa: E402  (brings bpy)
import bpy  # noqa: E402
import bmesh  # noqa: E402
import numpy as np  # noqa: E402
from mathutils import Matrix, Vector  # noqa: E402

kit.SC = 1.0
kit.out_dir = lambda: os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else HERE
from kit import Belt, K, P, S, U, Y, bolts, both, bounds, clip, compact, coplanar, disc, hull2, node, part, triangles, v3  # noqa: E402

NAME = "Walker_MkII"
SOURCE = os.path.join(HERE, "..", "..", "public", "models", "walker.glb")
GROUND = 2.15                                    # the walker's own origin above the ground, on tracks
# ------------------------------------------------------------------ the upper works' pins, from walker_rig.hpp (file units)
FILE = lambda x, y, z: (-(z + 0.97) * 0.3, -(x - 0.03) * 0.3, y * 0.3 + GROUND)   # to (f, l, u)
ARM_X = -2.3
SWING = FILE(0.03, 3.0, -0.97)
FOOT, STICK, BUCKET = FILE(ARM_X, 6.0, -0.8), FILE(ARM_X, 18.59, -22.67), FILE(ARM_X, 17.85, -38.7)
ROCKER, LINK_J, LINK_B = FILE(ARM_X, 18.33, -36.1), FILE(ARM_X, 22.77, -35.34), FILE(ARM_X, 20.63, -38.72)
CYL = {"BoomCylinder_L": ("cylBoomA", (0.59, 4.13, -4.74), (0.59, 13.93, -10.03), "UpperBody", "Boom"),
       "BoomCylinder_R": ("cylBoomB", (-5.13, 4.13, -4.74), (-5.13, 13.93, -10.03), "UpperBody", "Boom"),
       "StickCylinder_L": ("cylStickA", (-3.46, 17.9, -5.6), (-3.46, 21.65, -17.2), "Boom", "Stick"),
       "StickCylinder_R": ("cylStickB", (-1.05, 17.9, -5.6), (-1.05, 21.65, -17.2), "Boom", "Stick"),
       "BucketCylinder_L": ("cylBucketA", (-3.47, 23.12, -24.12), (-3.47, 22.77, -35.34), "Stick", "BucketRocker"),
       "BucketCylinder_R": ("cylBucketB", (-1.11, 23.12, -24.12), (-1.11, 22.77, -35.34), "Stick", "BucketRocker")}
# ------------------------------------------------------------------ one track module, from its own middle on the ground
BASE_F, GAUGE = 2.85, 2.60                       # its middle: fore and aft, and out from the machine's
WHEEL, WHEEL_R = (1.75, 0.80), 0.60              # sprocket (aft) and idler (forward): (f, u), belt radius
ROLLERS, ROLLER_U, ROLLER_R = [-1.10, -0.55, 0.0, 0.55, 1.10], 0.37, 0.27
CARRIERS, CARRIER_U, CARRIER_R = [-0.75, 0.75], 1.56, 0.20
BELT = Belt([(-WHEEL[0], WHEEL[1], WHEEL_R), (WHEEL[0], WHEEL[1], WHEEL_R)] + [(f, ROLLER_U, ROLLER_R) for f in ROLLERS] + [(f, CARRIER_U, CARRIER_R) for f in CARRIERS])
SHOES, SHOE_W, SOLE = 46, 1.24, 0.10             # the shoe's lug ends SOLE under the belt's line
TRUNNION = 0.62                                  # what the module turns about, on its arm
ARM_F, ARM_U, ARM_L = 1.50, 1.15, -0.79          # the arm's pin on the chassis: towards the machine's middle, height, inwards
TRAVEL, PITCH = 0.22, 12.0                       # each way (m, deg): both at once only within an ellipse, as its stops allow
SPRING = ((0.17, 0.37, 1.38), (0.42, 0.37, 0.86))     # eyes: on the chassis, on the module (f, l outwards, u)
DAMPER = ((-0.17, 0.37, 1.38), (-0.90, 0.37, 0.90))
CORNERS = (("FrontLeft", 1, 1), ("FrontRight", 1, -1), ("RearLeft", -1, 1), ("RearRight", -1, -1))
ARM_LEN = math.hypot(ARM_F, ARM_U - TRUNNION)
ARM_REST = math.asin((TRUNNION - ARM_U) / ARM_LEN)


# ================================================================== the walker's own parts
def read_source():
    d = open(SOURCE, "rb").read()
    n = struct.unpack("<I", d[12:16])[0]
    j, B = json.loads(d[20:20 + n]), d[28 + n:]
    def acc(i):
        a = j["accessors"][i]
        v = j["bufferViews"][a["bufferView"]]
        dt = {5126: np.float32, 5123: np.uint16, 5121: np.uint8, 5125: np.uint32}[a["componentType"]]
        c = {"SCALAR": 1, "VEC3": 3, "VEC4": 4}[a["type"]]
        st = v.get("byteStride") or c * np.dtype(dt).itemsize
        x = np.stack([np.frombuffer(B, dt, c, v.get("byteOffset", 0) + a.get("byteOffset", 0) + k * st) for k in range(a["count"])])
        return x if dt == np.float32 or c == 1 else x / np.iinfo(dt).max
    out = {}
    for nd in j["nodes"]:
        p = j["meshes"][nd["mesh"]]["primitives"][0]
        out[nd["name"]] = (acc(p["attributes"]["POSITION"]).astype(float), acc(p["attributes"]["COLOR_0"])[:, :3].astype(float), acc(p["indices"]).reshape(-1, 3).astype(int))
    return out


def material_of(c):
    """The paint or the steel a face was coloured as (linear colour): the game's own rule finds the paint by its hue."""
    r, g, b = (x ** (1 / 2.2) for x in c)
    hi, lo = max(r, g, b), min(r, g, b)
    if hi - lo > 0.17 and r >= g >= b:
        return Y
    return K if hi < 0.34 else "grapple_steel" if hi < 0.44 else S


def original(name, faces, pivot, flat=None):
    """A mesh of some faces of one of the walker's parts, its own colours kept beside the materials; origin at pivot (f, l, u)."""
    V, C, I = name
    W, idx = {}, []
    for v in V:
        idx.append(W.setdefault(tuple(np.round(v, 3)), len(W)))
    bm = bmesh.new()
    vs = [bm.verts.new(P(*FILE(*v)) - P(*pivot)) for v in W]
    bm.faces.ensure_lookup_table()
    col = bm.loops.layers.float_color.new("Col")
    used = []
    for k in faces:
        t = [idx[i] for i in I[k]]
        if len(set(t)) < 3 or bm.faces.get([vs[i] for i in t]):
            continue
        f = bm.faces.new([vs[i] for i in t])
        m = flat or material_of(C[I[k]].mean(0))
        if m not in used:
            used.append(m)
        f.material_index = used.index(m)
        for lp, i in zip(f.loops, I[k]):
            lp[col] = (*C[i], 1.0)
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
    uv = bm.loops.layers.uv.new("UVMap")
    bm.normal_update()
    for f in bm.faces:
        a, b = ((1, 2), (0, 2), (0, 1))[max(range(3), key=lambda q: abs(f.normal[q]))]
        for lp in f.loops:
            c = lp.vert.co + P(*pivot)
            lp[uv].uv = (c[a], c[b])
    me = bpy.data.meshes.new("original")
    bm.to_mesh(me)
    bm.free()
    for m in used:
        me.materials.append(kit.M.list[kit.M.index[m]])
    me.shade_smooth()
    me.set_sharp_from_angle(angle=math.radians(32))
    return me


# The cab's glass is a skin of the house mesh: rows and columns of points round the front and both sides (file units).
GLASS_EDGE = [(z, y) for z, y in ((-4.18, 8.27), (-4.18, 8.99), (-3.24, 9.96), (-2.29, 10.94), (-2.29, 12.69), (-2.29, 13.27), (-3.14, 13.90))]


def cab_glass(house):
    """The house's faces, sorted: glass, those of the bare room behind it, the rest. Its side windows' cut-off corners are squared."""
    V, C, I = house
    q = np.round(V, 2)
    edge = {(round(z, 1), round(y, 1)) for z, y in GLASS_EDGE}
    def on_glass(v):
        x, y, z = v
        if not 8.2 < y < 13.95:
            return False
        if min(abs(x - 2.35), abs(x - 6.65)) < 0.015:
            return (round(z, 1), round(y, 1)) in edge or (round(z + 0.01, 1), round(y, 1)) in edge
        return 2.6 < x < 6.4 and -6.95 < z < -5.05
    n = np.cross(q[I[:, 1]] - q[I[:, 0]], q[I[:, 2]] - q[I[:, 0]])
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-9)[:, None]
    glass, room, rest = [], [], []
    for k, t in enumerate(I):
        p = q[t]
        c = p.mean(0)
        inside = p[:, 1].min() > 7.9 and p[:, 1].max() < 14.6 and p[:, 2].min() > -6.8 and p[:, 2].max() < -1.4
        out = n[k] @ (c - np.array([4.5, 11, -3.2]))
        if all(on_glass(v) for v in p) and out > 0 and abs(n[k][1]) < 0.75:
            glass.append(k)
        elif inside and ((n[k][0] > 0.85 and p[:, 0].max() < 2.7 and p[:, 0].min() > 2.3) or (n[k][0] < -0.85 and p[:, 0].min() > 6.6 and p[:, 0].max() < 6.7)):
            room.append(k)
        else:
            rest.append(k)
    # square the windows' lower rear corner, and their upper one: the ring of points on the wall, the glass and the reveal between
    V = V.copy()
    for i, (x, y, z) in enumerate(q):
        if min(abs(x - a) for a in (2.17, 2.35, 6.65, 6.66, 6.84)) > 0.012:
            continue
        if abs(z + 2.3) < 0.03 and abs(y - 10.94) < 0.02:
            V[i][1] = 9.15
        elif abs(z + 3.24) < 0.03 and abs(y - 9.96) < 0.02:
            V[i][1] = 9.13
        elif abs(z + 3.145) < 0.03 and abs(y - 13.9) < 0.02:
            V[i][2] = -2.45
    # the walls beside them, cut the other way so that no face folds over
    find = lambda x, y, z: min(range(len(V)), key=lambda i: (q[i][0] - x) ** 2 + (q[i][1] - y) ** 2 + (q[i][2] - z) ** 2)
    def swap(old, new):
        ids = [k for k in rest if any(all(min(np.abs(v - np.array(o)).max() for v in q[I[k]]) < 0.03 for o in t) for t in old)]
        assert len(ids) == len(old), (ids, old)
        for k, t in zip(ids, new):
            I[k] = [find(*o) for o in t]
    a, b, c, d, e = (2.17, 10.94, -2.29), (2.17, 8.99, -4.18), (2.17, 9.96, -1.92), (2.17, 8.99, -1.92), None
    swap([(a, b, c), (b, d, c)], [(a, b, d), (a, d, c)])
    a, b, c, d = (6.84, 10.94, -2.3), (6.83, 8.27, -4.99), (6.84, 10.94, -1.92), (6.84, 8.27, -1.92)
    swap([(c, d, b), (c, b, a)], [(c, d, a), (d, b, a)])
    return (V, C, I), glass, room, rest


def build_upper(root, src):
    """House, cab, engine deck and arm: the walker's, on the walker's own pins."""
    house, glass, room, rest = cab_glass(src["house"])
    V, _, I = house
    mid = V[I].mean(1)
    cab = [k for k in rest if 2.0 < mid[k][0] < 7.0 and mid[k][1] > 7.6 and mid[k][2] < 1.5]
    deck = [k for k in rest if mid[k][0] < -1.6 and k not in set(cab)]
    body = sorted(set(rest) - set(cab) - set(deck))
    upper = node("UpperBody", original(house, body, SWING), root, SWING)
    node("EngineCompartment", original(house, deck, SWING), upper, SWING, SWING)
    c = node("OperatorCabin", original(house, cab, SWING), upper, SWING, SWING)
    node("CabinGlass", original(house, glass, SWING, "glass"), c, SWING, SWING)
    # the glass's edge, a rubber seal all round it, in one piece; the seat and the levers behind it
    p = part()
    side = lambda x: [(x, y, z) for z, y in ((-3.24, 9.16), (-2.32, 9.18), (-2.32, 12.0), (-2.45, 13.86))]
    sill = [(2.64, 9.16, -5.38), (3.16, 9.16, -5.76), (3.95, 9.16, -5.92), (4.85, 9.16, -5.92), (5.85, 9.16, -5.76), (6.35, 9.16, -5.38)]
    head = [(6.33, 13.87, -5.87), (5.83, 13.87, -6.19), (4.85, 13.87, -6.49), (3.95, 13.87, -6.49), (3.18, 13.87, -6.25), (2.67, 13.87, -5.87)]
    ring = sill + side(6.67) + head + side(2.34)[::-1]
    p.tube([FILE(*x) for x in ring + ring[:1]], 0.022, "rubber", 6, 0)
    # the sill all three panes stand on, level round the cab
    plan = [(2.27, -4.05), (2.27, -5.10), (2.58, -5.46), (3.12, -5.84), (3.93, -6.01), (4.87, -6.01), (5.89, -5.84), (6.41, -5.46), (6.74, -5.10), (6.74, -4.05)]
    q = part()
    q.loft(*([FILE(x, y, z) for x, z in plan] for y in (8.10, 9.10)), Y, 0.012)
    node("CabinSill", q.mesh("CabinSill", SWING), c, SWING, SWING)
    f, l, u = FILE(4.5, 8.20, -3.6)
    p.box((f - 0.26, f + 0.26), (l - 0.26, l + 0.26), (u + 0.42, u + 0.56), "interior", 0.03)
    p.prism([(f - 0.24, u + 0.50), (f - 0.12, u + 0.50), (f - 0.26, u + 1.22), (f - 0.38, u + 1.20)], (l - 0.25, l + 0.25), "interior", 0.03)
    p.box((f - 0.16, f + 0.16), (l - 0.16, l + 0.16), (u + 0.02, u + 0.44), K, 0.02)
    for s in (-1, 1):
        p.box((f - 0.20, f + 0.30), both(l * s + 0.28, l * s + 0.40, s) if s > 0 else (l - 0.40, l - 0.28), (u + 0.62, u + 0.70), K, 0.015)
        p.cyl((f + 0.24, l + 0.34 * s, u + 0.68), (f + 0.28, l + 0.34 * s, u + 0.92), 0.022, "rubber", 8)
    p.box((f + 0.42, f + 0.55), (l - 0.46, l - 0.12), (u + 0.62, u + 0.92), K, 0.02)
    node("CabinInterior", p.mesh("CabinInterior", SWING), c, SWING, SWING)
    every = lambda n: range(len(src[n][2]))
    arm = node("BoomAssembly", None, upper, FOOT, SWING)
    boom = node("Boom", original(src["boom"], every("boom"), FOOT), arm, FOOT, FOOT)
    stick = node("Stick", original(src["stick"], every("stick"), STICK), boom, STICK, FOOT)
    bucket = node("Bucket", original(src["bucket"], every("bucket"), BUCKET), stick, BUCKET, STICK)
    node("BucketRocker", original(src["rocker"], every("rocker"), ROCKER), stick, ROCKER, STICK)
    node("BucketLink", original(src["hlink"], every("hlink"), LINK_B), bucket, LINK_B, BUCKET)
    at = {"UpperBody": SWING, "Boom": FOOT, "Stick": STICK, "BucketRocker": ROCKER}
    for name, (key, a, b, on, to) in CYL.items():
        a, b = FILE(*a), FILE(*b)
        ob = node(name, original(src[key], every(key), a), bpy.data.objects[on], a, at[on])
        eye = node(name + "_End", None, bpy.data.objects[to], b, at[to])
        ob["reaches"] = eye.name
    return upper


# ================================================================== the chassis
def build_chassis(src):
    base = original(src["base"], range(len(src["base"][2])), (0, 0, 0))
    root = node("MainChassis", base, bpy.data.objects[NAME], (0, 0, 0))
    p = part()
    for s in (-1, 1):  # two girders under the base, and a housing in each of its four sockets
        p.prism([(-3.18, 1.04), (3.18, 1.04), (3.18, 1.42), (2.70, 1.52), (-2.70, 1.52), (-3.18, 1.42)], both(1.00, 1.56, s), U, 0.03, 2)
        bolts(p, [(f, 1.56 * s, u) for f in (-2.3, -2.05, -0.75, -0.25, 0.25, 0.75, 2.05, 2.3) for u in (1.12, 1.42)], (0, s, 0), r=0.030, h=0.024)
        p.box((-0.62, 0.62), both(1.55, 1.585, s), (1.18, 1.38), Y, 0.012)
    for e in (-1, 1):
        # the cross beam: each end reaches into a track module, over its frame, and carries spring and damper there
        f0 = BASE_F * e
        p.box((f0 - 0.33, f0 + 0.33), (-1.60, 1.60), (1.06, 1.50), U, 0.03, 2)
        for s in (-1, 1):
            a = [(f0 - 0.33, 1.58 * s, 1.08), (f0 + 0.33, 1.58 * s, 1.08), (f0 + 0.33, 1.58 * s, 1.48), (f0 - 0.33, 1.58 * s, 1.48)]
            b = [(f0 - 0.25, 2.05 * s, 1.14), (f0 + 0.25, 2.05 * s, 1.14), (f0 + 0.25, 2.05 * s, 1.36), (f0 - 0.25, 2.05 * s, 1.36)]
            c = [(f0 - 0.25, (GAUGE + 0.26) * s, 1.14), (f0 + 0.25, (GAUGE + 0.26) * s, 1.14), (f0 + 0.25, (GAUGE + 0.26) * s, 1.36), (f0 - 0.25, (GAUGE + 0.26) * s, 1.36)]
            p.loft(a, b, U, 0.02)
            p.loft(b, c, U, 0.02)
            x = lambda o: (GAUGE + o) * s
            for f, _, u in (SPRING[0], DAMPER[0]):  # (the right side's module is the left's turned round)
                f = f0 + f * s
                p.prism([(f - 0.11, 1.30), (f + 0.11, 1.30), (f + 0.055, u + 0.02), (f + 0.03, u + 0.05), (f - 0.03, u + 0.05), (f - 0.055, u + 0.02)], both(GAUGE + 0.185, GAUGE + 0.255, s), U, 0.010)
                p.cyl((f, x(0.18), u), (f, x(0.50), u), 0.038, S, 14)
                p.cyl((f, x(0.48), u), (f, x(0.515), u), 0.052, K, 14, bevel=0.006)
            bolts(p, [(f0 + a, (GAUGE + 0.26) * s, u) for a in (-0.20, 0.20) for u in (1.19, 1.31)], (0, s, 0), r=0.024, h=0.02)
            # where the arm hangs: two cheeks on the girder, a pin with its cap, the rubber the arm comes down on at full stretch
            g = (BASE_F - ARM_F) * e
            p.prism(hull2(disc((g, ARM_U), 0.19, 18) + [(g - 0.34, 1.50), (g + 0.34, 1.50)]), both(1.54, 1.68, s), U, 0.014)
            p.cyl((g, 1.55 * s, ARM_U), (g, 1.925 * s, ARM_U), 0.085, S, 20)
            p.cyl((g, 1.903 * s, ARM_U), (g, 1.930 * s, ARM_U), 0.14, K, 20, bevel=0.008)
            bolts(p, [(g + 0.095 * math.cos(q), 1.930 * s, ARM_U + 0.095 * math.sin(q)) for q in (0.5, 2.1, 3.6, 5.2)], (0, s, 0), r=0.018, h=0.008)
            # the socket the leg hung in: closed with a bolted housing
            quad = lambda l, g, t: [(1.10 * e, l * s, 1.40), (2.60 * e, l * s, 1.40), (2.76 * e, l * s, 1.70), (g * e, l * s, t), (1.20 * e, l * s, t)]
            p.loft(quad(0.70, 2.62, 2.62), quad(1.60, 2.70, 2.26), Y, 0.03, 2)
            p.prism([(1.36 * e, 1.62), (2.50 * e, 1.62), (2.60 * e, 1.78), (2.56 * e, 2.12), (1.42 * e, 2.12)], both(1.59, 1.63, s), K, 0.012)
            bolts(p, [(f * e, 1.63 * s, u) for f, u in ((1.46, 1.70), (2.46, 1.70), (1.50, 2.05), (2.48, 2.05), (1.98, 1.70), (1.98, 2.05))], (0, s, 0), r=0.026, h=0.02)
        # nose and tail
        p.prism([(3.16 * e, 1.02), (3.52 * e, 1.08), (3.60 * e, 1.30), (3.60 * e, 1.78), (3.44 * e, 1.98), (2.66 * e, 1.98), (2.66 * e, 1.46), (3.16 * e, 1.46)], (-1.22, 1.22), Y, 0.035, 2)
        p.box(both(3.59, 3.625, e), (-0.84, 0.84), (1.32, 1.74), K, 0.012)
        if e < 0:  # the hydraulic power pack breathes at the back
            for k in range(6):
                p.box((-3.655, -3.62), (-0.76, 0.76), (1.365 + 0.06 * k, 1.395 + 0.06 * k), U, 0.004)
        else:
            bolts(p, [(3.625, l, u) for l in (-0.74, -0.37, 0, 0.37, 0.74) for u in (1.38, 1.68)], (1, 0, 0), r=0.024, h=0.02)
        for s in (-1, 1):
            p.box(both(3.585, 3.63, e), both(0.93, 1.13, s), (1.42, 1.62), "lamp_red" if e < 0 else "lamp_warm", 0.012)
            p.prism([(3.40 * e, 1.04), (3.74 * e, 1.10), (3.78 * e, 1.20), (3.74 * e, 1.28), (3.40 * e, 1.28)], both(0.50, 0.58, s), K, 0.012)
            p.cyl((3.69 * e, 0.44 * s, 1.19), (3.69 * e, 0.64 * s, 1.19), 0.035, S, 12)
    for s in (-1, 1):  # hoses to the modules' motors, along the girders
        for k in (0, 1):
            p.tube([(-2.4, 1.60 * s, 1.60 + 0.07 * k), (-1.2, 1.66 * s, 1.56 + 0.07 * k), (1.2, 1.66 * s, 1.56 + 0.07 * k), (2.4, 1.60 * s, 1.60 + 0.07 * k)], 0.026, "rubber", 7, 5)
    p.cyl((0, 0, SWING[2] - 0.05), (0, 0, SWING[2] + 0.17), 1.02, U, 40, bevel=0.015)
    node("ChassisFrame", p.mesh("ChassisFrame"), root, (0, 0, 0))
    return root


# ================================================================== the track modules
def module_meshes():
    """Each once; all four modules share them. Origins: the trunnion, the wheels' axles, the pins."""
    out = {}
    T = (0, 0, TRUNNION)
    # ---- the frame: a beam between the rollers, a rail over them, a yellow arm out to each end wheel, the carrier rollers' stands
    p = part()
    p.prism([(-1.34, 0.50), (1.34, 0.50), (1.44, 0.60), (1.34, 0.80), (-1.34, 0.80), (-1.44, 0.60)], (-0.21, 0.21), U, 0.02, 2)
    p.box((-0.36, 0.36), (-0.19, 0.19), (0.79, 0.825), "rubber", 0.012)  # the stop the cross beam comes down on at full travel
    for f in ROLLERS:
        p.box((f - 0.10, f + 0.10), (-0.20, 0.20), (ROLLER_U - 0.06, 0.54), U, 0.012)
    for s in (-1, 1):
        p.prism([(-1.42, 0.635), (1.42, 0.635), (1.36, 0.80), (-1.36, 0.80)], both(0.485, 0.525, s), U, 0.010)
        p.box((-1.36, 1.36), both(0.40, 0.53, s), (0.785, 0.815), U, 0.008)
        for f in (-0.90, -0.28, 0.28, 0.90):
            p.box((f - 0.09, f + 0.09), both(0.18, 0.50, s), (0.67, 0.79), U, 0.010)
        bolts(p, [(-1.21 + 0.22 * k, 0.525 * s, 0.735) for k in range(12)], (0, s, 0), r=0.020)
        for e in (-1, 1):
            a, b = (WHEEL[0] * e, WHEEL[1]), (0.86 * e, 0.83)
            p.prism(hull2(disc(a, 0.215, 24) + disc((1.24 * e, 0.88), 0.155, 14) + disc(b, 0.115, 16)), both(0.53, 0.60, s), Y, 0.014)
            p.cyl((a[0], 0.58 * s, a[1]), (a[0], 0.625 * s, a[1]), 0.135, Y, 24, bevel=0.010)
            p.cyl((a[0], 0.62 * s, a[1]), (a[0], 0.64 * s, a[1]), 0.075, S, 16, bevel=0.006)
            p.cyl((b[0], 0.59 * s, b[1]), (b[0], 0.622 * s, b[1]), 0.062, S, 6)
            bolts(p, [(a[0] + 0.105 * math.cos(q), 0.625 * s, a[1] + 0.105 * math.sin(q)) for q in (2 * math.pi * k / 8 for k in range(8))], (0, s, 0), r=0.014)
            p.prism([(e * 1.22, 0.66), (e * 1.40, 0.66), (e * 1.40, 0.84), (e * 1.22, 0.84)], both(0.50, 0.56, s), U, 0.008)
    for e in (-1, 1):
        p.cyl((WHEEL[0] * e, -0.59, WHEEL[1]), (WHEEL[0] * e, 0.59, WHEEL[1]), 0.085, S, 16)
        f = CARRIERS[0] * -e
        p.prism([(f - 0.17, 0.78), (f + 0.17, 0.78), (f + 0.07, CARRIER_U + 0.07), (f - 0.07, CARRIER_U + 0.07)], (-0.09, 0.09), U, 0.014)
        p.cyl((f, -0.40, CARRIER_U), (f, 0.40, CARRIER_U), 0.045, S, 12)
    for f, _, u in (SPRING[1], DAMPER[1]):  # the lower eyes
        p.prism([(f - 0.12, 0.78), (f + 0.12, 0.78), (f + 0.07, u + 0.05), (f - 0.07, u + 0.05)], (0.13, 0.20), U, 0.010)
        p.cyl((f, 0.14, u), (f, 0.50, u), 0.038, S, 14)
        p.cyl((f, 0.48, u), (f, 0.515, u), 0.062, K, 14, bevel=0.006)
    p.cyl((0, -0.86, TRUNNION), (0, -0.15, TRUNNION), 0.095, S, 20)            # the trunnion, in to the arm
    p.cyl((0, -0.56, TRUNNION), (0, -0.44, TRUNNION), 0.18, U, 24, bevel=0.012)
    p.cyl((0, -0.905, TRUNNION), (0, -0.86, TRUNNION), 0.15, K, 20, bevel=0.008)
    out["TrackFrame"] = p.mesh("TrackFrame", T)
    # ---- the arm, along +f from its pin on the chassis, turned to its rest by its object
    p = part()
    pr = hull2(disc((0, 0), 0.20, 24) + disc((ARM_LEN, 0), 0.20, 24))
    p.prism(pr, (-0.045, 0.045), Y, 0.012)
    for c in ((0, 0), (ARM_LEN, 0)):
        p.cyl((c[0], -0.085, 0), (c[0], 0.085, 0), 0.19, Y, 28, bevel=0.010)
        p.cyl((c[0], -0.092, 0), (c[0], 0.092, 0), 0.115, S, 20)
    for s in (-1, 1):
        for u in (-0.135, 0.135):
            p.box((0.10, ARM_LEN - 0.10), both(0.04, 0.075, s), (u - 0.03, u + 0.03), Y, 0.008)
        bolts(p, [(0.45 + 0.23 * k, 0.045 * s, 0) for k in range(4)], (0, s, 0), r=0.022)
    out["SuspensionArm"] = p.mesh("SuspensionArm")
    # ---- the spring, its length along -f... the way STRETCH_TO pulls: +Y in Blender (backwards), from the chassis's eye to the module's
    n = math.dist((SPRING[0][0], SPRING[0][2]), (SPRING[1][0], SPRING[1][2]))
    p = part()
    turns, r = 5.2, 0.128
    p.tube([(-(0.085 + (n - 0.17) * k / 72), r * math.cos(turns * 2 * math.pi * k / 72), r * math.sin(turns * 2 * math.pi * k / 72)) for k in range(73)], 0.030, Y, 8, 0)
    for a, b in ((0.055, 0.085), (n - 0.085, n - 0.055)):
        p.cyl((-a, 0, 0), (-b, 0, 0), 0.165, K, 24, bevel=0.006)
    p.cyl((-0.06, 0, 0), (-(n - 0.06), 0, 0), 0.055, "grapple_steel", 14)
    for a in (0, n):
        p.cyl((-a, -0.075, 0), (-a, 0.075, 0), 0.075, K, 18, bevel=0.006)
    out["Spring"] = p.mesh("Spring")
    # ---- the damper: barrel (from the module's eye) and rod (from the chassis's), each along its own +f
    p = part()
    p.cyl((0, -0.075, 0), (0, 0.075, 0), 0.08, K, 18, bevel=0.006)
    p.cyl((0.06, 0, 0), (0.54, 0, 0), 0.088, Y, 22, bevel=0.008)
    p.cyl((0.50, 0, 0), (0.58, 0, 0), 0.102, K, 22, bevel=0.010)
    p.cyl((0.05, 0, 0), (0.13, 0, 0), 0.098, K, 22, bevel=0.010)
    out["HydraulicDamper"] = p.mesh("HydraulicDamper")
    p = part()
    p.cyl((0, -0.075, 0), (0, 0.075, 0), 0.075, K, 18, bevel=0.006)
    p.cyl((-0.05, 0, 0), (-0.13, 0, 0), 0.075, K, 18, bevel=0.008)
    p.cyl((-0.10, 0, 0), (-0.585, 0, 0), 0.044, "chrome", 16)
    out["DamperRod"] = p.mesh("DamperRod")
    # ---- wheels, their outer face to +l
    w = part()
    teeth, prof = 19, []
    for k in range(teeth):
        a, h = 2 * math.pi * k / teeth, math.pi / teeth
        for da, r in ((-0.70 * h, 0.50), (-0.30 * h, 0.585), (0.30 * h, 0.585), (0.70 * h, 0.50)):
            prof.append((r * math.cos(a + da), r * math.sin(a + da)))
    for s in (-1, 1):
        w.prism(prof, both(0.27, 0.34, s), S, 0)
        w.cyl((0, 0.33 * s, 0), (0, 0.42 * s, 0), 0.40, U, 32, bevel=0.018)
        w.cyl((0, 0.41 * s, 0), (0, 0.50 * s, 0), 0.24, U, 24, bevel=0.018)
        bolts(w, [(0.33 * math.cos(a), 0.42 * s, 0.33 * math.sin(a)) for a in (2 * math.pi * k / 14 for k in range(14))], (0, s, 0), r=0.024, h=0.02)
    w.cyl((0, -0.28, 0), (0, 0.28, 0), 0.30, U, 28)
    out["DriveSprocket"] = w.mesh("DriveSprocket")
    w = part()
    for s in (-1, 1):
        w.cyl((0, 0.12 * s, 0), (0, 0.42 * s, 0), 0.545, S, 36, bevel=0.018)
        w.cyl((0, 0.415 * s, 0), (0, 0.435 * s, 0), 0.43, U, 32, bevel=0.010)
        w.cyl((0, 0.43 * s, 0), (0, 0.50 * s, 0), 0.20, U, 24, bevel=0.014)
        for k in range(6):
            a = 2 * math.pi * k / 6
            w.cyl((0.31 * math.cos(a), 0.43 * s, 0.31 * math.sin(a)), (0.31 * math.cos(a), 0.442 * s, 0.31 * math.sin(a)), 0.055, "rubber", 14)
    w.cyl((0, -0.13, 0), (0, 0.13, 0), 0.30, U, 24)
    out["Idler"] = w.mesh("Idler")
    for n, r, a, b in (("Roller", ROLLER_R - 0.045, 0.24, 0.46), ("Carrier", CARRIER_R - 0.045, 0.12, 0.38)):
        w = part()
        for s in (-1, 1):
            w.cyl((0, a * s, 0), (0, b * s, 0), r, S, 24, bevel=0.012)
            w.cyl((0, (b - 0.005) * s, 0), (0, (b + 0.014) * s, 0), r * 0.74, U, 20, bevel=0.006)
            w.cyl((0, b * s, 0), (0, (b + 0.035) * s, 0), r * 0.36, S, 14, bevel=0.006)
            bolts(w, [(r * 0.55 * math.cos(q), (b + 0.014) * s, r * 0.55 * math.sin(q)) for q in (2 * math.pi * k / 5 for k in range(5))], (0, s, 0), r=0.014)
        w.cyl((0, -a - 0.01, 0), (0, a + 0.01, 0), 0.07, U, 12)
        out[n] = w.mesh(n)
    # ---- the shoe: flat, its outside up, the belt's line at u = 0
    k, q = part(), BELT.length / SHOES
    h = SHOE_W / 2
    k.prism([(-q / 2 + 0.002, -0.022), (q / 2 + 0.030, -0.022), (q / 2 + 0.030, 0.024), (-q / 2 + 0.010, 0.040)], (-h, h), "track_steel", 0.006)
    for f in (-0.055, 0.060):
        k.prism([(f - 0.030, 0.03), (f + 0.030, 0.03), (f + 0.018, SOLE), (f - 0.018, SOLE)], (-h, h), "track_steel", 0.0)
    for s in (-1, 1):  # the drive links the sprocket's teeth and the wheels run on, and the guide horn between
        k.box((-q / 2 - 0.02, q / 2 + 0.02), both(0.36, 0.41, s), (-0.040, 0.0), S, 0)
    k.prism([(-0.05, -0.02), (0.05, -0.02), (0.025, -0.085), (-0.025, -0.085)], (-0.05, 0.05), S, 0)
    bolts(k, [(0.002, y, 0.036) for y in (-0.45, -0.30, 0.30, 0.45)], (0, 0, 1), r=0.018, h=0.012)
    out["TrackShoe"] = k.mesh("TrackShoe", tile=1.5)
    return out


def drive(ob, path, i, module, expr):
    d = ob.driver_add(path, i).driver
    for v, prop in (("h", "heave"), ("p", "pitch")):
        x = d.variables.new()
        x.name = v
        x.targets[0].id = module
        x.targets[0].data_path = f'["{prop}"]'
    d.expression = expr


def build_modules(chassis):
    m = module_meshes()
    eyes = {}
    for corner, e, s in CORNERS:
        turn = 0.0 if s > 0 else math.pi                 # the right side's modules are the left's, turned round
        c = (BASE_F * e, GAUGE * s, 0)
        pin = (c[0] - ARM_F * e, (GAUGE + ARM_L) * s, ARM_U)
        trunnion = (c[0], c[1], TRUNNION)
        N = lambda x: f"{corner}_{x}"
        mod = node(corner + "TrackModule", None, chassis, pin)
        mod["heave"], mod["pitch"] = 0.0, 0.0
        mod.id_properties_ui("heave").update(min=-TRAVEL, max=TRAVEL, description="m the module is pushed up (+) or hangs down (-)")
        mod.id_properties_ui("pitch").update(min=-PITCH, max=PITCH, description="degrees, nose up")
        arm = node(N("SuspensionArm"), m["SuspensionArm"], mod, pin, pin)
        arm.rotation_mode = "ZXY"
        arm.rotation_euler.z = 0 if e > 0 else math.pi
        swing = f"asin((h + {TRUNNION - ARM_U:.6f}) / {ARM_LEN:.6f})"
        drive(arm, "rotation_euler", 0, mod, f"{-e} * " + swing)
        frame = node(N("TrackFrame"), m["TrackFrame"], mod, trunnion, pin)
        frame.rotation_mode = "ZXY"
        frame.rotation_euler.z = turn
        drive(frame, "location", 1, mod, f"{-e} * {ARM_LEN:.6f} * cos({swing})")
        drive(frame, "location", 2, mod, f"h + {TRUNNION - ARM_U:.6f}")
        drive(frame, "rotation_euler", 0, mod, "-radians(p)")
        def on(name, mesh, f, l, u, parent=frame):       # machine-side place, given from the module's middle; the frame's own turn undone
            o = node(N(name), mesh, parent, (0, 0, 0))
            o.location = Matrix.Rotation(-turn, 3, "Z") @ (P(f, l, u) - P(0, 0, TRUNNION))
            o.rotation_euler.z = -turn                   # (XYZ: about its own axle first)
            return o
        on("DriveSprocket", m["DriveSprocket"], -WHEEL[0], 0, WHEEL[1])
        on("Idler", m["Idler"], WHEEL[0], 0, WHEEL[1])
        rollers = node(N("Rollers"), None, frame, (0, 0, 0))
        for i, f in enumerate(ROLLERS):
            on(f"Roller_{i + 1}", m["Roller"], f, 0, ROLLER_U, rollers)
        for i, f in enumerate(CARRIERS):
            on(f"Carrier_{i + 1}", m["Carrier"], f, 0, CARRIER_U, rollers)
        belt = node(N("TrackBelt"), None, frame, (0, 0, 0))
        for i in range(SHOES):
            (f, u), a = BELT.link(i, SHOES)
            o = on(f"Shoe_{i:02d}", m["TrackShoe"], f, 0, u, belt)
            o.rotation_euler.x = math.pi - a
        # spring and damper between the chassis's eyes and the module's: both ends follow by themselves
        for what, (a, b) in (("Spring", SPRING), ("HydraulicDamper", DAMPER)):
            top = (c[0] + a[0] * s, c[1] + a[1] * s, a[2])
            low = P(b[0], b[1], b[2]) - P(0, 0, TRUNNION)
            et = node(N(what + "_Top"), None, mod, top, pin)
            el = node(N(what + "_Low"), None, frame, (0, 0, 0))
            el.location = low
            eyes[N(what)] = (et, el)
            if what == "Spring":
                o = node(N("Spring"), m["Spring"], mod, top, pin)
                k = o.constraints.new("STRETCH_TO")
                k.target, k.rest_length, k.volume, k.keep_axis = el, math.dist((a[0], a[2]), (b[0], b[2])), "NO_VOLUME", "PLANE_X"
            else:
                o = node(N("HydraulicDamper"), m["HydraulicDamper"], frame, (0, 0, 0))
                o.location = low
                r = node(N("DamperRod"), m["DamperRod"], mod, top, pin)
                for ob, target, axis in ((o, et, "TRACK_NEGATIVE_Y"), (r, el, "TRACK_Y")):
                    k = ob.constraints.new("DAMPED_TRACK")
                    k.target, k.track_axis = target, axis
    return eyes


# ================================================================== collision, checks, metadata
def module_outline():
    """The side outline of a module, shoes included: what the game's collider of it is made of."""
    pts = [BELT.at(BELT.length * k / 240) for k in range(240)]
    out = []
    for i, (f, u) in enumerate(pts):
        a, b = pts[i - 1], pts[(i + 1) % 240]
        d = math.dist(a, b)
        out.append((f + (b[1] - a[1]) / d * SOLE, u - (b[0] - a[0]) / d * SOLE))
    h = hull2([(round(f, 4), round(u, 4)) for f, u in out])
    return h[::max(1, len(h) // 28)]


def build_collision(col):
    box = lambda f, l, u: [(a, b, c) for a in f for b in l for c in u]
    out = [kit.col_solid("Chassis", "MainChassis", (0, 0, 0), box((-3.6, 3.6), (-1.6, 1.6), (1.04, 2.0)) + box((-2.7, 2.7), (-1.6, 1.6), (2.7,)), col)]
    for corner, e, s in CORNERS:
        # in the frame's own axes: solid() works from the trunnion
        out.append(kit.col_solid(corner + "Track", corner + "_TrackFrame", (0, 0, TRUNNION), [(f, l, u) for f, u in module_outline() for l in (-SHOE_W / 2, SHOE_W / 2)], col))
    house = [FILE(x, y, z) for x in (-7.9, 7.1) for y, z in ((3.8, -3.0), (8.0, -6.0), (8.0, 6.0), (4.5, 3.0))]
    cab = [FILE(x, y, z) for x in (2.17, 6.84) for y, z in ((8.0, -5.5), (15.0, -7.4), (15.0, 0.0), (8.0, 4.0))]
    out.append(kit.col_solid("House", "UpperBody", SWING, house, col))
    out.append(kit.col_solid("Cabin", "OperatorCabin", SWING, cab, col))
    return out


def pose(heave=None, pitch=None):
    for k, (corner, _, _) in enumerate(CORNERS):
        o = bpy.data.objects[corner + "TrackModule"]
        o["heave"] = float((heave or [0] * 4)[k])
        o["pitch"] = float((pitch or [0] * 4)[k])
        o.update_tag()
    bpy.context.scene.frame_set(0)
    bpy.context.view_layer.update()
    return bpy.context.evaluated_depsgraph_get()


def check(vis):
    ob, rep = bpy.data.objects, {}
    dg = pose()
    size = lambda obs: (lambda b: {"length": round(float(b[1][1] - b[0][1]), 2), "width": round(float(b[1][0] - b[0][0]), 2), "height": round(float(b[1][2] - b[0][2]), 2), "lowest": round(float(b[0][2]), 3)})(bounds(dg, obs))
    rep["size_m"] = size(vis)
    tracks = [o for o in vis if "Shoe_" in o.name]
    rep["tracks_m"] = size(tracks)
    rep["module_m"] = size([o for o in tracks if o.name.startswith("FrontLeft")])
    assert abs(rep["size_m"]["lowest"]) < 0.02, rep
    # none of the legs is left, and there are four modules of the same meshes, all pointing the way the cab does
    assert not [o.name for o in ob if any(x in o.name.lower() for x in ("hip", "thigh", "shin", "foot", "leg"))]
    kinds = [sorted((o.name.split("_", 1)[1], o.data.name) for o in vis if o.type == "MESH" and o.name.startswith(c + "_")) for c, _, _ in CORNERS]
    assert all(k == kinds[0] for k in kinds)
    for c, e, s in CORNERS:
        a, b = (ob[f"{c}_{x}"].evaluated_get(dg).matrix_world.translation for x in ("DriveSprocket", "Idler"))
        d = (b - a).normalized()
        assert d.dot(Vector((0, -1, 0))) > 0.99999, (c, d)
    # over the whole of its travel: spring and damper reach, nothing of a module goes through the chassis or the upper works
    from mathutils.bvhtree import BVHTree
    def tree(n):
        m = ob[n].evaluated_get(dg).matrix_world
        return BVHTree.FromPolygons([m @ v.co for v in ob[n].data.vertices], [q.vertices[:] for q in ob[n].data.polygons])
    def where(n, k):  # (f, l, u) of a face of it, from its module's middle
        o = ob[n].evaluated_get(dg)
        c = o.matrix_world @ ob[n].data.polygons[k[0][0]].center
        e, s = next((e, s) for x, e, s in CORNERS if n.startswith(x))
        return [round(float(x), 2) for x in (-c.y - BASE_F * e, (c.x - GAUGE * s) * s, c.z)]
    still, clash, reach = None, {}, {"Spring": [9.0, 0.0], "HydraulicDamper": [9.0, 0.0]}
    for way in range(9):  # round the ellipse of its travel, and at rest
        h, a = (0.0, 0.0) if way == 8 else (TRAVEL * math.sin(way * math.pi / 4), PITCH * math.cos(way * math.pi / 4))
        dg = pose([h] * 4, [a] * 4)
        still = still or [tree(n) for n in ("ChassisFrame", "MainChassis", "UpperBody", "EngineCompartment", "OperatorCabin")]
        for c, _, _ in CORNERS[:1] + CORNERS[3:]:
            for n in [c + "_TrackFrame"] + [f"{c}_Shoe_{i:02d}" for i in range(SHOES)] + [f"{c}_Carrier_{i}" for i in (1, 2)]:
                t = tree(n)
                for w, x in zip(("ChassisFrame", "MainChassis", "UpperBody", "EngineCompartment", "OperatorCabin"), still):
                    k = t.overlap(x)
                    if k:
                        clash.setdefault((n.split("_", 1)[1][:8], w), []).append((round(h, 2), round(a), len(k), where(n, k)))
            for w in reach:
                d = (ob[f"{c}_{w}_Top"].evaluated_get(dg).matrix_world.translation - ob[f"{c}_{w}_Low"].evaluated_get(dg).matrix_world.translation).length
                reach[w] = [min(reach[w][0], d), max(reach[w][1], d)]
    pose()
    rep["reach_m"] = {k: [round(x, 3) for x in v] for k, v in reach.items()}
    rep["clashes"] = {str(k): v for k, v in clash.items()}
    rep["damper_ok"] = reach["HydraulicDamper"][0] > 0.60 and reach["HydraulicDamper"][1] < 1.15
    drawn, ms = triangles(vis)
    rep["triangles_drawn"], rep["triangles_stored"] = drawn, sum(ms.values())
    rep["triangles_by_mesh"] = dict(sorted(ms.items(), key=lambda x: -x[1])[:14])
    rep["coplanar"] = {m.name: x[:4] for m in {o.data for o in vis if o.type == "MESH" and o.data.color_attributes.get("Col") is None} if (x := coplanar(m))}
    assert not clash and rep["damper_ok"], (rep["clashes"], rep["reach_m"])
    return rep


def animate():
    """Clips: all four tracks forward (three shoes on, then the same again), and the suspension working corner by corner."""
    ob, q = bpy.data.objects, BELT.length / SHOES
    for c, e, s in CORNERS:
        for i in range(SHOES):
            o, locs, rots, last = ob[f"{c}_Shoe_{i:02d}"], [], [], None
            turn = 0.0 if s > 0 else math.pi
            for fr in range(0, 25, 3):
                (f, u), a = BELT.link(i, SHOES, -3 * fr / 24)
                r = math.pi - a
                if last is not None:
                    r += round((last - r) / (2 * math.pi)) * 2 * math.pi
                last = r
                locs.append((fr, Matrix.Rotation(-turn, 3, "Z") @ (P(f, 0, u) - P(0, 0, TRUNNION))))
                rots.append((fr, (r, 0, -turn)))
            clip(o, "tracks_forward", location=locs, rotation_euler=rots)
        for w, r in [("DriveSprocket", WHEEL_R), ("Idler", WHEEL_R)] + [(f"Roller_{i + 1}", ROLLER_R) for i in range(5)] + [(f"Carrier_{i + 1}", CARRIER_R) for i in range(2)]:
            o = ob[f"{c}_{w}"]
            clip(o, "tracks_forward", rotation_euler=[(fr, (3 * q / r * fr / 24, 0, o.rotation_euler.z)) for fr in range(0, 25, 4)])


def metadata(rep, solids, vis):
    contacts = [[0, 0, round(f, 4)] for f in ROLLERS]
    return {
        "name": "WALKER Mk II", "full_name": "Walker Mk II – Four-Track Industrial Excavator", "asset": NAME + ".glb", "generator": NAME + ".py",
        "status": "nothing reads this file at run time; the numbers the game uses are in native/src/machines/walker2_rig.hpp and track_modules.hpp, and dirt_machines_tests compares the two",
        "axes": "+x the driver's left, +y up, +z forward; metres; origin on the ground under the slewing centre; the game's machine frame is GROUND higher",
        "credit": "upper works: \"Interplanetary Excavator\" by Nordban, CC BY-NC 4.0; chassis and tracks made for the game",
        "ground": GROUND, "size": rep["size_m"], "tracks": rep["tracks_m"],
        "pivots": {"swing": v3(SWING), "boomFoot": v3(FOOT), "boomStick": v3(STICK), "bucket": v3(BUCKET), "rocker": v3(ROCKER), "linkJ": v3(LINK_J), "linkB": v3(LINK_B)},
        "cylinders": {n: {"base_at": v3(FILE(*a)), "end_at": v3(FILE(*b)), "on": on, "to": to} for n, (_, a, b, on, to) in CYL.items()},
        "modules": {c: {"middle": v3((BASE_F * e, GAUGE * s, 0)), "arm_pin": v3(((BASE_F - ARM_F) * e, (GAUGE + ARM_L) * s, ARM_U)), "trunnion": v3((BASE_F * e, GAUGE * s, TRUNNION))} for c, e, s in CORNERS},
        "module": {"size": rep["module_m"], "belt_length": round(BELT.length, 4), "shoes": SHOES, "shoe_width": SHOE_W, "sole_under_belt_line": SOLE, "travel": [-TRAVEL, TRAVEL], "pitch_deg": [-PITCH, PITCH],
                   "arm_length": round(ARM_LEN, 4), "sprocket": {"y": WHEEL[1], "z": -WHEEL[0], "r": WHEEL_R}, "idler": {"y": WHEEL[1], "z": WHEEL[0], "r": WHEEL_R},
                   "rollers": {"y": ROLLER_U, "z": ROLLERS, "r": ROLLER_R}, "carriers": {"y": CARRIER_U, "z": CARRIERS, "r": CARRIER_R}, "contacts": contacts,
                   "spring": [v3(x) for x in SPRING], "damper": [v3(x) for x in DAMPER], "reach": rep["reach_m"], "note": "spring and damper: left side, from the module's middle; the right side's modules are the left's turned round"},
        "clips": ["tracks_forward"], "materials": sorted({x.name for o in vis if o.type == "MESH" for x in o.data.materials}),
        "triangles": {"drawn": rep["triangles_drawn"], "stored": rep["triangles_stored"]},
        "collision": {"frame": "points from the node's own origin, in the game's axes", "solids": solids},
    }


if __name__ == "__main__":
    kit.begin(NAME)
    src = read_source()
    root = node(NAME, None, None, (0, 0, 0))
    chassis = build_chassis(src)
    build_upper(chassis, src)
    build_modules(chassis)
    # the six cylinders: the walker's, in one piece each; they aim at their far pin and stretch to it
    for name, (_, a, b, _, _) in CYL.items():
        o = bpy.data.objects[name]
        d = P(*FILE(*b)) - P(*FILE(*a))
        # its length along its own -Y, the short way round, then turned over: along +Y
        o.data.transform(Matrix.Rotation(math.pi, 4, "X") @ d.normalized().rotation_difference(Vector((0, -1, 0))).to_matrix().to_4x4())
        k = o.constraints.new("STRETCH_TO")
        k.target, k.rest_length, k.volume = bpy.data.objects[name + "_End"], d.length, "NO_VOLUME"
    root["metadata"] = NAME + ".json"
    vis = list(bpy.data.objects)
    col = bpy.data.collections.new("Collision")
    bpy.context.scene.collection.children.link(col)
    solids = build_collision(col)
    rep = check(vis)
    animate()
    pose()
    print(compact(rep))
    rep["glb"] = kit.save_all(NAME, metadata(rep, solids, vis), vis, 24)
    print(compact(rep["glb"]))
