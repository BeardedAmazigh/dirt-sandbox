"""The Heavy Rock Handler 50T for Dirt Sandbox: a 50-tonne-class tracked machine whose arm carries one of two grapples, the
Rock Grapple (single boulders) or the Sorting Grapple (rubble), on one common coupling.

    blender --background --python HeavyRockHandler50T.py
or, with the bpy module:  python HeavyRockHandler50T.py [out dir]

writes, beside this file (or in the out dir): HeavyRockHandler50T.blend (the machine, and both grapples on its AttachmentMount in
collections of their own, the sorting one hidden), .glb (with the Rock Grapple on), .json and textures/. Every moving part is an
object whose origin is its pivot. Then it reads the .glb back and compares it with the .blend; any failed check stops it.
RockGrapple.py and SortingGrapple.py make the grapples' own files.

Axes and scale: see kit.py.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kit
from kit import *
import RockGrapple
import SortingGrapple

NAME = "HeavyRockHandler50T"

# ================================================================== the machine: where things turn (f, l, u), at the design's size
SWING = (0.0, 0.0, 1.52)
FOOT = (1.15, 0.0, 2.10)         # boom on the platform
STICK = (6.20, 0.0, 4.66)        # stick on the boom
BUCKET = (8.60, 0.0, 3.52)       # attachment mount on the stick
COUPLING = (BUCKET[0], 0.0, BUCKET[2] - 0.52)   # the mount's flange, where a grapple's own origin is
# Boom and stick are drawn lower down, then turned and grown about their own feet so that their pins land on STICK and BUCKET.
STICK0, BUCKET0 = (7.06, 0.0, 3.66), (8.90, 0.0, 1.72)
side = lambda a, b: complex(b[0] - a[0], b[2] - a[2])
GROW_BOOM, GROW_STICK = side(FOOT, STICK) / side(FOOT, STICK0), side(STICK, BUCKET) / side(STICK0, BUCKET0)


def grown(q, foot0, foot, k):
    z = side(foot0, q) * k
    return (foot[0] + z.real, q[1], foot[2] + z.imag)


on_boom = lambda q: grown(q, FOOT, FOOT, GROW_BOOM)
on_stick = lambda q: grown(q, STICK0, STICK, GROW_STICK)
ROCKER_S = (8.70, 0.0, 2.20)                    # the rocker's pin where the stick is drawn
ROCKER = on_stick(ROCKER_S)
LINK_B = (BUCKET[0] + 0.56, 0.0, BUCKET[2] - 0.16)  # the link's pin on the mount
ARM_R, ARM_L = 0.85, 0.627                      # the rocker's length, the link's


def joint():
    """Rocker, link and rod together: above and before the line from the rocker's pin to the link's lower one."""
    a, b = complex(ROCKER[0], ROCKER[2]), complex(LINK_B[0], LINK_B[2])
    d = abs(b - a)
    x = (d * d + ARM_R ** 2 - ARM_L ** 2) / (2 * d)
    z = a + (b - a) / d * complex(x, math.sqrt(ARM_R ** 2 - x * x))
    return (z.real, 0.0, z.imag)


LINK_J = joint()
BOOM_CYL0, STICK_CYL0, BUCKET_CYL_A0 = ((1.95, 0.62, 1.70), (3.33, 0.62, 4.02)), ((3.95, 0.0, 4.72), (7.12, 0.0, 4.62)), (8.04, 0.0, 4.17)
BOOM_CYL, STICK_CYL, BUCKET_CYL_A = (BOOM_CYL0[0], on_boom(BOOM_CYL0[1])), (on_boom(STICK_CYL0[0]), on_stick(STICK_CYL0[1])), on_stick(BUCKET_CYL_A0)
TIP = (BUCKET[0], 0.0, COUPLING[2] + RockGrapple.TIP[1])   # the closed Rock Grapple's points, straight under the pin as modelled
TRACK_L, SHOE_W, SHOES = 1.70, 0.78, 60
IDLER, SPROCKET = (3.10, 0.64), (-3.10, 0.64)   # f, u
ROLLERS = [-2.40 + 0.60 * k for k in range(9)]
CARRIERS = [-1.15, 1.15]
BELT = Belt([(*IDLER, 0.47), (*SPROCKET, 0.47)] + [(f, 0.345, 0.195) for f in ROLLERS] + [(f, 1.025, 0.185) for f in CARRIERS])
# The game's joint conventions (src/excavator.ts): the boom's chord above level, the stick's chord from the boom's, the
# attachment's (pin to the grapple's points) from the stick's. Degrees.
pitch = lambda a, b: math.degrees(math.atan2(b[2] - a[2], b[0] - a[0]))
REST = {"boom": pitch(FOOT, STICK)}
REST["stick"] = pitch(STICK, BUCKET) - REST["boom"]
REST["bucket"] = pitch(BUCKET, TIP) - REST["boom"] - REST["stick"]
RANGE = {"boom": (-30.0, 52.0), "stick": (-125.0, -32.0), "bucket": (-92.0, 20.0)}
BOOM_HW, STICK_HW = 0.36, 0.26    # half widths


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
        prof = [(-2.62, 0.46), (2.48, 0.46), (2.60, 0.56), (2.60, 0.80), (2.40, 0.93), (-2.46, 0.93), (-2.62, 0.82)]
        p.prism(prof, L(-0.21, 0.21), U, 0.022, 2)
        p.prism([(-2.3, 0.93), (2.3, 0.93), (2.1, 0.985), (-2.1, 0.985)], L(-0.15, 0.15), U, 0.012)
        # side plates over the rollers, with their doors, ribs and lifting holes
        for k in (1, -1):
            d = 0.21 * k
            p.prism([(-2.50, 0.40), (2.44, 0.40), (2.50, 0.50), (2.50, 0.72), (-2.56, 0.72), (-2.56, 0.48)], L(*sorted((d, d + 0.035 * k))), U, 0.010)
        for f in (-1.75, 0.0, 1.75):
            p.box((f - 0.20, f + 0.20), L(0.243, 0.262), (0.735, 0.855), U, 0.008)
            p.box((f - 0.20, f + 0.20), L(0.205, 0.246), (0.725, 0.865), U, 0.006)
            bolts(p, [(f + a, x(0.262), u) for a in (-0.16, 0.16) for u in (0.765, 0.825)], (0, s, 0), r=0.015)
        for f in (-0.88, 0.88):
            p.cyl((f, x(0.20), 0.80), (f, x(0.232), 0.80), 0.055, U, 16, bevel=0.006)
            p.cyl((f, x(0.225), 0.80), (f, x(0.236), 0.80), 0.032, "rubber", 12)
        bolts(p, [(ROLLERS[0] + 0.29 * k, x(0.245), 0.635) for k in range(17)], (0, s, 0), r=0.018)
        for f in (-2.38, 2.38):  # guards round the wheels' roots
            p.box((f - 0.05, f + 0.05), L(0.24, 0.275), (0.42, 0.74), U, 0.01)
        # the idler's yoke and its tensioner
        for k in (1, -1):
            d = 0.155 * k
            p.prism([(2.43, 0.50), (3.00, 0.48), (3.24, 0.56), (3.24, 0.72), (3.00, 0.80), (2.43, 0.80)], L(*sorted((d, d + 0.05 * k))), U, 0.015)
        p.cyl((IDLER[0], x(-0.225), IDLER[1]), (IDLER[0], x(0.225), IDLER[1]), 0.085, S, 16, bevel=0.01)
        # the final drive: the motor's housing behind the sprocket, its cover outside
        p.cyl((SPROCKET[0], x(-0.30), SPROCKET[1]), (SPROCKET[0], x(-0.07), SPROCKET[1]), 0.28, U, 28, bevel=0.02)
        p.cyl((SPROCKET[0], x(-0.42), SPROCKET[1]), (SPROCKET[0], x(-0.29), SPROCKET[1]), 0.17, U, 20, bevel=0.02)
        p.prism([(-3.00, 0.42), (-2.48, 0.46), (-2.48, 0.86), (-3.00, 0.86)], L(-0.27, -0.12), U, 0.02)
        # the carrier rollers' stands
        for f in CARRIERS:
            p.prism([(f - 0.12, 0.94), (f + 0.12, 0.94), (f + 0.05, 1.08), (f - 0.05, 1.08)], L(-0.19, -0.13), U, 0.008)
        # the long box over the side plate, with its lids: the guard that keeps rock off the frame
        p.prism([(-1.35, 0.735), (1.35, 0.735), (1.28, 0.90), (-1.28, 0.90)], L(0.238, 0.268), U, 0.010)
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
DECK, HOOD = 2.80, 3.18     # the yellow body's top, the black hood's


def build_upper(root):
    p = part()
    W = 1.75
    # ---- the platform: main frame, side decks, skirt
    p.box((-3.60, 1.35), (-0.95, 0.95), (1.51, 1.76), K, 0.02)
    p.cyl((0, 0, 1.495), (0, 0, 1.53), 1.06, K, 36, bevel=0.01)
    p.prism_u([(-3.70, -W), (1.52, -W), (1.52, -0.56), (-3.70, -0.56)], (1.58, 1.76), Y, 0.022, 2)
    p.prism_u([(-3.70, 0.56), (1.42, 0.56), (1.42, W), (-3.70, W)], (1.58, 1.76), Y, 0.022, 2)
    for _, s in SIDES:
        p.box((-3.68, 1.32), both(W - 0.10, W - 0.015, s), (1.515, 1.59), K, 0.012)
        bolts(p, [(-3.4 + 0.52 * k, (W - 0.015) * s, 1.552) for k in range(9)], (0, s, 0), r=0.014)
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
    # ---- right front: the tool locker, stepping up to the walkway
    p.box((-0.30, 1.46), (-W + 0.01, -0.60), (1.75, 2.22), Y, 0.05, 2)
    p.box((-0.32, 0.46), (-W + 0.01, -0.60), (2.20, 2.52), Y, 0.05, 2)
    panel(p, (0.56, 1.36), (1.84, 2.13), W - 0.01, -1)
    panel(p, (-0.22, 0.46), (1.84, 2.13), W - 0.01, -1, "grille_black")
    for a, b, u in ((0.54, 1.40, 2.22), (-0.24, 0.40, 2.52)):  # tread plates
        p.box((a, b), (-W + 0.09, -0.68), (u - 0.004, u + 0.010), K, 0)
        for k in range(int((b - a) / 0.09)):
            f = a + 0.045 + k * 0.09
            p.box((f - 0.010, f + 0.010), (-W + 0.12, -0.71), (u + 0.009, u + 0.018), S, 0)
    for u in (1.36, 1.05):  # hanging steps
        p.box((1.00, 1.42), (-W - 0.06, -W + 0.14), (u, u + 0.03), K, 0.006)
    for f in (1.01, 1.41):
        p.tube([(f, -W + 0.04, 1.60), (f, -W + 0.04, 1.05)], 0.018, K, 6, 0)
    # ---- the middle: tanks right and left, the pump bay between them
    p.box((-2.08, -0.30), (-W, -0.52), (1.75, DECK), Y, 0.05, 2)
    p.box((-2.08, -0.66), (0.60, W), (1.75, DECK), Y, 0.05, 2)
    p.box((-2.08, -0.55), (-0.54, 0.62), (1.75, 2.48), Y, 0.02)
    panel(p, (-1.16, -0.42), (1.86, 2.68), W, -1)
    panel(p, (-2.00, -1.24), (1.86, 2.68), W, -1)
    panel(p, (-1.99, -1.42), (1.86, 2.68), W, 1, "grille_yellow")   # the louvres beside the big grille
    panel(p, (-1.32, -0.78), (1.86, 2.68), W, 1)
    for f, l in ((-0.70, -1.05), (-1.55, -1.30)):  # fillers
        p.cyl((f, l, DECK - 0.01), (f, l, DECK + 0.05), 0.10, K, 18, bevel=0.012)
        p.cyl((f, l, DECK + 0.045), (f, l, DECK + 0.075), 0.05, S, 12, bevel=0.008)
    for f in (-0.76, -1.19, -1.62):  # lids on the left tank
        p.box((f - 0.38, f), (0.72, 1.60), (DECK - 0.005, DECK + 0.018), K, 0.007)
        bolts(p, [(f + a, l, DECK + 0.017) for a in (-0.34, -0.04) for l in (0.78, 1.54)], (0, 0, 1), r=0.014)
    p.box((-2.02, -1.75), (-1.66, -0.62), (DECK - 0.005, DECK + 0.012), K, 0)
    p.box((-1.34, -0.86), (-0.92, -0.62), (DECK - 0.005, DECK + 0.012), K, 0)
    # work lamps at the front of the body
    for l in (-1.58, -0.78):
        f, u = 1.42, 2.31
        p.box((f - 0.10, f), (l - 0.10, l + 0.10), (u - 0.07, u + 0.07), K, 0.012)
        p.box((f - 0.002, f + 0.006), (l - 0.08, l + 0.08), (u - 0.05, u + 0.05), "lamp_warm", 0)
        p.box((f - 0.07, f - 0.03), (l - 0.02, l + 0.02), (2.21, u - 0.06), K, 0)
    up = node("UpperStructure", p.mesh("UpperStructure", SWING), root, SWING)

    # ---- pumps, valve block and plumbing in the middle bay, seen from above and the front
    h = part()
    h.box((-0.52, 0.55), (-0.38, 0.38), (1.76, 1.98), K, 0.02)
    h.box((-0.42, 0.10), (-0.30, 0.30), (1.97, 2.26), S, 0.02)
    for k in range(6):
        h.cyl((-0.36 + 0.085 * k, 0.29, 2.06), (-0.36 + 0.085 * k, 0.37, 2.06), 0.026, S, 8)
        h.cyl((-0.36 + 0.085 * k, 0.29, 2.18), (-0.36 + 0.085 * k, 0.35, 2.18), 0.020, "rubber", 8)
    for l in (-0.20, 0.20):  # twin pumps
        h.cyl((-1.75, l, 2.62), (-1.05, l, 2.62), 0.13, S, 18, bevel=0.015)
        h.cyl((-1.05, l, 2.62), (-0.85, l, 2.62), 0.095, K, 16, bevel=0.012)
        h.box((-1.62, -1.30), (l - 0.10, l + 0.10), (2.46, 2.54), K, 0.01)
        bolts(h, [(-1.05, l + 0.11 * math.cos(a), 2.62 + 0.11 * math.sin(a)) for a in (0.8, 2.4, 3.9, 5.5)], (1, 0, 0), r=0.014)
        h.tube([(-0.85, l, 2.62), (-0.62, l, 2.62), (-0.42, l * 0.9, 2.50), (-0.32, l * 0.8, 2.26)], 0.036, "rubber", 8, 4)
    for k, l in enumerate((-0.27, -0.16, -0.05, 0.06, 0.17, 0.28)):  # hoses from the valves up to the boom's foot
        h.tube([(-0.05, l, 2.24), (0.10, l, 2.46), (0.42, l, 2.60 + 0.02 * (k % 2)), (0.78, l, 2.50), (1.02, l, 2.30)], 0.030, "rubber", 8, 4)
    node("HydraulicPumps", h.mesh("HydraulicPumps", SWING), up, SWING, SWING)

    # ---- engine compartment: the yellow body with its big grilles, the black hood on it
    e = part()
    E0, E1 = -3.72, -2.06
    prof = [(-W, 1.75), (W, 1.75), (W, DECK - 0.10), (W - 0.10, DECK), (-W + 0.10, DECK), (-W, DECK - 0.10)]
    e.prism_f(prof, (E0, E1), Y, 0.03, 2)
    for _, s in SIDES:
        panel(e, (-3.62, -2.16), (1.88, 2.64), W, s, "grille_black")
        for f in (-3.13, -2.65):  # stays over the grille
            e.box((f - 0.012, f + 0.012), both(W + 0.012, W + 0.030, s), (1.93, 2.59), Y, 0)
    hood = [(-1.50, DECK - 0.01), (1.50, DECK - 0.01), (1.44, HOOD - 0.06), (1.32, HOOD), (-1.32, HOOD), (-1.44, HOOD - 0.06)]
    e.prism_f(hood, (E0 + 0.12, E1 + 0.04), K, 0.03, 2)
    for _, s in SIDES:  # its louvres
        for k in range(9):
            f = -3.44 + 0.155 * k
            e.prism_f([(1.468 * s, DECK + 0.05), (1.498 * s, DECK + 0.05), (1.452 * s, HOOD - 0.10), (1.425 * s, HOOD - 0.10)], (f - 0.045, f + 0.045), "rubber", 0)
    e.box((-3.02, -2.18), (-1.22, -0.42), (HOOD - 0.005, HOOD + 0.030), K, 0.010)
    e.box((-2.97, -2.23), (-1.17, -0.47), (HOOD + 0.028, HOOD + 0.036), "grille_black", 0)
    e.box((-3.02, -2.18), (0.48, 1.20), (HOOD - 0.005, HOOD + 0.032), K, 0.010)
    bolts(e, [(f, l, HOOD + 0.032) for f in (-2.97, -2.23) for l in (0.53, 1.15)], (0, 0, 1), r=0.016)
    for f in (-3.52,):
        e.box((f, f + 0.26), (-1.24, 1.24), (HOOD - 0.004, HOOD + 0.012), S, 0.004)
    # the exhaust: an upright stack in its heat shield, capped
    x = (-2.62, 0.06)
    e.cyl((*x, HOOD - 0.01), (*x, HOOD + 0.06), 0.20, K, 24, bevel=0.012)
    e.cyl((*x, HOOD + 0.05), (*x, HOOD + 0.40), 0.115, K, 20, bevel=0.01)
    for k in range(4):
        e.cyl((*x, HOOD + 0.11 + 0.07 * k), (*x, HOOD + 0.125 + 0.07 * k), 0.126, S, 20)
    e.tube([(*x, HOOD + 0.38), (*x, HOOD + 0.50), (x[0] - 0.03, x[1], HOOD + 0.57), (x[0] - 0.12, x[1], HOOD + 0.62), (x[0] - 0.24, x[1], HOOD + 0.63)], 0.085, K, 16, 4)
    e.cyl((x[0] - 0.238, x[1], HOOD + 0.63), (x[0] - 0.244, x[1], HOOD + 0.63), 0.070, "rubber", 16)
    # the air cleaner's bowl beside it
    y = (-3.16, 0.62)
    e.cyl((*y, HOOD - 0.01), (*y, HOOD + 0.16), 0.10, K, 18, bevel=0.012)
    e.cyl((*y, HOOD + 0.15), (*y, HOOD + 0.27), 0.165, K, 20, r2=0.150, bevel=0.03)
    for l in (-1.0, 1.0):
        e.tube([(-3.46, l, HOOD - 0.01), (-3.46, l, HOOD + 0.10), (-3.30, l, HOOD + 0.10), (-3.30, l, HOOD - 0.01)], 0.022, S, 6, 0)
    ENG = (-2.89, 0, 1.75)
    node("EngineCompartment", e.mesh("EngineCompartment", ENG), up, ENG, SWING)

    # ---- counterweight: a cast block, round at the back, with the cooling grille in it and the hazard band under it
    c = part()
    def plan(g):
        a = [(E0 + 0.0, -W + g), (E0, W - g)]
        r = [(-3.98 + g, W - 0.01 - g), (-4.16 + g, W - 0.10 - g * 0.8), (-4.30 + g, W - 0.34 - g * 0.5), (-4.37 + g, W - 0.80)]
        return a + r + [(f, -l) for f, l in r[::-1]]
    sect = [(1.44, 0.16), (1.56, 0.03), (1.70, 0.0), (2.66, 0.0), (2.80, 0.04), (2.89, 0.14)]
    t = bmesh.new()
    rows = [[t.verts.new(P(f - 0.008, l, u)) for f, l in plan(g)] for u, g in sect]
    for a, b in zip(rows, rows[1:]):
        for k in range(len(a)):
            t.faces.new((a[k], a[(k + 1) % len(a)], b[(k + 1) % len(a)], b[k]))
    t.faces.new(rows[0]); t.faces.new(rows[-1][::-1])
    c._add(t, Y, 0.012, 1, 25)
    c.box((-4.383, -4.34), (-0.92, 0.92), (2.02, 2.66), K, 0.012)
    c.box((-4.390, -4.37), (-0.86, 0.86), (2.08, 2.60), "grille_yellow", 0)
    for k in range(7):  # cast ribs over the grille
        c.box((-4.402, -4.362), (-0.852, 0.852), (2.125 + 0.072 * k, 2.140 + 0.072 * k), Y, 0)
    for k in range(18):  # the hazard band, red and white, across the back
        l = -0.90 + 0.10 * k
        c.prism_f([(l, 1.72), (l + 0.10, 1.72), (l + 0.14, 1.86), (l + 0.04, 1.86)], (-4.386, -4.36), "lamp_red" if k % 2 else W_, 0)
    for _, s in SIDES:
        q = lambda f, l, u: (f, l * s, u)
        n = (Vector((-(1.65 - 1.41), 0.14)) / math.hypot(0.24, 0.14))  # out from the corner's face
        for a, b, m in ((0.18, 0.44, "lamp_red"), (0.48, 0.70, "lamp_amber")):
            A, B = Vector((-4.30 - 0.008, 1.41)), Vector((-4.16 - 0.008, 1.65))
            r1, r2 = A.lerp(B, a), A.lerp(B, b)
            f_ = lambda d: [q(r1.x + n.x * d, r1.y + n.y * d, 1.95), q(r2.x + n.x * d, r2.y + n.y * d, 1.95), q(r2.x + n.x * d, r2.y + n.y * d, 2.13), q(r1.x + n.x * d, r1.y + n.y * d, 2.13)]
            c.loft(f_(-0.02), f_(0.016), m, 0.004)
        eye = [(-4.08, 2.80), (-3.78, 2.80), (-3.81, 3.00), (-3.93, 3.06), (-4.05, 3.00)]  # lifting eyes
        c.prism(eye, both(1.05, 1.12, s), Y, 0.012)
        c.cyl((-3.93, 1.045 * s, 2.965), (-3.93, 1.125 * s, 2.965), 0.045, "rubber", 14)
    CW = (-3.72, 0, 1.44)
    node("Counterweight", c.mesh("Counterweight", CW), up, CW, SWING)

    # ---- walkways and handrails
    r = part()
    rail(r, [(1.36, -1.66, 2.22), (1.36, -0.72, 2.22)], 2.86, 2.54)
    rail(r, [(1.32, -1.68, 2.22), (0.92, -1.68, 2.22), (0.56, -1.68, 2.22)], 2.86, 2.54)
    rail(r, [(0.34, -1.66, 2.52), (-0.22, -1.66, 2.52)], 3.30, 2.92)
    rail(r, [(-0.42, -1.64, DECK), (-1.18, -1.64, DECK), (-1.96, -1.64, DECK)], 3.48, 3.14)
    rail(r, [(-0.80, 1.64, DECK), (-1.38, 1.64, DECK), (-1.96, 1.64, DECK)], 3.48, 3.14)
    for s in (-1, 1):
        rail(r, [(-2.20, 1.64 * s, DECK), (-2.90, 1.64 * s, DECK), (-3.56, 1.64 * s, DECK)], 3.48, 3.14)
    for f in (1.02, 1.46):  # rails beside the front steps
        r.tube([(f, -W - 0.005, 1.68), (f, -W - 0.09, 1.72), (f, -W - 0.09, 2.14), (f, -W + 0.01, 2.18)], 0.018, K, 6, 0)
    # the walkway outside the cab and along the left side
    r.box((-2.05, 1.30), (W, W + 0.22), (1.62, 1.655), K, 0.006)
    for k in range(18):
        r.box((-1.99 + k * 0.187, -1.965 + k * 0.187), (W + 0.015, W + 0.205), (1.654, 1.664), S, 0)
    for f in (-1.9, -0.8, 0.3, 1.2):
        r.prism_f([(W - 0.02, 1.54), (W + 0.18, 1.62), (W - 0.02, 1.62)], (f - 0.015, f + 0.015), K, 0)
    for u, l in ((1.34, W + 0.12), (1.05, W + 0.12)):
        r.box((-0.62, -0.16), (l - 0.09, l + 0.09), (u, u + 0.028), K, 0.006)
    for f in (-0.61, -0.17):
        r.tube([(f, W + 0.12, 1.63), (f, W + 0.12, 1.05)], 0.018, K, 6, 0)
    r.tube([(-0.70, W + 0.01, 1.95), (-0.70, W + 0.10, 1.98), (-0.70, W + 0.10, 2.62), (-0.70, W + 0.01, 2.65)], 0.017, K, 6, 0)
    node("Handrails", r.mesh("Handrails", SWING), up, SWING, SWING)
    return up


# ================================================================== cab


def guard(p, F1, L0, L1, U0, U1):
    """The rock guard before the windscreen: a frame of tubes on brackets, upright bars, and a brow over the roof's edge."""
    f, a, b = F1 + 0.115, L0 + 0.03, L1 - 0.03
    lo, hi = U0 + 0.10, U1 + 0.02
    p.tube([(f, a, lo), (f, b, lo), (f, b, hi), (f, a, hi), (f, a, lo)], 0.026, K, 8, 0)
    for k in range(1, 9):
        l = a + (b - a) * k / 9
        p.tube([(f, l, lo), (f, l, hi)], 0.015, K, 6, 0)
    for u in (U0 + 0.74, U0 + 1.44):
        p.tube([(f + 0.012, a, u), (f + 0.012, b, u)], 0.017, K, 6, 0)
    for l in (a, b):
        for u in (lo + 0.03, U0 + 0.74, U0 + 1.44, hi - 0.10):
            p.box((F1 - 0.01, f), (l - 0.016, l + 0.016), (u - 0.022, u + 0.022), K, 0)
    p.box((F1 - 0.02, f + 0.05), (a - 0.05, b + 0.05), (U1 + 0.055, U1 + 0.085), K, 0.008)   # the brow, the lamps on it
    # bars over the side window by the boom
    for k in range(5):
        x = F1 - 0.12 - 0.075 * k
        p.tube([(x, L0 - 0.035, U0 + 0.46), (x, L0 - 0.035, U1 - 0.08)], 0.011, K, 6, 0)
    for u in (U0 + 0.46, U1 - 0.08):
        p.tube([(F1 - 0.10, L0 - 0.035, u), (F1 - 0.44, L0 - 0.035, u)], 0.013, K, 6, 0)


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
    p.prism([(F0 - 0.012, U0 - 0.02), (F0 + 0.845, U0 - 0.02), (F0 + 0.845, U0 + 0.20), (F0 + 0.56, U0 + 0.78), (F0 - 0.012, U0 + 0.98)], (L1 - 0.01, L1 + 0.016), K, 0.008)
    p.box((F0 - 0.016, F0 + 0.004), (L0 + 0.03, L1 + 0.012), (U0 - 0.02, U0 + 1.14), K, 0.006)
    p.box((F1 - 0.004, F1 + 0.022), (L0 + 0.005, L1 - 0.005), (U0 - 0.03, U0 + 0.075), Y, 0.008)
    roof = [(F0 - 0.05, L0 - 0.03), (F1 + 0.07, L0 - 0.03), (F1 + 0.10, L0 + 0.06), (F1 + 0.10, L1 - 0.04), (F1 + 0.05, L1 + 0.05), (F0 - 0.05, L1 + 0.05)]
    p.loft([(f, l, U1 - 0.005) for f, l in roof], [(f - 0.03 if f > 0 else f + 0.05, 1.18 + (l - 1.18) * 0.93, U1 + 0.105) for f, l in roof], K, 0.022, 2)
    p.box((0.05, 0.75), (0.85, 1.52), (U1 + 0.10, U1 + 0.125), K, 0.01)
    # lamps on the roof, beacon, aerial
    for f, l, k in ((F1 + 0.02, 0.76, 1), (F1 + 0.02, 1.02, 1), (F1 + 0.02, 1.36, 1), (F1 + 0.02, 1.62, 1), (F0 - 0.0, 0.80, -1), (F0 - 0.0, 1.58, -1)):
        x = sorted((f, f + 0.085 * k))
        p.box(x, (l - 0.088, l + 0.088), (U1 + 0.095, U1 + 0.205), "rubber", 0.012)
        y = sorted((f + 0.083 * k, f + 0.092 * k))
        p.box(y, (l - 0.070, l + 0.070), (U1 + 0.112, U1 + 0.188), "lamp_warm", 0)
    guard(p, F1, L0, L1, U0, U1)
    p.cyl((-0.36, 1.40, U1 + 0.09), (-0.36, 1.40, U1 + 0.13), 0.075, K, 16)
    p.cyl((-0.36, 1.40, U1 + 0.13), (-0.36, 1.40, U1 + 0.25), 0.062, "lamp_amber", 16, r2=0.052, bevel=0.012)
    p.tube([(-0.42, 0.76, U1 + 0.08), (-0.44, 0.76, U1 + 0.75)], 0.006, "rubber", 5, 0)
    # wipers, mirrors on their arms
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


# ================================================================== the arm
BOOM_LINE = spline([(1.15, 2.10, 0.50), (1.45, 2.62, 0.90), (2.02, 3.25, 1.16), (2.72, 3.73, 1.20), (3.45, 3.93, 1.17), (4.25, 3.90, 1.02), (5.30, 3.78, 0.82), (6.10, 3.69, 0.67), (6.62, 3.65, 0.56)], 3)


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
    R, J, L = [(x[0], x[2]) for x in (ROCKER, LINK_J, LINK_B)]
    for s in (-1, 1):
        r.prism(hull2(disc(R, 0.14, 14) + disc(J, 0.125, 14)), both(0.295, 0.365, s), K, 0.014)
        for c, q in ((R, 0.085), (J, 0.08)):
            r.cyl((c[0], 0.36 * s, c[1]), (c[0], 0.395 * s, c[1]), q, S, 16, bevel=0.008)
    r.cyl((R[0], -0.37, R[1]), (R[0], 0.37, R[1]), 0.07, S, 16)
    r.cyl((J[0], -0.37, J[1]), (J[0], 0.37, J[1]), 0.07, S, 16)
    rocker = node("MountRocker", r.mesh("MountRocker", ROCKER), stick, ROCKER, STICK)
    k = part()
    for s in (-1, 1):
        k.prism(hull2(disc(J, 0.13, 14) + disc(L, 0.13, 14)), both(0.155, 0.275, s), K, 0.014)
    mid = ((J[0] + L[0]) / 2, (J[1] + L[1]) / 2)
    k.box((mid[0] - 0.07, mid[0] + 0.07), (-0.17, 0.17), (mid[1] - 0.09, mid[1] + 0.05), K, 0.015)
    link = node("MountLink", k.mesh("MountLink", LINK_B), None, LINK_B)
    return stick, rocker, link


# ================================================================== the attachment mount: what both grapples bolt to
HOSE_N = 14                                                       # pieces a hose
HOSE_A = {s: on_stick((7.98, 0.335 * s, 2.96)) for s in (-1, 1)}  # a hose leaves the stick here, down along it,
HOSE_B = {s: (BUCKET[0] - 0.56, 0.15 * s, BUCKET[2] - 0.32) for s in (-1, 1)}  # and enters the mount here, from above
HOSE_REACH = 1.00


def build_mount(stick):
    """The bracket on the stick and the linkage, its flange below: a grapple's flange meets it at COUPLING, its ports at the pipes."""
    p = part()
    F, V = BUCKET[0], BUCKET[2]
    q = lambda f, l, u: (F + f, l, V + u)
    sq = lambda pts: [(F + f, V + u) for f, u in pts]
    A, L = (0.0, 0.0), (LINK_B[0] - F, LINK_B[2] - V)
    for s in (-1, 1):
        cheek = hull2(disc(A, 0.20, 16) + disc(L, 0.175, 16) + [(-0.36, -0.44), (0.40, -0.44)])
        p.prism(sq(cheek), both(0.292, 0.372, s), K, 0.014)
        for c, r in ((A, 0.14), (L, 0.12)):
            p.cyl(q(c[0], 0.365 * s, c[1]), q(c[0], 0.42 * s, c[1]), r, K, 18, bevel=0.01)
            p.cyl(q(c[0], 0.415 * s, c[1]), q(c[0], 0.44 * s, c[1]), r * 0.64, S, 14, bevel=0.006)
            bolts(p, [q(c[0] + r * 0.82 * math.cos(a), 0.42 * s, c[1] + r * 0.82 * math.sin(a)) for a in (0.6, 2.7, 4.8)], (0, s, 0), r=0.014)
        p.cyl(q(0.02, 0.36 * s, -0.29), q(0.02, 0.378 * s, -0.29), 0.075, "rubber", 16)
        # the pipes from the hoses' ends down to the grapple's ports
        h = HOSE_B[s]
        e = (h[0] - F, h[2] - V)
        p.cyl(q(e[0], h[1], e[1] + 0.06), q(e[0], h[1], e[1] - 0.05), 0.047, S, 6)
        p.tube([q(e[0], h[1], e[1]), q(-0.575, h[1], -0.50), q(-0.560, h[1], -0.625), q(-0.52, h[1], -0.65), q(-0.445, h[1], -0.65)], 0.034, S, 8, 4)
        p.box((F - 0.62, F - 0.30), both(0.10, 0.20, s), (V - 0.445, V - 0.395), K, 0.008)
    p.cyl(q(0, -0.38, 0), q(0, 0.38, 0), 0.085, S, 16)
    p.cyl(q(L[0], -0.38, L[1]), q(L[0], 0.38, L[1]), 0.075, S, 16)
    p.box((F - 0.10, F + 0.14), (-0.30, 0.30), (V - 0.44, V - 0.33), K, 0.01)  # the web between them
    p.cyl(q(0, 0, -0.435), q(0, 0, -0.52), 0.47, K, 40, bevel=0.012)
    from grapple import RING
    bolts(p, [q(f, l, -0.436) for f, l in RING], (0, 0, 1), r=0.030, h=0.030)
    mount = node("AttachmentMount", p.mesh("AttachmentMount", BUCKET), stick, BUCKET, STICK)
    # the hoses' other ends, on the stick: a clamp and a fitting each side, fed by pipes down the webs
    w = part()
    for s in (-1, 1):
        a = (7.98, 0.335 * s, 2.96)
        w.tube([(7.56, (STICK_HW + 0.03) * s, 3.78), (7.72, (STICK_HW + 0.03) * s, 3.50), (a[0] - 0.02, (STICK_HW + 0.04) * s, a[2] + 0.13), a], 0.026, K, 7, 3)
        w.box((7.70, 7.80), both(STICK_HW - 0.02, STICK_HW + 0.065, s), (3.40, 3.52), K, 0.006)
        w.cyl((a[0] - 0.03, a[1], a[2] + 0.04), (a[0] + 0.02, a[1], a[2] - 0.05), 0.043, S, 6)
        w.box((a[0] - 0.07, a[0] + 0.05), both(STICK_HW - 0.02, STICK_HW + 0.05, s), (a[2] + 0.03, a[2] + 0.13), K, 0.006)
    node("MountLines", w.mesh("MountLines", STICK0, grow=GROW_STICK), stick, STICK, STICK)
    return mount



def build_hoses(stick):
    """The two hoses between the stick and the coupling: short pieces, laid along a curve in every pose (lay_hoses)."""
    p = part()
    p.cyl((0, 0, 0.5), (0, 0, -0.5), 0.034, "rubber", 10)   # a unit long, along u
    p.cyl((0, 0, 0.5), (0, 0, 0.44), 0.037, "rubber", 10)
    me = p.mesh("MountHose")
    me.transform(Matrix.Diagonal((1, 1, 1 / SC, 1)))
    hoses = bpy.data.objects["HydraulicHoses"]
    for n, s in SIDES:
        for i in range(HOSE_N):
            node(f"MountHose_{n[0]}_{i + 1:02d}", me, hoses, STICK, STICK)


def hose_curve(a, da, b, db):
    """Points of a hose from a, leaving along da, to b, arriving along db: a cubic, slack when the ends come together."""
    d = (b - a).length
    k = max(0.45 * d, (HOSE_REACH * SC) * 1.05 - 0.35 * d)
    c1, c2 = a + da * k * 0.9, b - db * k * 0.75
    return [a * (1 - t) ** 3 + c1 * 3 * t * (1 - t) ** 2 + c2 * 3 * t * t * (1 - t) + b * t ** 3 for t in (i / HOSE_N for i in range(HOSE_N + 1))]


def lay_hoses(dg):
    ob = bpy.data.objects
    if "MountHose_L_01" not in ob:
        return
    stick = ob["Stick"].evaluated_get(dg).matrix_world
    tool = stick.inverted() @ ob["AttachmentMount"].evaluated_get(dg).matrix_world
    for n, s in SIDES:
        a = (P(*HOSE_A[s]) - P(*STICK)) * SC
        da = (P(*BUCKET) - P(*STICK)).normalized() + Vector((0.0, 0.35, 0.0))
        b = tool @ ((P(*HOSE_B[s]) - P(*BUCKET)) * SC)
        db = (tool.to_3x3() @ Vector((0, 0.25, -1))).normalized()
        q = hose_curve(a, da.normalized(), b, db)
        for i, (x, y) in enumerate(zip(q, q[1:])):
            o = ob[f"MountHose_{n[0]}_{i + 1:02d}"]
            o.location = (x + y) / 2
            o.rotation_euler = Vector((0, 0, -1)).rotation_difference((y - x).normalized()).to_euler("XYZ")
            o.scale = (1, 1, (y - x).length * 1.06)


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
    out = []
    for n, s in SIDES:
        pr = hull2([(f, u) for f, u in BELT.pts[::12]])
        pr = [(f * 1.04, max(0.02, 0.68 + (u - 0.68) * 1.20)) for f, u in pr]
        out.append((n + "Track", "Undercarriage", [(f, (TRACK_L + k * SHOE_W / 2) * s, u) for f, u in pr[::2] for k in (-1, 1)]))
    box = lambda f, l, u: [(a, b, c) for a in f for b in l for c in u]
    out.append(("CarBody", "Undercarriage", box((-1.15, 1.15), (-1.30, 1.30), (0.62, 1.45))))
    out.append(("House", "UpperStructure", box((-3.75, 1.45), (-1.75, 1.75), (1.50, 2.50))))
    out.append(("Engine", "UpperStructure", box((-3.75, -0.35), (-1.75, 1.75), (2.50, 3.20))))
    out.append(("Counterweight", "UpperStructure", [(f, l, u) for u in (1.44, 2.89) for f, l in ((-3.70, -1.75), (-3.70, 1.75), (-4.16, 1.65), (-4.38, 0.90), (-4.38, -0.90), (-4.16, -1.65))]))
    out.append(("Cabin", "UpperStructure", box((-0.66, 1.56), (0.52, 1.84), (1.70, 4.14))))
    top, low = edges(BOOM_LINE, 1, 0.03), edges(BOOM_LINE, -1, 0.03)
    for i, (a, b) in enumerate(((0, 6), (6, 12), (12, 18), (18, 24))):
        q = top[a:b + 1] + low[a:b + 1] + (disc((STICK0[0], STICK0[2]), 0.27, 8) if b == 24 else [])
        out.append((f"Boom_{i + 1}", "Boom", [(f, l, u) for f, u in hull2(q) for l in (-0.38, 0.38)]))
    out.append(("Stick_1", "Stick", [(f, l, u) for f, u in hull2([(6.80, 3.62), (6.92, 3.40), (7.42, 2.89), (7.96, 3.98), (7.72, 4.36), (7.26, 4.76), (7.0, 4.74)]) for l in (-0.30, 0.30)]))
    out.append(("Stick_2", "Stick", [(f, l, u) for f, u in hull2([(7.42, 2.89), (7.96, 4.02), (9.08, 1.90), (8.90, 1.52), (8.56, 1.65)]) for l in (-0.30, 0.30)]))
    bf, bu = BUCKET[0], BUCKET[2]
    out.append(("AttachmentMount", "AttachmentMount", box((bf - 0.46, bf + 0.70), (-0.44, 0.44), (bu - 0.52, bu + 0.12))))
    move = {"Boom": on_boom, "Stick": on_stick}
    return [(n, o, [move.get(o, lambda q: q)(q) for q in pts]) for n, o, pts in out]


def build_collision(col):
    PIV = {"Undercarriage": (0, 0, 0), "UpperStructure": SWING, "Boom": FOOT, "Stick": STICK, "AttachmentMount": BUCKET}
    return [col_solid(n, o, PIV[o], pts, col) for n, o, pts in collision_solids()]


# ================================================================== poses, clips, checks
def set_pose(boom=None, stick=None, bucket=None, swing=0.0):
    """Joint angles in the game's conventions (degrees); None: as modelled."""
    ob = bpy.data.objects
    for n, k, v in (("Boom", "boom", boom), ("Stick", "stick", stick), ("AttachmentMount", "bucket", bucket)):
        ob[n].rotation_euler.x = 0 if v is None else -math.radians(v - REST[k])
    ob["UpperStructure"].rotation_euler.z = math.radians(swing)
    bpy.context.view_layer.update()
    lay_hoses(bpy.context.evaluated_depsgraph_get())
    bpy.context.view_layer.update()
    return bpy.context.evaluated_depsgraph_get()


TRACK_PERIOD, TRACK_FRAMES = 3, 24
AIMED = ["BoomCylinder_L", "BoomCylinder_R", "BoomRod_L", "BoomRod_R", "StickCylinder", "StickRod", "MountCylinder", "MountRod", "MountRocker", "MountLink"]


def animate(rock):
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
        wheels = [(n + "Sprocket", 0.47), (n + "Idler", 0.47)] + [(f"{n}Roller_{i + 1}", 0.195) for i in range(len(ROLLERS))] + [(f"{n}Carrier_{i + 1}", 0.185) for i in range(2)]
        for w, r in wheels:
            z = ob[w].rotation_euler.z
            sg = 1 if s > 0 else -1  # the right side's wheels are turned round
            clip(ob[w], c, rotation_euler=[(fr, (sg * d / r * fr / TRACK_FRAMES, 0, z)) for fr in range(0, TRACK_FRAMES + 1, 4)])
    clip(ob["UpperStructure"], "swing", rotation_euler=[(fr, (0, 0, 2 * math.pi * fr / 192)) for fr in range(0, 193, 12)])
    # open over a boulder, down on it, close, lift, turn it, put it back: cylinders, linkage, jaws and hoses baked in
    # (frame, boom, stick, opening, rotator); the mount keeps the grapple upright, as a driver would
    R, half = REST, RockGrapple.OPEN * 0.45
    poses = [(0, R["boom"], R["stick"], half, 0), (30, 32, R["stick"], 52, 0), (66, 16, -52, 52, 0), (96, 16, -52, 24, 0), (138, 46, -62, 24, 0), (174, 46, -62, 24, 90), (216, 46, -62, 24, 0),
             (246, 16, -52, 24, 0), (264, 16, -52, 52, 0), (300, R["boom"], R["stick"], half, 0)]
    hoses = {o.name: [] for o in ob if o.name.startswith("MountHose_")}
    jaws = [j.name for j, _ in rock.jaws] + [x for k in rock.cyl for x in (k, CYLINDERS[k]["rod"])] + [rock.rot.name]
    keys = {n: [] for n in AIMED + ["Boom", "Stick", "AttachmentMount"] + jaws}
    for fr in range(0, 301, 6):
        a, b = next((x, y) for x, y in zip(poses, poses[1:]) if x[0] <= fr <= y[0])
        t = (fr - a[0]) / (b[0] - a[0])
        t = t * t * (3 - 2 * t)
        bo, st, op, tu = (x + (y - x) * t for x, y in zip(a[1:], b[1:]))
        rock.pose(op, tu)
        dg = set_pose(bo, st, -90 - bo - st)
        for n in keys:
            e = ob[n].evaluated_get(dg)
            keys[n].append((fr, tuple((e.parent.matrix_world.inverted() @ e.matrix_world).to_euler("XYZ"))))
        for n, k in hoses.items():
            o = ob[n]
            r = o.rotation_euler.copy()
            if k:
                r.make_compatible(k[-1][2])
            k.append((fr, o.location.copy(), r, o.scale.copy()))
    rock.pose()
    set_pose()
    driven = ("MountRocker", "MountLink")
    for n, k in keys.items():
        if n not in driven:  # those are driven: written for the export only
            clip(ob[n], "work_cycle", rotation_euler=k)
    for n, k in hoses.items():
        clip(ob[n], "work_cycle", location=[(a, l) for a, l, r, c in k], rotation_euler=[(a, r) for a, l, r, c in k], scale=[(a, c) for a, l, r, c in k])
    return {n: keys[n] for n in driven}


def check(vis, grapples):
    ob, rep = bpy.data.objects, {}
    dg = set_pose()
    lo, hi = bounds(dg, vis)
    rep["size_m"] = {"length": round(float(hi[1] - lo[1]), 2), "width": round(float(hi[0] - lo[0]), 2), "height": round(float(hi[2] - lo[2]), 2), "lowest": round(float(lo[2]), 3)}
    print(rep)
    assert 12.0 <= hi[1] - lo[1] <= 13.0 and 3.45 <= hi[0] - lo[0] <= 3.75 and 4.5 <= hi[2] - lo[2] <= 5.1, rep
    assert abs(lo[2]) < 0.02, rep
    # cylinders stay in their barrels, eyes in line, and the linkage closed, over the whole of every joint's range
    mine = ["BoomCylinder_L", "BoomCylinder_R", "StickCylinder", "MountCylinder"]
    stroke, gap = {n: [9.0, 0.0] for n in mine}, 0.0
    sweep_ = [(b, None, None) for b in np.linspace(*RANGE["boom"], 14)] + [(None, s, None) for s in np.linspace(*RANGE["stick"], 14)] + [(None, None, k) for k in np.linspace(*RANGE["bucket"], 30)]
    for q in sweep_:
        dg = set_pose(*(None if v is None else float(v) for v in q))
        W = lambda n: ob[n].evaluated_get(dg).matrix_world
        for n in mine:
            c = CYLINDERS[n]
            A, B_ = W(c["base"]).translation, W(c["end"]).translation
            d = (B_ - A).length
            stroke[n] = [min(stroke[n][0], d), max(stroke[n][1], d)]
            for o in (n, c["rod"]):
                gap = max(gap, (W(o).to_3x3() @ Vector((0, -1, 0)) - (B_ - A).normalized()).length)
        j1 = W("MountRocker") @ ((P(*LINK_J) - P(*ROCKER)) * SC)
        j2 = W("MountLink") @ ((P(*LINK_J) - P(*LINK_B)) * SC)
        gap = max(gap, (j1 - j2).length)
    # nothing runs into anything: the arm's meshes at every joint's ends and between, but for the hinges themselves
    hits, n_ = [], 0
    for b_ in np.linspace(*RANGE["boom"], 5):
        for s_ in np.linspace(*RANGE["stick"], 6):
            for k_ in np.linspace(*RANGE["bucket"], 5):
                dg = set_pose(float(b_), float(s_), float(k_))
                n_ += 1
                at = lambda n: ob[n].evaluated_get(dg).matrix_world.translation
                q = (round(float(b_)), round(float(s_)), round(float(k_)))
                pairs = [("Stick", "AttachmentMount", at("AttachmentMount"), 0.55 * SC), ("Boom", "AttachmentMount", None, 0), ("Boom", "Stick", at("Stick"), 0.63 * SC), ("StickCylinder", "Stick", at("StickRod"), 0.32),
                         ("MountCylinder", "Stick", at("MountCylinder"), 0.32), ("BoomCylinder_L", "Boom", at("BoomRod_L"), 0.32), ("BoomCylinder_L", "Cabin", None, 0), ("Boom", "Cabin", None, 0),
                         ("Boom", "Undercarriage", None, 0), ("BoomCylinder_L", "LeftTrack", None, 0)]
                pairs += [("Stick", x, None, 0) for x in ("RockGrapple", "RockRotator", "RockUpperHousing", "SortingUpperHousing")]
                hits += [(a, b, q) for a, b, c, d in pairs if not clear(dg, a, b, c, d)]
    rep["arm_poses_checked"] = n_
    assert not hits, (len(hits), {(a, b): [q for x, y, q in hits if (x, y) == (a, b)][:6] for a, b, _ in hits})
    # both grapples, hanging straight as they do at work, wide open and turned any way: clear of the arm and the machine
    for g in grapples:
        for turn in (0, 45, 90, 135):
            g.pose(g.open_deg, turn)
            for bo in (0, 25, 50):
                for st in (-110, -90, -65, -40):
                    if not RANGE["bucket"][0] <= -90 - bo - st <= RANGE["bucket"][1]:
                        continue
                    dg = set_pose(bo, st, -90 - bo - st)
                    n_ += 1
                    for j, _ in g.jaws:
                        if ob[j.name].evaluated_get(dg).matrix_world.translation.y > -4.4 * SC:
                            continue  # so near the tracks that no driver works there
                        hits += [(j.name, x, (bo, st, turn)) for x in ("Stick", "Boom", "MountCylinder", "Cabin") if not clear(dg, j.name, x)]
        g.pose()
    rep["grapples_on_the_arm_poses_checked"] = n_ - rep["arm_poses_checked"]
    assert not hits, (len(hits), {(a, b): [q for x, y, q in hits if (x, y) == (a, b)][:6] for a, b, _ in hits})
    set_pose()
    rep["cylinders_m (closed, open, barrel)"] = {n: [round(a, 3), round(b, 3), CYLINDERS[n]["barrel"]] for n, (a, b) in stroke.items()}
    rep["linkage_gap_m"] = round(gap, 5)
    assert gap < 2e-3, gap
    for n, (a, b) in stroke.items():
        L = CYLINDERS[n]["barrel"]
        assert a > L + 0.045 and b < 2 * L - 0.09, (n, a, b, L)
    # each grapple sits on the mount: its origin on the coupling, its flange against the mount's, its bolts on the same circle
    m = ob["AttachmentMount"].matrix_world
    for g in grapples:
        d = (g.root.matrix_world.translation - m @ ((P(*COUPLING) - P(*BUCKET)) * SC)).length
        top = max(v.co.z for v in g.root.data.vertices)
        low = min(v.co.z for v in ob["AttachmentMount"].data.vertices if math.hypot(v.co.x, v.co.y) > 0.45 * SC and math.hypot(v.co.x, v.co.y) < 0.48 * SC and -0.525 * SC < v.co.z < -0.5 * SC)
        assert d < 1e-5 and abs(top) < 1e-4 and abs(low + 0.52 * SC) < 1e-4, (g.name, d, top, low)
    rep["both_grapples_on_the_coupling"] = True
    drawn, ms = triangles(vis)
    rep["triangles_drawn"], rep["triangles_stored"] = drawn, sum(ms.values())
    rep["triangles_by_mesh"] = dict(sorted(ms.items(), key=lambda x: -x[1])[:14])
    rep["coplanar"] = {m.name: x[:6] for m in {o.data for o in vis if o.type == "MESH"} if (x := coplanar(m))}
    return rep


# ================================================================== metadata: what the game's excavator loader and machine need
def metadata(rep, solids, rock, sorting, rock_solids, sort_solids, vis):
    J = lambda k, speed, accel: {"start": {"boom": 28.0, "stick": -62.0, "bucket": -56.0}[k], "min": RANGE[k][0], "max": RANGE[k][1], "speed": speed, "accel": accel}
    m = met
    contacts = [[m(TRACK_L * s), 0, m(f)] for _, s in SIDES for f in ROLLERS + [IDLER[0], SPROCKET[0]]]
    ends = [(v3((a[0], a[1] * s, a[2])), v3((b[0], b[1] * s, b[2]))) for a, b, s in ((*BOOM_CYL, 1), (*BOOM_CYL, -1), (*STICK_CYL, 1), (BUCKET_CYL_A, LINK_J, 1))]
    cyl = rep["cylinders_m (closed, open, barrel)"]
    att = lambda g, mod, s: {"asset": g.name + ".glb", "opening_m": max(rep[g.name]["opening_m"].values()), "for": s, **g.meta(mod.TIP, mod.GRIP, None)}
    a1, a2 = att(rock, RockGrapple, "single boulders"), att(sorting, SortingGrapple, "rubble and small rocks; what is smaller than the gaps falls through")
    for a, s in ((a1, rock_solids), (a2, sort_solids)):
        a["collision"]["solids"] = s
    return {
        "name": "ROCK HANDLER", "model": "RH-50", "asset": NAME + ".glb", "generator": NAME + ".py",
        "status": "keys follow the RB-36's (art/HydraulicBreakerExcavator): ExcavatorSpec, the Joint table and RigTracks of native/src/machines/excavator*.hpp; nothing reads this file at run time",
        "axes": "+x the driver's left, +y up, +z forward (towards the grapple); metres; origin on the ground under the slewing centre; the game's machine frame puts the track bottoms at y = -0.5",
        "spec": {"mass": 50000, "arm_mass": 7800, "engine_kw": 290, "arm_force": 420000, "swing_torque": 260000, "lift_kg_at_reach": 20000, "note": "design targets; mass with the arm (7.8 t) and a grapple (3.6 or 2.9 t)"},
        "size": rep["size_m"],
        "joints_deg": {"boom": J("boom", 15, 26), "stick": J("stick", 19, 34), "bucket": J("bucket", 32, 60), "swing": {"start": 0, "min": None, "max": None, "speed": 21, "accel": 18},
                       "convention": "boom: pitch of foot to stick pin; stick: pitch of stick pin to mount pin, less the boom's; bucket: pitch of mount pin to the closed grapple's points, less the stick's; node.rotation.x = -(angle - rest)"},
        "rest_deg": {k: round(v, 3) for k, v in REST.items()},
        "nodes": {"under": "Undercarriage", "house": "UpperStructure", "boom": "Boom", "stick": "Stick", "bucket": "AttachmentMount", "rocker": "MountRocker", "hlink": "MountLink",
                  "cab": "Cabin", "door": "CabinDoor", "engine": "EngineCompartment", "counterweight": "Counterweight", "tracks": ["LeftTrack", "RightTrack"]},
        "pivots": {"swing": v3(SWING), "boomFoot": v3(FOOT), "boomStick": v3(STICK), "bucket": v3(BUCKET), "rocker": v3(ROCKER), "linkJ": v3(LINK_J), "linkB": v3(LINK_B), "coupling": v3(COUPLING)},
        "mount": {"couplingLocal": rel(COUPLING, BUCKET), "axis": [0, -1, 0],
                  "hoses": {"pieces": HOSE_N, "on_the_stick": [rel(HOSE_A[s], STICK) for s in (1, -1)], "on_the_mount": [rel(HOSE_B[s], BUCKET) for s in (1, -1)]}},
        "attachments": {"RockGrapple": a1, "SortingGrapple": a2},
        "cylinders": {n: {**CYLINDERS[n], "closed_m": cyl[n][0], "open_m": cyl[n][1], "base_at": a, "end_at": b} for n, (a, b) in zip(cyl, ends)},
        "tracks": {"halfSpan": m(TRACK_L), "shoeWidth": m(SHOE_W), "pitch": m(BELT.length / SHOES), "shoes": SHOES, "length": m(BELT.length),
                   "idler": {"y": m(IDLER[1]), "z": m(IDLER[0]), "r": m(0.62)}, "sprocket": {"y": m(SPROCKET[1]), "z": m(SPROCKET[0]), "r": m(0.62)}, "contacts": contacts,
                   "belt_pins_yz": [[m(u), m(f)] for f, u in (BELT.at(BELT.length * k / 96) for k in range(96))],
                   "wheel_radius": {"Sprocket": m(0.47), "Idler": m(0.47), "Roller": m(0.195), "Carrier": m(0.185)}},
        "clips": ["left_track_forward", "right_track_forward", "swing", "work_cycle", "rotate", "jaws"],
        "materials": sorted({x.name for o in vis if o.type == "MESH" for x in o.data.materials}),
        "triangles": {"drawn": rep["triangles_drawn"], "stored": rep["triangles_stored"]},
        "collision": {"frame": "points from the node's own origin, in the game's axes", "solids": solids},
    }


if __name__ == "__main__":
    kit.begin(NAME)
    scene = bpy.context.scene
    ob = bpy.data.objects
    root = node(NAME, None, None, (0, 0, 0))
    build_undercarriage(root)
    upper = build_upper(root)
    build_cab(upper)
    boom = build_boom(upper)
    stick, rocker, link = build_stick(boom)
    mount = build_mount(stick)
    link.parent = mount
    link.location = (P(*LINK_B) - P(*BUCKET)) * SC
    LR = (("_L", 1), ("_R", -1))
    build_cylinder("Boom", BOOM_CYL[0], ob["HydraulicCylinders"], SWING, BOOM_CYL[1], boom, FOOT, 0.165, 1.82, 0.085, LR)
    build_cylinder("Stick", STICK_CYL[0], boom, FOOT, STICK_CYL[1], stick, STICK, 0.160, 2.40, 0.115)
    build_cylinder("Mount", BUCKET_CYL_A, stick, STICK, LINK_J, rocker, ROCKER, 0.140, 1.78, 0.115)
    drive_linkage(mount, rocker, link)
    build_hoses(stick)
    machine = list(ob)
    # ---- both grapples on the one coupling, each in a collection of its own
    rock = RockGrapple.make(mount, COUPLING, BUCKET)
    sorting = SortingGrapple.make(mount, COUPLING, BUCKET)
    cols = {}
    for n, os_ in (("Machine", machine), ("RockGrapple", rock.objects()), ("SortingGrapple", sorting.objects())):
        cols[n] = bpy.data.collections.new(n)
        scene.collection.children.link(cols[n])
        for o in os_:
            scene.collection.objects.unlink(o)
            cols[n].objects.link(o)
    col = bpy.data.collections.new("Collision")
    scene.collection.children.link(col)
    vis = [o for o in ob if o.name in cols["Machine"].objects or o.name in cols["RockGrapple"].objects]
    rock.pose()
    sorting.pose()
    # the grapples' own checks, before anything else hangs on them
    own = {g.name: g.check(mod.TIP) for g, mod in ((rock, RockGrapple), (sorting, SortingGrapple))}
    solids = build_collision(col)
    rock_solids, sort_solids = rock.solids(RockGrapple.JAW_SOLIDS, col), sorting.solids(SortingGrapple.JAW_SOLIDS, col)
    rep = check(vis, (rock, sorting))
    rep.update(own)
    root["pivots"] = "each node's origin; +x left, +y up, +z forward; the arm's joints and the jaws turn about x (positive lowers), the house and the rotators about y"
    root["metadata"] = NAME + ".json"
    root["boom_deg"], root["stick_deg"], root["mount_deg"] = (list(RANGE[k]) for k in ("boom", "stick", "bucket"))
    linkage = animate(rock)
    for g in (rock, sorting):
        g.animate()
    set_pose()
    cols["SortingGrapple"].hide_render = True
    bpy.context.view_layer.layer_collection.children["SortingGrapple"].hide_viewport = True   # the eye and the camera in the outliner show it; hide the other one
    meta = metadata(rep, solids, rock, sorting, rock_solids, sort_solids, vis)

    def baked():  # for the export only: the linkage's drivers become keys
        for n, k in linkage.items():
            ob[n].driver_remove("rotation_euler", 0)
            clip(ob[n], "work_cycle", rotation_euler=k)
    rep["glb"] = save_all(NAME, meta, vis, 300, baked)
    print(compact(rep))
