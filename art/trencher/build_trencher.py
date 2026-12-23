"""Builds the tracked chain trencher for Dirt Sandbox: a .blend to work on, and a .glb for the game.

    blender --background --python build_trencher.py -- [out dir]
or, with the bpy module:  python build_trencher.py [out dir]

Every moving part is an object whose origin is its pivot, so the game (or Blender's timeline) only has to turn or slide
it; README.md lists them. Sizes come from the reference sheet, taking the tracks as 4.2 m long.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import bpy
from mathutils import Matrix, Vector
from kit import Loop, Materials, P, Part, node

ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [a for a in sys.argv[1:] if not a.startswith("-")]
OUT = os.path.abspath(ARGS[0]) if ARGS else HERE

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.name = "trencher"
M = Materials()
part = lambda: Part(M)
coll = scene.collection
SIDES = (("L", 1), ("R", -1))

# ---- where things turn (f, l, u)
HEAD = (1.95, 0, 1.22)           # the chain's drive shaft: the digging boom and the crumber arm both swing on it
NOSE = (4.80, 0, 0.81)
CHAIN = Loop((NOSE[0], NOSE[2], 0.50), (HEAD[0], HEAD[2], 0.36))
CHAIN_N, PATTERN = 56, 4         # links, and after how many the teeth repeat
TRACK_L = 1.07                   # the middle of a track
TRACK = Loop((1.68, 0.425, 0.345), (-1.68, 0.425, 0.345))
TRACK_N = 46
AUGER_ARM = (1.80, 0, 0.72)
AUGER = (2.92, 0, 0.36)
SLIDE = (3.60, 0, 1.955)         # the crumber's inner arm in its sleeve
SHOE = (5.78, 0, 1.40)
DIG_DOWN = math.radians(50)      # how far the boom goes down

root = node("trencher", None, None, (0, 0, 0))


def mirror(l):
    return (min(l), max(l))


def bolts(p, pts, d, **k):
    for x in pts:
        p.bolt(x, d, **k)


# ================================================================ chassis: frame, decks, engine, mast
def build_chassis():
    p = part()
    Y, K = "paint_yellow", "paint_black"
    # Main frame between the tracks, and the cross tubes that carry them.
    p.box((-2.15, 1.45), (-0.55, 0.55), (0.50, 0.90), K, 0.02)
    p.box((-2.05, 1.40), (-0.80, 0.80), (0.86, 0.96), Y, 0.015)
    for f in (-1.15, 1.0):
        p.box((f - 0.16, f + 0.16), (-0.82, 0.82), (0.36, 0.62), K, 0.02)
    # Deck edge under the cab and the bodywork.
    p.box((-2.25, 1.59), (-0.97, 0.97), (0.92, 0.998), Y, 0.012)

    # ---- lower side boxes (tanks and lockers)
    for l in ((0.62, 0.99), (-0.99, -0.62)):
        p.box((-2.27, -0.27), l, (1.00, 1.42), Y, 0.018, 2)
    side = lambda s: 0.99 * s
    for _, s in SIDES:  # cooling slots with their slanted vanes, along the bottom of the box
        p.box((-1.90, -0.42), mirror((side(s) - 0.004 * s, side(s) + 0.003 * s)), (1.015, 1.075), "rubber", 0)
        for k in range(9):
            f = -1.86 + k * 0.17
            p.prism([(f, 1.017), (f + 0.022, 1.017), (f + 0.062, 1.073), (f + 0.04, 1.073)], mirror((side(s), side(s) + 0.008 * s)), Y, 0)
        bolts(p, [(f, side(s), 1.385) for f in (-2.2, -1.72, -1.25, -0.78, -0.32)], (0, s, 0), r=0.010, h=0.007)
    # Right: the big locker beside the engine, and the step box ahead of it.
    p.box((-0.54, 0.26), (-1.005, -0.55), (0.995, 1.56), Y, 0.018, 2)
    p.box((0.27, 0.62), (-0.97, -0.50), (1.00, 1.83), Y, 0.018, 2)
    p.box((0.63, 1.52), (-0.96, -0.36), (1.00, 1.34), Y, 0.018, 2)
    p.box((-0.24, 0.02), (-1.011, -0.99), (1.13, 1.32), "grille_black", 0)
    p.box((0.12, 0.19), (-1.016, -0.99), (1.20, 1.33), K, 0.006)
    for a, b in ((0.68, 1.05), (1.09, 1.46)):  # lids on the right deck
        p.box((a, b), (-0.92, -0.42), (1.335, 1.352), Y, 0.005)
        bolts(p, [(f, l, 1.35) for f in (a + 0.05, b - 0.05) for l in (-0.88, -0.46)], (0, 0, 1), r=0.009, h=0.008)

    # ---- hood
    hood = [(-0.86, 1.40), (0.86, 1.40), (0.86, 2.02), (0.72, 2.13), (-0.72, 2.13), (-0.86, 2.02)]
    front = [(-0.10, l, u) for l, u in hood]
    p.loft(front, [(-1.88, l, 1.40 + (u - 1.40) * 0.94) for l, u in hood], Y, 0.02, 2)
    p.box((-1.30, -0.62), (-0.40, 0.52), (2.06, 2.145), Y, 0.015)
    p.box((-1.86, -1.36), (-0.60, 0.60), (2.03, 2.105), Y, 0.012)
    p.box((-0.60, -0.17), (-0.42, 0.42), (2.11, 2.150), K, 0.01)
    p.box((-0.57, -0.20), (-0.39, 0.39), (2.148, 2.156), "grille_black", 0)
    p.box((-1.80, -1.42), (-0.50, 0.50), (2.10, 2.112), "grille_black", 0)
    # Doors with their grilles; frames of a millimetre or two are seams, as on the sheet-metal of the real ones.
    def door(f, u, s, grille):
        l = 0.86 * s
        p.box(f, mirror((l - 0.01 * s, l + 0.014 * s)), u, Y, 0.006)
        if grille:
            g = 0.045
            p.box((f[0] + g, f[1] - g), mirror((l + 0.012 * s, l + 0.017 * s)), (u[0] + g, u[1] - g), "grille_yellow", 0)
        p.box((f[1] - 0.034, f[1] - 0.004), mirror((l + 0.012 * s, l + 0.034 * s)), (u[0] + 0.19, u[0] + 0.26), "steel_worn", 0.004)
    door((-1.12, -0.52), (1.45, 1.96), 1, True)
    door((-1.78, -1.20), (1.45, 1.94), 1, True)
    door((-1.80, -1.08), (1.45, 1.94), -1, True)
    door((-1.02, -0.50), (1.45, 1.96), -1, False)
    for _, s in SIDES:
        bolts(p, [(f, 0.86 * s, u) for f in (-0.16, -1.155, -1.83) for u in (1.46, 1.70, 1.93)], (0, s, 0), r=0.010, h=0.008)
    # Right: the oil cooler in its cage, ahead of the hood.
    p.box((-0.40, 0.04), (-0.93, -0.80), (1.58, 2.06), "aluminium", 0.012)
    p.box((-0.36, 0.0), (-0.945, -0.92), (1.62, 2.02), "grille_black", 0)

    # ---- on the hood: exhaust, air cleaner, filters, beacon, grab rails
    p.cyl((-1.06, 0.12, 2.12), (-1.06, 0.12, 2.17), 0.15, "aluminium", 20)
    p.cyl((-1.06, 0.12, 2.15), (-1.06, 0.12, 2.42), 0.118, "aluminium", 20, bevel=0.012)
    p.tube([(-1.06, 0.12, 2.40), (-1.06, 0.12, 2.56), (-1.10, 0.12, 2.68), (-1.20, 0.12, 2.745), (-1.27, 0.12, 2.755)], 0.062, "aluminium", 14, 4)
    p.cyl((-1.268, 0.12, 2.755), (-1.272, 0.12, 2.755), 0.054, "rubber", 14)
    p.cyl((-0.66, 0.20, 2.27), (-0.66, -0.30, 2.27), 0.105, "aluminium", 18, bevel=0.015)
    p.box((-0.74, -0.58), (-0.24, 0.14), (2.14, 2.22), "aluminium", 0.01)
    p.cyl((-0.66, -0.05, 2.36), (-0.66, -0.05, 2.44), 0.05, "aluminium", 12, bevel=0.008)
    p.cyl((-0.66, -0.05, 2.43), (-0.66, -0.05, 2.47), 0.025, "rubber", 8)
    p.box((-0.33, -0.17), (-0.02, 0.18), (2.15, 2.33), "rubber", 0.02)
    p.cyl((-0.25, 0.08, 2.32), (-0.25, 0.08, 2.37), 0.055, "rubber", 12)
    p.tube([(-0.50, 0.10, 2.27), (-0.40, 0.10, 2.27), (-0.34, 0.10, 2.25)], 0.045, "rubber", 10, 4)
    p.cyl((-0.17, 0.93, 1.72), (-0.17, 0.93, 1.98), 0.062, "rubber", 14, bevel=0.012)  # the fuel filter, on its bracket
    p.cyl((-0.17, 0.93, 1.98), (-0.17, 0.93, 2.03), 0.070, "steel_worn", 14, bevel=0.008)
    p.box((-0.24, -0.092), (0.80, 0.90), (1.93, 2.01), Y, 0.008)
    p.cyl((0.45, -0.72, 1.83), (0.45, -0.72, 2.22), 0.022, K, 8)
    p.cyl((0.45, -0.72, 2.21), (0.45, -0.72, 2.24), 0.075, K, 14)
    p.cyl((0.45, -0.72, 2.24), (0.45, -0.72, 2.36), 0.064, "lamp_amber", 14, r2=0.052, bevel=0.012)
    for _, s in SIDES:
        p.tube([(-1.62, 0.68 * s, 2.06), (-1.62, 0.68 * s, 2.16), (-1.80, 0.68 * s, 2.15), (-1.80, 0.68 * s, 2.05)], 0.012, "rubber", 6, 0)

    # ---- the gap between cab and engine, on the left: hydraulic tank, valve block, plumbing
    p.box((-0.25, 0.14), (0.52, 0.86), (1.00, 1.86), Y, 0.015)
    p.cyl((-0.24, 0.90, 1.11), (0.20, 0.90, 1.11), 0.075, "chrome", 16, bevel=0.01)
    p.cyl((-0.24, 0.90, 1.28), (0.20, 0.90, 1.28), 0.082, "rubber", 16, bevel=0.014)
    p.box((-0.16, 0.10), (0.86, 0.93), (1.46, 1.66), "steel_worn", 0.01)
    for k in range(4):
        p.cyl((-0.12 + k * 0.065, 0.93, 1.56), (-0.12 + k * 0.065, 0.965, 1.56), 0.022, "steel_worn", 6)
        p.tube([(-0.12 + k * 0.065, 0.95, 1.60), (-0.11 + k * 0.06, 0.97, 1.70), (-0.03 + k * 0.02, 0.93, 1.80), (0.12, 0.80 - k * 0.04, 1.84)], 0.014, "rubber", 6, 4)

    # ---- rear: the radiator pack, bumper, lamps, hitch, lifting eyes
    p.box((-2.42, -1.86), (-0.86, 0.86), (0.98, 2.09), K, 0.02, 2)
    for _, s in SIDES:
        p.box((-2.36, -1.95), mirror((0.858 * s, 0.866 * s)), (1.06, 1.80), "grille_black", 0)
        p.box((-2.33, -2.02), mirror((0.858 * s, 0.868 * s)), (1.90, 1.95), "aluminium", 0.003)
        p.cyl((-2.24, 0.62 * s, 2.07), (-2.24, 0.62 * s, 2.13), 0.04, K, 10)
        ring = [(-2.24 + 0.058 * math.cos(w), 0.62 * s, 2.185 + 0.058 * math.sin(w)) for w in (2 * math.pi * k / 14 for k in range(15))]
        p.tube(ring, 0.017, K, 6, 0)
        p.box((-2.435, -2.41), mirror((0.70 * s, 0.80 * s)), (1.84, 1.95), "lamp_red", 0.008)
        p.box((-2.655, -2.60), mirror((0.62 * s, 0.82 * s)), (0.92, 1.02), "lamp_red", 0.008)
        p.tube([(-2.43, 0.80 * s, 1.16), (-2.50, 0.80 * s, 1.18), (-2.50, 0.80 * s, 1.46), (-2.43, 0.80 * s, 1.48)], 0.013, "rubber", 6, 0)
    p.prism_f([(-0.66, 1.08), (0.66, 1.08), (0.66, 1.98), (-0.66, 1.98)], (-2.45, -2.41), K, 0.012)
    p.box((-2.462, -2.445), (-0.57, 0.57), (1.17, 1.89), "grille_black", 0)
    bolts(p, [(-2.45, l, u) for l in (-0.615, 0, 0.615) for u in (1.125, 1.935)], (-1, 0, 0), r=0.012)
    p.box((-2.62, -2.20), (-0.94, 0.94), (0.84, 1.07), K, 0.02, 2)
    p.box((-2.72, -2.60), (-0.14, 0.14), (0.60, 0.98), K, 0.015)
    for s in (-1, 1):
        p.box((-2.86, -2.70), mirror((0.055 * s, 0.085 * s)), (0.62, 0.82), K, 0.008)
    p.cyl((-2.80, 0, 0.58), (-2.80, 0, 0.90), 0.028, "steel_worn", 10)
    p.cyl((-2.80, 0, 0.90), (-2.80, 0, 0.93), 0.045, "steel_worn", 10)

    # ---- the mast the digging gear hangs from: two cheeks round the chain, tied at the top
    for _, s in SIDES:
        cheek = [(1.42, 0.62), (1.95, 0.70), (2.22, 1.02), (2.24, 1.42), (2.08, 2.02), (1.98, 2.38), (1.62, 2.42), (1.42, 1.90)]
        p.prism(cheek, mirror((0.52 * s, 0.585 * s)), Y, 0.012)
        p.prism([(1.62, 0.92), (2.10, 1.05), (2.12, 1.40), (1.98, 1.90), (1.70, 1.95), (1.60, 1.50)], mirror((0.585 * s, 0.603 * s)), Y, 0.008)
        p.cyl((HEAD[0], 0.56 * s, HEAD[2]), (HEAD[0], 0.665 * s, HEAD[2]), 0.21, K, 24, bevel=0.018)  # the chain's hydraulic motors
        p.cyl((HEAD[0], 0.66 * s, HEAD[2]), (HEAD[0], 0.80 * s, HEAD[2]), 0.13, K, 18, bevel=0.015)
        bolts(p, [(HEAD[0] + 0.175 * math.cos(w), 0.664 * s, HEAD[2] + 0.175 * math.sin(w)) for w in (math.pi * k / 5 for k in range(10))], (0, s, 0), r=0.013)
        bolts(p, [(1.68, 0.602 * s, 1.86), (1.96, 0.602 * s, 1.83), (2.07, 0.602 * s, 1.52), (1.66, 0.602 * s, 1.52)], (0, s, 0), r=0.016)
        # eyes of the lift cylinder (low) and the crumber's cylinder (high)
        for l in (0.415, 0.505):
            p.prism([(1.24, 0.50), (1.46, 0.50), (1.42, 0.70), (1.28, 0.70)], mirror(((l - 0.012) * s, (l + 0.012) * s)), K, 0.004)
        p.cyl((1.35, 0.39 * s, 0.62), (1.35, 0.535 * s, 0.62), 0.032, "steel_worn", 12)
        for l in (0.235, 0.325):
            p.prism([(1.62, 2.40), (1.84, 2.40), (1.77, 2.56), (1.69, 2.56)], mirror(((l - 0.011) * s, (l + 0.011) * s)), Y, 0.004)
        p.cyl((1.73, 0.215 * s, 2.50), (1.73, 0.345 * s, 2.50), 0.026, "steel_worn", 12)
    p.box((1.60, 1.99), (-0.60, 0.60), (2.28, 2.42), Y, 0.018, 2)
    p.box((1.42, 1.60), (-0.60, 0.60), (0.62, 2.10), Y, 0.015)
    p.box((1.30, 1.58), (-0.612, 0.02), (1.33, 1.98), Y, 0.015)

    # ---- hoses from the pumps over to the boom (they stop at the mast; the boom's own start there)
    for k in range(5):
        l = -0.40 - 0.045 * k
        p.tube([(-0.05, l + 0.12, 2.00), (0.35, l + 0.02, 2.20 + 0.02 * k), (0.95, l - 0.02, 2.17 + 0.02 * k), (1.35, l, 2.02), (1.56, l * 0.95 - 0.02, 2.06), (1.62, l * 0.9, 2.28)], 0.020, "rubber", 8, 5)
        p.cyl((1.60, l * 0.9, 2.25), (1.66, l * 0.9, 2.36), 0.027, "steel_worn", 6)
    for k in range(3):  # down the right cheek to the chain motor
        u = 1.95 - 0.08 * k
        p.tube([(1.60, -0.64, u), (1.80, -0.74 - 0.02 * k, u - 0.05), (1.98, -0.80, 1.60 - 0.05 * k), (1.95 + 0.05 * (k - 1), -0.79, 1.30)], 0.018, "rubber", 8, 5)
    ob = node("chassis", p.mesh("chassis"), root, (0, 0, 0))
    return ob


# ================================================================ cab
def build_cab(chassis):
    p, g, d, dg = part(), part(), part(), part()
    Y = "paint_yellow"
    F0, F1, L0, L1, U0, U1 = 0.16, 1.64, 0.08, 1.12, 1.00, 2.88
    C = 0.13  # the front corners are cut off
    # floor, roof, pillars
    p.prism_u([(F0, L0), (F1, L0), (F1, L1 - C), (F1 - C, L1), (F0, L1)], (0.94, 0.999), Y, 0.008)
    roof = [(F0 - 0.02, L0 - 0.02), (F1 - 0.02, L0 - 0.02), (F1 + 0.03, L0 + 0.05), (F1 + 0.03, L1 - C), (F1 - C, L1 + 0.02), (F0 - 0.02, L1 + 0.02)]
    p.loft([(f, l, U1 - 0.02) for f, l in roof], [(f - 0.02 if f > 1 else f + 0.03, l * 0.94 + 0.035, U1 + 0.075) for f, l in roof], Y, 0.02, 2)
    # front: two columns of windows, upper and lower
    kw = dict(mat=Y, glass_part=g)
    p.wall((F1, L0, U0), (0, 1, 0), (0, 0, 1), (L1 - C - L0, U1 - U0),
           [(0.05, 0.14, 0.27, 0.84), (0.05, 0.94, 0.27, 1.78), (0.34, 0.14, 0.86, 0.84), (0.34, 0.94, 0.86, 1.78)], **kw)
    # the cut corner
    s = 1 / math.sqrt(2)
    p.wall((F1, L1 - C, U0), (-s, s, 0), (0, 0, 1), (C / s, U1 - U0), [], **kw)
    # left side: the frame round the door
    W = F1 - C - F0
    p.wall((F1 - C, L1, U0), (-1, 0, 0), (0, 0, 1), (0.10, U1 - U0), [], **kw)
    p.wall((F0 + 0.17, L1, U0), (-1, 0, 0), (0, 0, 1), (0.17, U1 - U0), [], **kw)
    p.wall((F1 - C - 0.10, L1, 2.76), (-1, 0, 0), (0, 0, 1), (W - 0.27, U1 - 2.76), [], **kw)
    # inner side and back
    p.wall((F0 + 0.031, L0, U0), (1, 0, 0), (0, 0, 1), (F1 - F0 - 0.062, U1 - U0), [(0.21, 0.98, 0.69, 1.76), (0.79, 0.98, 1.27, 1.76)], **kw)
    p.wall((F0, L1, U0), (0, -1, 0), (0, 0, 1), (L1 - L0, U1 - U0), [(0.20, 1.22, 0.84, 1.74)], **kw)
    # door, on its own hinge (rear edge)
    hinge = (F0 + 0.17, L1, 0)
    dw = W - 0.27 - 0.012
    d.wall((F1 - C - 0.106, L1 + 0.012, 1.02), (-1, 0, 0), (0, 0, 1), (dw, 1.73), [(0.10, 0.86, dw - 0.10, 1.64)], Y, glass_part=dg)
    d.box((1.30, 1.36), (L1 + 0.01, L1 + 0.045), (1.72, 1.75), "rubber", 0.006)
    d.cyl((1.33, L1 + 0.01, 1.68), (1.33, L1 + 0.03, 1.68), 0.018, "steel_worn", 10)
    for u in (1.22, 2.02, 2.60):
        d.cyl((hinge[0], L1 + 0.018, u), (hinge[0], L1 + 0.018, u + 0.09), 0.016, "steel_worn", 8)
    # grab rail and mirror-side bar, step ladder
    p.tube([(0.24, L1, 1.62), (0.24, L1 + 0.10, 1.64), (0.24, L1 + 0.10, 2.58), (0.24, L1, 2.60)], 0.013, "rubber", 6, 0)
    for f in (0.62, 1.04):
        p.tube([(f, 1.04, 1.02), (f, 1.18, 0.98), (f, 1.31, 0.62), (f, 1.33, 0.46)], 0.016, "paint_black", 6, 0)
    for l, u in ((1.19, 0.945), (1.25, 0.77), (1.305, 0.60), (1.328, 0.47)):
        p.box((0.61, 1.05), (l - 0.05, l + 0.05), (u - 0.012, u + 0.012), "paint_black", 0.004)
    # work lamps, front and back
    for f, l, k in ((F1 + 0.03, 0.18, 1), (F1 + 0.03, 0.90, 1), (F0 - 0.03, 0.22, -1), (F0 - 0.03, 0.98, -1)):
        p.box((min(f, f + 0.05 * k), max(f, f + 0.05 * k)), (l - 0.075, l + 0.075), (2.79, 2.89), "rubber", 0.01)
        p.box((min(f + 0.05 * k, f + 0.056 * k), max(f + 0.05 * k, f + 0.056 * k)), (l - 0.06, l + 0.06), (2.805, 2.875), "lamp_clear", 0)
    # wipers
    for l, u in ((0.62, 2.80), (0.24, 2.80)):
        p.tube([(F1 + 0.028, l, u), (F1 + 0.032, l + 0.10, u - 0.30), (F1 + 0.026, l + 0.12, u - 0.60)], 0.007, "rubber", 5, 0)
    # inside: lining, seat, console, levers, screen
    I = "interior"
    p.box((F0 + 0.04, F1 - 0.16), (L0 + 0.05, L1 - 0.05), (1.04, 1.06), I, 0)
    p.box((0.42, 0.90), (0.34, 0.86), (1.06, 1.38), I, 0.03)
    p.box((0.40, 0.92), (0.33, 0.87), (1.38, 1.52), I, 0.045, 2)
    p.prism([(0.36, 1.48), (0.52, 1.48), (0.42, 2.12), (0.30, 2.12)], (0.35, 0.85), I, 0.045, 2)
    p.prism([(0.31, 2.13), (0.41, 2.13), (0.38, 2.34), (0.30, 2.34)], (0.47, 0.73), I, 0.035, 2)
    for l in (0.24, 0.96):
        p.box((0.46, 1.06), (l - 0.055, l + 0.055), (1.50, 1.60), I, 0.02)
        p.cyl((1.00, l, 1.58), (1.03, l, 1.80), 0.011, "steel_worn", 6)
        p.cyl((1.028, l, 1.78), (1.04, l, 1.90), 0.024, "rubber", 8, bevel=0.006)
    p.prism([(1.20, 1.06), (1.46, 1.06), (1.46, 1.78), (1.36, 1.86), (1.26, 1.70)], (0.30, 0.88), I, 0.02)
    p.box((1.30, 1.34), (0.92, 1.03), (1.90, 2.16), "rubber", 0.01)

    cab = node("cab", p.mesh("cab"), chassis, (0, 0, 0))
    node("cab_glass", g.mesh("cab_glass"), cab, (0, 0, 0))
    door = node("cab_door", d.mesh("cab_door", hinge), cab, hinge)
    node("cab_door_glass", dg.mesh("cab_door_glass", hinge), door, hinge, hinge)


# ================================================================ tracks
def build_tracks(chassis):
    # One shoe, shared by all: travel towards -f, outside up; its origin on the pins' line.
    s = part()
    T = "track_steel"
    s.box((-0.093, 0.093), (-0.34, 0.34), (0.035, 0.055), T, 0.005)
    for f in (-0.076, 0.012):
        s.prism([(f - 0.014, 0.05), (f + 0.014, 0.05), (f + 0.008, 0.080), (f - 0.008, 0.080)], (-0.34, 0.34), T, 0)
    for y in (-0.085, 0.085):
        s.box((-0.108, 0.108), (y - 0.02, y + 0.02), (-0.045, 0.036), T, 0.006)
        s.cyl((0.1, y - 0.028, 0), (0.1, y + 0.028, 0), 0.027, "steel_worn", 8)
    for y in (-0.15, 0.15):
        for f in (-0.03, 0.055):
            s.bolt((f, y, 0.054), (0, 0, 1), r=0.013, h=0.011)
    shoe = s.mesh("track_shoe", tile=2.0)

    def wheel(teeth):
        w = part()
        r = 0.285
        if teeth:
            n = 20
            prof = []
            for k in range(n):
                a = 2 * math.pi * k / n
                h = math.pi / n
                for da, rr in ((-0.75 * h, r), (-0.30 * h, r + 0.055), (0.30 * h, r + 0.055), (0.75 * h, r)):
                    prof.append((rr * math.cos(a + da), rr * math.sin(a + da)))
            w.prism(prof, (-0.045, 0.045), T, 0)
        else:
            w.cyl((0, -0.055, 0), (0, 0.055, 0), 0.315, T, 32, bevel=0.012)
            w.cyl((0, -0.12, 0), (0, 0.12, 0), 0.285, T, 28, bevel=0.012)
        w.cyl((0, -0.20, 0), (0, 0.20, 0), 0.20, "paint_black", 20, bevel=0.015)
        return w.mesh("track_sprocket" if teeth else "track_idler")
    sprocket, idler = wheel(True), wheel(False)

    for side, sg in SIDES:
        K = "paint_black"
        y = lambda a, b: mirror(((TRACK_L + a) * sg, (TRACK_L + b) * sg))
        p = part()
        p.prism([(-1.35, 0.30), (1.30, 0.30), (1.30, 0.58), (-1.35, 0.58)], y(-0.22, 0.22), K, 0.018, 2)
        p.box((-1.30, 1.24), y(0.21, 0.235), (0.335, 0.545), K, 0.008)
        # hubs' housings outside, the sprocket's larger (its drive motor), the idler's in the tensioner's fork
        p.prism([(-2.0, 0.28), (-1.84, 0.20), (-1.34, 0.26), (-1.34, 0.60), (-1.84, 0.64), (-2.0, 0.56)], y(0.20, 0.262), K, 0.014)
        p.cyl((-1.68, (TRACK_L + 0.25) * sg, 0.425), (-1.68, (TRACK_L + 0.30) * sg, 0.425), 0.145, K, 22, bevel=0.014)
        p.cyl((1.68, (TRACK_L + 0.16) * sg, 0.425), (1.68, (TRACK_L + 0.27) * sg, 0.425), 0.205, K, 26, bevel=0.016)
        p.box((1.25, 1.62), y(0.17, 0.225), (0.36, 0.52), K, 0.01)
        p.box((1.25, 1.70), y(-0.20, -0.16), (0.36, 0.52), K, 0.008)
        bolts(p, [(f, (TRACK_L + 0.234) * sg, u) for f in (-1.2, -0.72, -0.38, -0.30, 0.02, 0.38, 0.46, 0.82, 1.14) for u in (0.375, 0.505)], (0, sg, 0), r=0.013, h=0.010)
        bolts(p, [(-1.68 + 0.115 * math.cos(w), (TRACK_L + 0.298) * sg, 0.425 + 0.115 * math.sin(w)) for w in (math.pi * k / 4 for k in range(8))], (0, sg, 0), r=0.010, h=0.008)
        for k in range(9):  # bottom rollers
            f = -1.24 + 0.31 * k
            for a, b, r in ((-0.15, -0.055, 0.092), (0.055, 0.15, 0.092), (-0.055, 0.055, 0.075)):
                p.cyl((f, (TRACK_L + a) * sg, 0.225), (f, (TRACK_L + b) * sg, 0.225), r, T, 14, bevel=0.008 if r > 0.08 else 0)
            p.box((f - 0.05, f + 0.05), y(0.155, 0.20), (0.18, 0.31), K, 0.01)
            p.cyl((f, (TRACK_L + 0.19) * sg, 0.225), (f, (TRACK_L + 0.212) * sg, 0.225), 0.034, "steel_worn", 10)
        for f in (-0.62, 0.62):  # carrier rollers
            p.cyl((f, (TRACK_L - 0.13) * sg, 0.655), (f, (TRACK_L + 0.13) * sg, 0.655), 0.062, T, 12, bevel=0.006)
            p.box((f - 0.04, f + 0.04), y(-0.03, 0.03), (0.57, 0.66), K, 0.006)
        frame = node("track_frame_" + side, p.mesh("track_frame_" + side, (0, TRACK_L * sg, 0)), chassis, (0, TRACK_L * sg, 0))
        node("track_sprocket_" + side, sprocket, frame, (-1.68, TRACK_L * sg, 0.425), (0, TRACK_L * sg, 0))
        node("track_idler_" + side, idler, frame, (1.68, TRACK_L * sg, 0.425), (0, TRACK_L * sg, 0))
        for i in range(TRACK_N):
            (f, u), a = TRACK.link(i, TRACK_N)
            ob = node(f"track_shoe_{side}_{i:02d}", shoe, frame, (f, 0, u))
            ob.rotation_euler.x = math.pi - a


# ================================================================ digging boom and chain
def chain_links():
    """Three links, the pattern being: wide cutters, plain, inner cutters, plain. Outside up; they cut towards +f: the chain
    comes home along its lower run, bringing the spoil to the augers, and goes out again over the top."""
    p = CHAIN.length / CHAIN_N
    S = "steel_worn"
    out = []
    for kind in ("wide", "inner", "plain"):
        k = part()
        for y in (-0.165, 0.165):
            for a in (-0.017, 0.017):
                k.prism([(-p / 2 - 0.022, -0.030), (p / 2 + 0.022, -0.030), (p / 2 + 0.032, 0), (p / 2 + 0.022, 0.030), (-p / 2 - 0.022, 0.030), (-p / 2 - 0.032, 0)],
                        (y + a - 0.008, y + a + 0.008), S, 0)
        k.cyl((p / 2, -0.20, 0), (p / 2, 0.20, 0), 0.017, S, 8)
        k.box((-p / 2 + 0.008, p / 2 - 0.008), (-0.215, 0.215), (0.030, 0.050), "track_steel", 0.005)  # the pad that carries the spoil
        ys = {"wide": (0.255,), "inner": (0.095,), "plain": ()}[kind]
        for y in ys:
            for s in (-1, 1):
                c = y * s
                if kind == "wide":  # an arm out past the pad
                    k.box((-0.055, 0.055), mirror((0.17 * s, 0.30 * s)), (0.028, 0.062), S, 0.008)
                # holder, leaning into its travel, and the tooth in it with its hard tip
                k.prism([(-0.070, 0.046), (0.058, 0.046), (0.064, 0.092), (0.030, 0.128), (-0.048, 0.118)], (c - 0.046, c + 0.046), "track_steel", 0.010)
                k.prism([(-0.044, 0.104), (0.050, 0.080), (0.094, 0.150), (0.076, 0.186), (0.010, 0.196), (-0.040, 0.160)], (c - 0.052, c + 0.052), S, 0.013, 2)
                k.prism([(0.060, 0.150), (0.090, 0.136), (0.114, 0.182), (0.074, 0.200)], (c - 0.056, c + 0.056), "aluminium", 0.004)
                k.bolt((-0.058, c, 0.086), (-1, 0, 0.3), r=0.013, h=0.012)
        out.append(k.mesh("chain_link_" + kind, tile=2.0))
    return {"wide": out[0], "inner": out[1], "plain": out[2]}


def build_boom(chassis):
    p = part()
    K = "paint_black"
    # The bar: a box beam between the two runs of the chain, rounded at the nose.
    hub = (HEAD[0] + 0.30, HEAD[2] - 0.043)
    ax = (NOSE[0] - HEAD[0], NOSE[2] - HEAD[2])
    n = math.hypot(*ax)
    d, up = (ax[0] / n, ax[1] / n), (-ax[1] / n, ax[0] / n)
    at = lambda s, h: (HEAD[0] + d[0] * s + up[0] * h, HEAD[2] + d[1] * s + up[1] * h)
    bar = [at(0.16, -0.27), at(n, -0.43)] + [at(n + 0.43 * math.sin(w), -0.43 * math.cos(w)) for w in (math.pi * k / 12 for k in range(1, 12))] + [at(n, 0.43), at(0.16, 0.27)]
    p.prism(bar, (-0.13, 0.13), K, 0.014)
    # wear rails the chain slides on, just under the pins
    for sgn in (1, -1):
        a, b = at(0.42, 0.300 * sgn), at(n - 0.10, 0.435 * sgn)
        p.sweep([a, b], [0.045, 0.045], (-0.12, 0.12), "steel_worn", 0.006)
    for _, s in SIDES:
        y = lambda a, b: mirror((a * s, b * s))
        # side plates: joints, the nose's tensioner cover with its latch, a strip and a box on top
        p.prism([at(0.55, -0.22), at(1.55, -0.30), at(1.55, 0.30), at(0.55, 0.22)], y(0.128, 0.140), K, 0.005)
        p.prism([at(1.58, -0.30), at(2.45, -0.345), at(2.45, 0.345), at(1.58, 0.30)], y(0.128, 0.138), K, 0.005)
        p.prism([at(2.52, -0.26), at(2.88, -0.26), at(2.88, 0.24), at(2.52, 0.24)], y(0.128, 0.152), K, 0.008)
        p.prism([at(2.62, -0.14), at(2.80, -0.14), at(2.80, 0.17), at(2.62, 0.17)], y(0.150, 0.186), K, 0.010)
        p.prism([at(2.76, -0.09), at(2.96, -0.09), at(2.96, 0.0), at(2.76, 0.0)], y(0.150, 0.172), K, 0.008)
        p.cyl((*at(2.71, 0.02)[:1], 0.18 * s, at(2.71, 0.02)[1]), (at(2.71, 0.02)[0], 0.20 * s, at(2.71, 0.02)[1]), 0.035, "steel_worn", 12)
        bolts(p, [(at(a, h)[0], 0.151 * s, at(a, h)[1]) for a in (2.55, 2.85) for h in (-0.225, 0.205)], (0, s, 0), r=0.013)
        bolts(p, [(at(a, h)[0], 0.139 * s, at(a, h)[1]) for a in (0.62, 1.48) for h in (-0.19, 0.19)], (0, s, 0), r=0.014)
        p.cyl((at(1.75, 0.27)[0], 0.165 * s, at(1.75, 0.27)[1]), (at(2.45, 0.32)[0], 0.165 * s, at(2.45, 0.32)[1]), 0.026, K, 10)
        p.prism([at(0.95, 0.12), at(1.24, 0.13), at(1.24, 0.27), at(0.95, 0.26)], y(0.135, 0.215), K, 0.014)
        # the hub arms on the drive shaft, and the lift cylinder's pin
        p.cyl((HEAD[0], 0.415 * s, HEAD[2]), (HEAD[0], 0.515 * s, HEAD[2]), 0.17, K, 22, bevel=0.012)
    pin = (3.05, 1.02)
    p.box((pin[0] - 0.13, pin[0] + 0.13), (-0.20, 0.20), (pin[1] - 0.09, pin[1] + 0.09), K, 0.02)
    p.cyl((pin[0], -0.52, pin[1]), (pin[0], 0.52, pin[1]), 0.036, "steel_worn", 14)
    p.cyl((HEAD[0], -0.52, HEAD[2]), (HEAD[0], 0.52, HEAD[2]), 0.075, "steel_worn", 16)
    boom = node("dig_boom", p.mesh("dig_boom", HEAD), chassis, HEAD)

    def wheel(name, r, teeth):
        w = part()
        if teeth:
            prof = []
            for k in range(teeth):
                a, h = 2 * math.pi * k / teeth, math.pi / teeth
                for da, rr in ((-0.72 * h, r - 0.05), (-0.28 * h, r + 0.012), (0.28 * h, r + 0.012), (0.72 * h, r - 0.05)):
                    prof.append((rr * math.cos(a + da), rr * math.sin(a + da)))
            for l in ((-0.185, -0.145), (0.145, 0.185)):
                w.prism(prof, l, "steel_worn", 0)
            w.cyl((0, -0.21, 0), (0, 0.21, 0), 0.19, K, 20, bevel=0.012)
        else:
            w.cyl((0, -0.118, 0), (0, 0.118, 0), r - 0.034, "steel_worn", 40, bevel=0.008)  # inside the bar's nose, its rim showing
            w.cyl((0, -0.165, 0), (0, 0.165, 0), 0.085, K, 16, bevel=0.01)
        return w.mesh(name)
    teeth = round(2 * math.pi * CHAIN.back[2] / (CHAIN.length / CHAIN_N))
    node("chain_sprocket", wheel("chain_sprocket", CHAIN.back[2], teeth), boom, HEAD, HEAD)
    node("chain_nose_wheel", wheel("chain_nose_wheel", CHAIN.front[2], 0), boom, NOSE, HEAD)
    links = chain_links()
    for i in range(CHAIN_N):
        (f, u), a = CHAIN.link(i, CHAIN_N)
        ob = node(f"chain_link_{i:02d}", links[("wide", "plain", "inner", "plain")[i % PATTERN]], boom, (f, 0, u), HEAD)
        ob.rotation_euler.x = math.pi - a
    return boom


# ================================================================ spoil augers, on their own arm
def build_augers(chassis):
    p = part()
    K = "paint_black"
    A, B = AUGER_ARM, AUGER
    for _, s in SIDES:
        y = lambda a, b: mirror((a * s, b * s))
        p.sweep([(A[0], A[2]), (2.30, 0.66), (B[0] - 0.02, B[2] + 0.22)], [0.13, 0.12, 0.10], y(0.625, 0.675), K, 0.01)
        p.cyl((A[0], 0.585 * s, A[2]), (A[0], 0.70 * s, A[2]), 0.075, K, 16, bevel=0.01)
        # the drive box at the outer end, its motor, and the plate behind the flight
        p.prism([(B[0] - 0.29, B[2] - 0.27), (B[0] + 0.27, B[2] - 0.27), (B[0] + 0.30, B[2] - 0.22), (B[0] + 0.27, B[2] + 0.28), (B[0] - 0.27, B[2] + 0.28), (B[0] - 0.31, B[2] - 0.22)],
                y(0.80, 0.93), K, 0.016, 2)
        p.cyl((B[0], 0.925 * s, B[2]), (B[0], 0.965 * s, B[2]), 0.125, K, 24, bevel=0.012)
        bolts(p, [(B[0] + a, 0.929 * s, B[2] + b) for a in (-0.22, 0.22) for b in (-0.21, 0.225)], (0, s, 0), r=0.014)
        p.prism([(B[0] - 0.29, B[2] - 0.24), (B[0] - 0.265, B[2] - 0.24), (B[0] - 0.215, B[2] + 0.26), (B[0] - 0.24, B[2] + 0.26)], y(0.52, 0.81), K, 0.005)
        p.prism([(B[0] - 0.24, B[2] + 0.235), (B[0] + 0.10, B[2] + 0.255), (B[0] + 0.10, B[2] + 0.278), (B[0] - 0.24, B[2] + 0.26)], y(0.60, 0.81), K, 0.005)
        p.tube([(A[0] + 0.05, 0.70 * s, A[2] + 0.06), (2.15, 0.73 * s, 0.80), (2.50, 0.75 * s, 0.72), (B[0] - 0.08, 0.86 * s, B[2] + 0.36), (B[0] - 0.06, 0.88 * s, B[2] + 0.27)], 0.018, "rubber", 8, 5)
    arm = node("auger_arm", p.mesh("auger_arm", A), chassis, A)
    for side, s in SIDES:
        a = part()
        a.cyl((0, -0.15, 0), (0, 0.15, 0), 0.05, "steel_worn", 14)
        # one and a half turns of flight, throwing the spoil outwards
        import bmesh
        t = bmesh.new()
        n, turns, th = 30, 1.5, 0.008
        rows = []
        for k in range(n + 1):
            w = 2 * math.pi * turns * k / n
            l = (-0.135 + 0.27 * k / n) * s
            rows.append([t.verts.new(P(r * math.cos(w), l + e, r * math.sin(w))) for r, e in ((0.045, -th), (0.21, -th), (0.21, th), (0.045, th))])
        for x, z in zip(rows, rows[1:]):
            for k in range(4):
                t.faces.new((x[k], x[(k + 1) % 4], z[(k + 1) % 4], z[k]))
        t.faces.new(rows[0])
        t.faces.new(list(reversed(rows[-1])))
        a._add(t, "steel_worn")
        c = (B[0], 0.655 * s, B[2])
        node("auger_" + side, a.mesh("auger_" + side), arm, c, A)


# ================================================================ crumber: the arm over the chain and the shoe that cleans the trench
def build_crumber(chassis):
    Y, K = "paint_yellow", "paint_black"
    p = part()
    # The outer sleeve and the plates that carry it down to the drive shaft, clear of the chain on both sides.
    p.sweep([(1.98, 2.02), (2.55, 2.045), (3.05, 2.03), (3.92, 1.93)], [0.36, 0.36, 0.34, 0.33], (-0.19, 0.19), Y, 0.016)
    p.box((3.86, 3.93), (-0.215, 0.215), (1.745, 2.115), Y, 0.012)
    p.box((2.35, 3.20), (-0.13, 0.13), (2.205, 2.245), Y, 0.012)
    p.box((1.98, 2.34), (-0.40, 0.40), (1.88, 2.02), Y, 0.015)
    for _, s in SIDES:
        y = lambda a, b: mirror((a * s, b * s))
        p.prism([(1.80, 1.12), (2.08, 1.10), (2.18, 1.40), (2.40, 1.86), (2.36, 2.03), (1.98, 2.03), (1.86, 1.60)], y(0.385, 0.412), Y, 0.008)
        p.cyl((HEAD[0], 0.375 * s, HEAD[2]), (HEAD[0], 0.42 * s, HEAD[2]), 0.13, Y, 20, bevel=0.008)
        p.prism([(3.14, 1.99), (3.42, 1.96), (3.36, 2.20), (3.23, 2.22)], y(0.305, 0.33), Y, 0.006)  # cylinder eyes
        p.prism([(3.14, 1.99), (3.42, 1.96), (3.36, 2.20), (3.23, 2.22)], y(0.215, 0.24), Y, 0.006)
        p.box((3.17, 3.39), y(0.18, 0.322), (1.93, 2.005), Y, 0.01)
        p.cyl((3.30, 0.205 * s, 2.12), (3.30, 0.345 * s, 2.12), 0.026, "steel_worn", 12)
        for f, u in ((3.56, 1.98), (3.73, 1.96)):
            p.cyl((f, 0.185 * s, u), (f, 0.215 * s, u), 0.034, Y, 14, bevel=0.006)
        bolts(p, [(3.895, 0.214 * s, 1.80), (3.895, 0.214 * s, 2.06)], (0, s, 0), r=0.013)
        p.tube([(2.30, 0.20 * s, 2.12), (2.70, 0.206 * s, 2.10), (3.30, 0.206 * s, 2.075), (3.84, 0.206 * s, 2.02)], 0.012, "rubber", 6, 3)
    boom = node("crumb_boom", p.mesh("crumb_boom", HEAD), chassis, HEAD)

    # The curved inner arm slides in the sleeve.
    a = part()
    arc = [(3.10, 2.02), (3.92, 1.93), (4.35, 1.895), (4.75, 1.835), (5.10, 1.745), (5.42, 1.62), (5.66, 1.49), (5.80, 1.38)]
    a.sweep(arc, [0.26, 0.26, 0.26, 0.262, 0.265, 0.262, 0.245, 0.20], (-0.145, 0.145), Y, 0.014)
    for s in (-1, 1):
        a.prism([(5.62, 1.60), (5.86, 1.46), (5.92, 1.34), (5.80, 1.27), (5.64, 1.34)], mirror((0.115 * s, 0.158 * s)), Y, 0.008)
    a.cyl((SHOE[0], -0.235, SHOE[2]), (SHOE[0], 0.235, SHOE[2]), 0.036, "steel_worn", 14)
    slide = node("crumb_slide", a.mesh("crumb_slide", SLIDE), boom, SLIDE, HEAD)

    # The shoe: two curved plates and the scoop between them.
    h = part()
    outer = [(5.72, 1.555), (5.86, 1.52), (5.95, 1.36), (6.02, 1.12), (6.055, 0.86), (6.02, 0.60), (5.93, 0.37), (5.79, 0.18), (5.60, 0.055), (5.44, 0.025)]
    inner = [(5.60, 1.50), (5.58, 1.40), (5.62, 1.26), (5.70, 1.05), (5.735, 0.84), (5.725, 0.62), (5.68, 0.42), (5.60, 0.25), (5.51, 0.12), (5.44, 0.030)]
    # Plates as strips, the outline being concave.
    import bmesh
    for s in (-1, 1):
        t = bmesh.new()
        rows = [[t.verts.new(P(*q)) for q in ((o[0], l0, o[1]), (o[0], l1, o[1]), (i[0], l1, i[1]), (i[0], l0, i[1]))]
                for o, i in zip(outer, inner) for l0, l1 in (mirror((0.165 * s, 0.20 * s)),)]
        for x, z in zip(rows, rows[1:]):
            for k in range(4):
                t.faces.new((x[k], x[(k + 1) % 4], z[(k + 1) % 4], z[k]))
        t.faces.new(rows[0])
        t.faces.new(list(reversed(rows[-1])))
        h._add(t, K, 0.007)
        bolts(h, [(5.68, 0.20 * s, 1.47), (5.72, 0.20 * s, 1.33), (5.87, 0.20 * s, 1.42), (5.86, 0.20 * s, 0.98), (5.88, 0.20 * s, 0.66), (5.70, 0.20 * s, 0.26)], (0, s, 0), r=0.017)
    mid = [((o[0] * 0.80 + i[0] * 0.20), (o[1] * 0.80 + i[1] * 0.20)) for o, i in zip(outer[2:], inner[2:])]
    h.sweep(mid, [0.03] * len(mid), (-0.168, 0.168), K, 0.004)
    h.box((5.46, 5.60), (-0.204, 0.204), (0.033, 0.077), "steel_worn", 0.008)
    node("crumb_shoe", h.mesh("crumb_shoe", SHOE), slide, SHOE, SLIDE)
    return boom


# ================================================================ hydraulic cylinders: barrel and rod, each aimed at the other's eye
def build_cylinder(name, a, parent_a, pa, b, parent_b, pb, r, barrel):
    """A barrel with its eye at a (on parent_a) and a rod with its eye at b; both modelled pointing forward (f)."""
    K = "paint_black"
    length = (Vector(b) - Vector(a)).length
    c = part()
    c.cyl((0, -0.032, 0), (0, 0.032, 0), r * 1.25, K, 16, bevel=0.006)
    c.cyl((r * 0.8, 0, 0), (barrel, 0, 0), r, K, 16, bevel=0.006)
    c.cyl((barrel - 0.05, 0, 0), (barrel + 0.01, 0, 0), r * 1.16, K, 16, bevel=0.006)
    for f in (r * 2.2, barrel - 0.09):
        c.cyl((f, 0, r * 0.8), (f, 0, r * 1.5), 0.016, "steel_worn", 6)
    c.tube([(r * 2.2, 0, r * 1.45), (r * 2.2 + 0.06, 0, r * 1.6), (barrel - 0.15, 0, r * 1.6), (barrel - 0.09, 0, r * 1.45)], 0.011, "steel_worn", 6, 0)
    rod = part()
    rod.cyl((0, -0.032, 0), (0, 0.032, 0), r * 1.1, "steel_worn", 16, bevel=0.005)
    rod.cyl((-r * 0.7, 0, 0), (-(barrel - 0.06), 0, 0), r * 0.55, "chrome", 14)
    rod.cyl((-r * 0.7, 0, 0), (-r * 1.7, 0, 0), r * 0.75, "steel_worn", 12)
    meshes = c.mesh(name + "_cyl"), rod.mesh(name + "_rod")
    for side, s in SIDES:
        A, B = (a[0], a[1] * s, a[2]), (b[0], b[1] * s, b[2])
        eye_a = node(f"{name}_eye_a_{side}", None, parent_a, A, pa)
        eye_b = node(f"{name}_eye_b_{side}", None, parent_b, B, pb)
        cyl = node(f"{name}_cyl_{side}", meshes[0], parent_a, A, pa)
        r_ = node(f"{name}_rod_{side}", meshes[1], parent_b, B, pb)
        for ob, target, axis in ((cyl, eye_b, "TRACK_NEGATIVE_Y"), (r_, eye_a, "TRACK_Y")):
            k = ob.constraints.new("DAMPED_TRACK")
            k.target, k.track_axis = target, axis
    return length


chassis = build_chassis()
build_cab(chassis)
build_tracks(chassis)
boom = build_boom(chassis)
build_augers(chassis)
crumb = build_crumber(chassis)
build_cylinder("lift", (1.35, 0.46, 0.62), chassis, (0, 0, 0), (3.05, 0.46, 1.02), boom, HEAD, 0.052, 1.06)
build_cylinder("crumb", (1.73, 0.28, 2.50), chassis, (0, 0, 0), (3.30, 0.28, 2.12), crumb, HEAD, 0.040, 1.36)

# ---- what the game needs to move it (glTF extras on the root node; angles in degrees, lengths in metres, the game's axes)
root["pivots"] = "each node's origin; +x left, +y up, +z towards the digging end; turn about x (positive lowers the digging end)"
root["dig_boom_deg"] = [0.0, 50.0]
root["crumb_boom_deg"] = [0.0, 50.0]
root["crumb_slide_m"] = [0.0, 0.45]
root["crumb_shoe_deg"] = [-25.0, 20.0]
root["auger_arm_deg"] = [-25.0, 8.0]
root["cab_door_deg"] = [0.0, 100.0]
root["chain_front"], root["chain_back"] = list(CHAIN.front), list(CHAIN.back)  # z, y, radius of the pins' line
root["chain_links"], root["chain_length"] = CHAIN_N, CHAIN.length
root["track_front"], root["track_back"], root["track_x"] = list(TRACK.front), list(TRACK.back), TRACK_L
root["track_shoes"], root["track_length"] = TRACK_N, TRACK.length

if __name__ == "__main__":
    from finish import finish
    finish(OUT, globals())
