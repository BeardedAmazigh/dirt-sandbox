"""The Sorting Grapple of the Heavy Rock Handler 50T: two open baskets of separate tines, for rubble: what is small falls through.

    blender --background --python SortingGrapple.py        (or, with the bpy module: python SortingGrapple.py [out dir])

writes SortingGrapple.blend, SortingGrapple.glb and SortingGrapple.json, reads the .glb back and stops on any failed check.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from grapple import *

NAME, OPEN, MASS = "SortingGrapple", 58.0, 2900
ARM = spline([(0.45, -0.88, 0.36), (0.78, -0.89, 0.36), (1.08, -1.02, 0.32), (1.30, -1.24, 0.27)], 4)
TINE = spline([(1.24, -1.14, 0.17), (1.44, -1.42, 0.165), (1.50, -1.78, 0.155), (1.36, -2.12, 0.145), (1.03, -2.36, 0.13), (0.62, -2.47, 0.115), (0.24, -2.50, 0.10)], 3)
TIP = (0.07, -2.505)
HALF = 0.95                                          # half the basket's width
TINES = [-HALF + 2 * HALF * k / 8 for k in range(9)]  # l: a gap of 0.17 m between two
GRIP = -1.75


def jaw(p, t, w, at, s):
    side = lambda pts: [(at(f, 0, u)[0], at(f, 0, u)[2]) for f, u in pts]
    line = lambda c: ([(f, u) for f, u, h in c], [h for f, u, h in c])
    # two arms from the hinge to the head beam
    for k in (-1, 1):
        l = 0.53 * k
        p.cyl(at(HINGE[0], l - 0.085, HINGE[1]), at(HINGE[0], l + 0.085, HINGE[1]), 0.205, Y, 26, bevel=0.012)
        p.cyl(at(HINGE[0], l + 0.08 * k, HINGE[1]), at(HINGE[0], l + 0.115 * k, HINGE[1]), 0.125, K, 20, bevel=0.008)
        p.cyl(at(HINGE[0], l + 0.110 * k, HINGE[1]), at(HINGE[0], l + 0.145 * k, HINGE[1]), 0.066, S, 14, bevel=0.006)
        bolts(p, [at(HINGE[0] + 0.098 * math.cos(a), l + 0.115 * k, HINGE[1] + 0.098 * math.sin(a)) for a in (0.5, 1.55, 2.6, 3.65, 4.7, 5.75)], (0, k, 0), r=0.015)
        q, h = line(ARM)
        p.sweep(side(q), h, (l - 0.060, l + 0.060), Y, 0.012)
        for e_ in (1, -1):
            e = edges(ARM, e_, -0.014)
            p.sweep(side(e[4:]), [0.040] * len(e[4:]), (l - 0.088, l + 0.088), Y, 0.007)
        for i in (6, 8):  # bolted name of the arm's doubler
            f, u, _ = ARM[i]
            p.bolt(at(f, l + 0.060 * k, u), (0, k, 0), r=0.024, h=0.02)
    # the head beam across, boxed, with end plates
    f, u, _ = ARM[-1]
    beam = [(f - 0.17, u + 0.06), (f - 0.03, u + 0.19), (f + 0.13, u + 0.05), (f + 0.13, u - 0.10), (f - 0.02, u - 0.12)]
    p.prism(side(beam), (-HALF - 0.03, HALF + 0.03), G_, 0.016)
    bolts(p, [at(f + 0.13, l, u - 0.03) for l in (-0.83, -0.59, -0.36, -0.12, 0.12, 0.36, 0.59, 0.83)], (s, 0, 0), r=0.024, h=0.02)
    # the tines: flat bars on edge, bowed, each its own; the outer two are plates
    q, h = line(TINE)
    n = len(TINE)
    for i, l in enumerate(TINES):
        end = i in (0, 8)
        b = 0.040 if end else 0.026
        t.sweep(side(q), [x * (1.55 if end else 1.0) for x in h], (l - b, l + b), G_, 0.007)
        # its replaceable point
        a, c = Vector(q[-1]), Vector(TIP)
        d = (c - a).normalized()
        m = Vector((-d.y, d.x))
        sec = lambda x, h_, w_: [at(*(lambda v: (v.x, l + y, v.y))(a + d * x + m * z)) for z, y in ((-h_ / 2, -w_), (h_ / 2, -w_), (h_ / 2, w_), (-h_ / 2, w_))]
        w.loft(sec(-0.12, 0.135, b + 0.022), sec((c - a).length, 0.030, b + 0.004), T_, 0.006)
        for k in (-1, 1):
            v = a - d * 0.05
            w.cyl(at(v.x, l + (b + 0.012) * k, v.y), at(v.x, l + (b + 0.030) * k, v.y), 0.022, S, 8)
    # bars that tie them: round ones through the tines, a flat one behind the points
    for i, r in ((6, 0.042), (10, 0.042)):
        f, u, _ = TINE[i]
        t.cyl(at(f, -HALF - 0.055, u), at(f, HALF + 0.055, u), r, G_, 12, bevel=0.006)
        for k in (-1, 1):
            t.cyl(at(f, (HALF + 0.036) * k, u), at(f, (HALF + 0.070) * k, u), r * 1.7, K, 14, bevel=0.006)
    e = edges(TINE, 1, 0.012)
    p.sweep(side(e[14:17]), [0.050] * 3, (-HALF - 0.02, HALF + 0.02), G_, 0.008)
    # wear strips under the outer plates
    for l in (-HALF, HALF):
        e = edges([(f, u, h * 1.55) for f, u, h in TINE], 1, 0.010)
        w.sweep(side(e[5:14]), [0.026] * 9, (l - 0.058, l + 0.058), T_, 0.005)


_B = lambda a, b: hull2(edges(TINE, 1, 0.05)[a:b + 1] + edges(TINE, -1, 0.04)[a:b + 1])
JAW_SOLIDS = [("Arm", hull2(edges(ARM, 1, 0.01)[3:] + edges(ARM, -1, 0.01)[3:]), 0.62)] + [(str(k + 1), _B(a, b), HALF + 0.05) for k, (a, b) in enumerate(((0, 5), (5, 9), (9, 13), (13, 18)))]


def make(parent, c, c_parent):
    return Grapple(NAME, parent, c, c_parent, jaw, OPEN, 0.57, MASS)


if __name__ == "__main__":
    standalone(NAME, make, TIP, GRIP, JAW_SOLIDS, "SORTING GRAPPLE")
