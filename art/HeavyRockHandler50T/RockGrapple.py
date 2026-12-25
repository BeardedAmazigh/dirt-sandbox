"""The Rock Grapple of the Heavy Rock Handler 50T: two heavy jaws of three box-section claws for single boulders.

    blender --background --python RockGrapple.py        (or, with the bpy module: python RockGrapple.py [out dir])

writes RockGrapple.blend, RockGrapple.glb and RockGrapple.json, reads the .glb back and stops on any failed check.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from grapple import *

NAME, OPEN, MASS = "RockGrapple", 55.0, 3600
CLAW = spline([(0.45, -0.88, 0.40), (0.80, -0.915, 0.47), (1.14, -1.20, 0.47), (1.30, -1.68, 0.43), (1.21, -2.16, 0.36), (0.93, -2.52, 0.28), (0.62, -2.73, 0.21)], 3)
TIP = (0.07, -2.90)
CLAWS = (-0.53, 0.0, 0.53)   # l of the three
GRIP = -1.85
HW = 0.062                   # half a claw's thickness


def jaw(p, t, w, at, s):
    side = lambda pts: [(at(f, 0, u)[0], at(f, 0, u)[2]) for f, u in pts]
    n = len(CLAW)
    line = [(f, u) for f, u, h in CLAW]
    hs = [h for f, u, h in CLAW]
    out, inn = (1, -1)  # edges(): +1 is the outside of the bow for a line that runs down on the forward side
    for l in CLAWS:
        a0 = 0 if l else 5   # the middle claw starts at the first cross member
        L = (l - HW, l + HW)
        if l:
            p.cyl(at(HINGE[0], l - 0.085, HINGE[1]), at(HINGE[0], l + 0.0845, HINGE[1]), 0.225, Y, 26, bevel=0.012)
            k = 1 if l > 0 else -1
            p.cyl(at(HINGE[0], l + 0.08 * k, HINGE[1]), at(HINGE[0], l + 0.115 * k, HINGE[1]), 0.135, K, 20, bevel=0.008)
            p.cyl(at(HINGE[0], l + 0.110 * k, HINGE[1]), at(HINGE[0], l + 0.150 * k, HINGE[1]), 0.070, S, 14, bevel=0.006)
            bolts(p, [at(HINGE[0] + 0.105 * math.cos(a), l + 0.115 * k, HINGE[1] + 0.105 * math.sin(a)) for a in (0.5, 1.55, 2.6, 3.65, 4.7, 5.75)], (0, k, 0), r=0.016)
            p.sweep(side(line[0:8]), hs[0:8], L, Y, 0.012)              # the yellow shoulder
            e = [(f, u) for f, u, h in CLAW[7:]]
            p.sweep(side(e), hs[7:], L, G_, 0.012)
            # a doubler outside, over the joint of the two, bolted
            m = CLAW[5:14]
            p.sweep(side([(f, u) for f, u, h in m]), [h * 0.56 for f, u, h in m], tuple(sorted((l + k * (HW - 0.004), l + k * (HW + 0.022)))), G_, 0.007)
            for i in (6, 8, 10, 12):
                f, u, h = CLAW[i]
                p.bolt(at(f, l + k * (HW + 0.022), u), (0, k, 0), r=0.026, h=0.02)
        else:
            p.sweep(side(line[a0:]), hs[a0:], L, G_, 0.012)
        # flanges: thick plates round the outside and along the grip side of each claw
        for q, z, m in ((out, 0.0, Y if l else G_), (inn, 0.0, G_)):
            e = edges(CLAW, q, -0.018)
            lo = max(a0, 3)
            if q == out and l:
                p.sweep(side(e[lo:8]), [0.050] * (8 - lo), (l - HW - 0.032, l + HW + 0.032), Y, 0.008)
                p.sweep(side(e[7:n - 1]), [0.050] * (n - 8), (l - HW - 0.032, l + HW + 0.032), G_, 0.008)
            else:
                p.sweep(side(e[lo:n - 1]), [0.044] * (n - 1 - lo), (l - HW - 0.022, l + HW + 0.022), m, 0.008)
        # the tooth: an adapter welded to the claw's end, the replaceable point pinned on it
        a, b = CLAW[-2], CLAW[-1]
        d = Vector((TIP[0] - b[0], TIP[1] - b[1])).normalized()
        nn = Vector((-d.y, d.x))
        sec = lambda x, h, w_, bow=0.0: [at(*(lambda v: (v.x, l + y, v.y))(Vector((b[0], b[1])) + d * x + nn * (z + bow))) for z, y in ((-h / 2, -w_), (h / 2, -w_), (h / 2, w_), (-h / 2, w_))]
        L_ = math.hypot(TIP[0] - b[0], TIP[1] - b[1])
        p.loft(sec(-0.10, 0.235, 0.088), sec(0.13, 0.185, 0.082), K, 0.010)
        t.loft(sec(0.115, 0.215, 0.102), sec(0.30, 0.165, 0.094), T_, 0.010)
        t.loft(sec(0.298, 0.163, 0.092), sec(L_, 0.030, 0.052), T_, 0.006)
        for k in (-1, 1):
            c = Vector((b[0], b[1])) + d * 0.20
            t.cyl(at(c.x, l + 0.095 * k, c.y), at(c.x, l + 0.112 * k, c.y), 0.036, S, 10, bevel=0.004)
        # gripping lugs on the inside, hardened, bolted on
        e = edges(CLAW, inn, 0.012)
        for i in range(8, n - 2, 2):
            f, u = e[i]
            g = Vector((e[i + 1][0] - e[i - 1][0], e[i + 1][1] - e[i - 1][1])).normalized()
            m = Vector((g.y, -g.x)) if Vector((g.y, -g.x)).dot(Vector((-f, GRIP - u))) > 0 else Vector((-g.y, g.x))
            q = lambda a_, b_: (lambda v: (v.x, v.y))(Vector((f, u)) + g * a_ + m * b_)
            w.prism(side([q(-0.065, -0.02), q(0.065, -0.02), q(0.042, 0.030), q(-0.042, 0.030)]), (l - 0.060, l + 0.060), T_, 0.006)
    # cross members: box beams through the claws, and the back plates between them
    E = (CLAWS[0] - 0.02, CLAWS[2] + 0.02)
    for i, h, d_ in ((5, 0.17, 0.30), (10, 0.13, 0.20), (14, 0.11, 0.16)):
        f, u, _ = CLAW[i]
        a, b = CLAW[i - 1], CLAW[i + 1]
        g = Vector((b[0] - a[0], b[1] - a[1])).normalized()
        m = Vector((-g.y, g.x))
        o = Vector((f, u)) + (m * 0.02 if m.dot(Vector((f, u - GRIP))) > 0 else m * -0.02)
        pts = [o + g * x * h / 2 + m * y * d_ / 2 for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        p.prism(side([(v.x, v.y) for v in pts]), E, G_, 0.014)
    e = edges(CLAW, out, -0.075)
    p.sweep(side(e[5:9]), [0.036] * 4, E, G_, 0)
    e = edges(CLAW, out, -0.066)
    p.sweep(side(e[12:16]), [0.030] * 4, E, G_, 0)


JAW_SOLIDS = [(str(k + 1), hull2(edges(CLAW, 1, 0.01)[a:b + 1] + edges(CLAW, -1, 0.01)[a:b + 1]) , 0.63) for k, (a, b) in enumerate(((2, 6), (6, 10), (10, 14), (14, 18)))]
JAW_SOLIDS.append(("Teeth", [(CLAW[-1][0], CLAW[-1][1] - 0.12), (CLAW[-1][0], CLAW[-1][1] + 0.12), TIP], 0.60))


def make(parent, c, c_parent):
    return Grapple(NAME, parent, c, c_parent, jaw, OPEN, 0.58, MASS)


if __name__ == "__main__":
    standalone(NAME, make, TIP, GRIP, JAW_SOLIDS, "ROCK GRAPPLE")
