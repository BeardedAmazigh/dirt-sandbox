"""Animations, checks and export for build_trencher.py."""
import json
import math
import os
import bpy
from mathutils import Vector


def _action(ob, clip, path, keys):
    """Linear keys [(frame, vector)...] on an NLA track named `clip`: glTF makes one animation of each name."""
    ob.animation_data_create()
    ad = ob.animation_data
    track = next((t for t in ad.nla_tracks if t.name == clip), None)
    if ad.action is None:
        ad.action = bpy.data.actions.new(f"{clip}:{ob.name}")
    for fr, v in keys:
        setattr(ob, path, v)
        ob.keyframe_insert(path, frame=fr)
    return track


def _stash(ob, clip):
    ad = ob.animation_data
    act = ad.action
    for layer in act.layers:
        for strip in layer.strips:
            for bag in strip.channelbags:
                for fc in bag.fcurves:
                    for k in fc.keyframe_points:
                        k.interpolation = "LINEAR"
    t = ad.nla_tracks.new()
    t.name = clip
    t.strips.new(clip, 0, act)
    ad.action = None


def animate(g):
    P, HEAD = g["P"], g["HEAD"]
    ob = bpy.data.objects
    def belt(clip, loop, n, period, frames, names, origin):  # period: links in the clip, along the loop (over the top towards the back)
        for i in range(n):
            o = ob[names(i)]
            loc0, rot0 = o.location.copy(), o.rotation_euler.copy()
            locs, rots, last = [], [], None
            for fr in range(0, frames + 1, 2):
                (f, u), a = loop.link(i, n, period * fr / frames)
                r = math.pi - a
                if last is not None:
                    r += round((last - r) / (2 * math.pi)) * 2 * math.pi
                last = r
                locs.append((fr, P(f, 0, u) - origin))
                rots.append((fr, (r, 0, 0)))
            _action(o, clip, "location", locs)
            _action(o, clip, "rotation_euler", rots)
            _stash(o, clip)
            o.location, o.rotation_euler = loc0, rot0
    def turn(clip, o, keys, path="rotation_euler"):
        v0 = getattr(o, path).copy()
        _action(o, clip, path, keys)
        _stash(o, clip)
        setattr(o, path, v0)
    C, T, N, TN = g["CHAIN"], g["TRACK"], g["CHAIN_N"], g["TRACK_N"]
    # The chain over one repeat of its teeth, the tracks over four shoes: they loop without a jump.
    belt("chain_run", C, N, -g["PATTERN"], 12, lambda i: f"chain_link_{i:02d}", P(*HEAD))
    step = C.length / N * g["PATTERN"]
    turn("chain_run", ob["chain_sprocket"], [(0, (0, 0, 0)), (12, (step / C.back[2], 0, 0))])
    turn("chain_run", ob["chain_nose_wheel"], [(0, (0, 0, 0)), (12, (step / C.front[2], 0, 0))])
    for s, sg in g["SIDES"]:
        turn("chain_run", ob["auger_" + s], [(0, (0, 0, 0)), (12, (-2 * math.pi / 2, 0, 0)), (24, (-2 * math.pi, 0, 0))][:2])
        belt("tracks_forward", T, TN, 4, 24, lambda i: f"track_shoe_{s}_{i:02d}", Vector((0, 0, 0)))
        a = 4 * T.length / TN / T.back[2]
        for w in ("track_sprocket_", "track_idler_"):
            turn("tracks_forward", ob[w + s], [(0, (0, 0, 0)), (24, (-a, 0, 0))])
    down = g["DIG_DOWN"]
    # The cylinders' aim (constraints in the .blend) written into the clip, for viewers that know nothing of them.
    aim = {f"{n}_{k}_{s}": [] for n in ("lift", "crumb") for k in ("cyl", "rod") for s, _ in g["SIDES"]}
    for fr in range(0, 73, 6):
        for n in ("dig_boom", "crumb_boom"):
            ob[n].rotation_euler.x = down * (0.5 - 0.5 * math.cos(math.pi * fr / 72))
        bpy.context.view_layer.update()
        dg = bpy.context.evaluated_depsgraph_get()
        for n, keys in aim.items():
            e = ob[n].evaluated_get(dg)
            m = e.parent.matrix_world.inverted() @ e.matrix_world
            keys.append((fr, tuple(m.to_euler("XYZ"))))
    for n in ("dig_boom", "crumb_boom"):
        ob[n].rotation_euler.x = 0
    for n, keys in aim.items():
        turn("lower_boom", ob[n], keys)
    for name in ("dig_boom", "crumb_boom"):
        turn("lower_boom", ob[name], [(fr, (down * (0.5 - 0.5 * math.cos(math.pi * fr / 72)), 0, 0)) for fr in range(0, 73, 6)])


def world_points(ob, dg):
    me = ob.evaluated_get(dg).data
    m = ob.matrix_world
    return [m @ v.co for v in me.vertices]


def coplanar(me):
    """Pairs of faces lying in the same plane, facing the same way and overlapping, in two materials: they flicker in the game."""
    by = {}
    for p in me.polygons:
        if p.area < 4e-4:
            continue
        n = p.normal
        key = tuple(round(v, 2) for v in n) + (round(n.dot(p.center), 3),)
        by.setdefault(key, []).append(p)
    out = []
    for key, ps in by.items():
        ax = max(range(3), key=lambda a: abs(key[a]))
        ij = [a for a in range(3) if a != ax]
        def poly(p):
            return [(me.vertices[v].co[ij[0]], me.vertices[v].co[ij[1]]) for v in p.vertices]
        q = [(p, poly(p)) for p in ps]
        for i, (a, pa) in enumerate(q):
            for b, pb in q[i + 1:]:
                if a.material_index == b.material_index:
                    continue
                if any(max(u[k] for u in x) <= min(u[k] for u in y) + 2e-3 for k in (0, 1) for x, y in ((pa, pb), (pb, pa))):
                    continue
                # does the middle of one, or a corner drawn slightly in, lie inside the other?
                def inside(pt, poly_):
                    s = 0
                    for (x0, y0), (x1, y1) in zip(poly_, poly_[1:] + poly_[:1]):
                        if (y0 > pt[1]) != (y1 > pt[1]) and pt[0] < (x1 - x0) * (pt[1] - y0) / (y1 - y0) + x0:
                            s += 1
                    return s % 2 == 1
                for x, y in ((pa, pb), (pb, pa)):
                    c = (sum(u[0] for u in x) / len(x), sum(u[1] for u in x) / len(x))
                    if any(inside((u[0] * f + c[0] * (1 - f), u[1] * f + c[1] * (1 - f)), y) for u in x for f in (0.0, 0.5, 0.95)):
                        out.append((round(a.center.x, 2), round(-a.center.y, 2), round(a.center.z, 2)))
                        break
    return out


def check(g):
    """What must hold for the parts to work together; raises if not."""
    ob, sc = bpy.data.objects, bpy.context.scene
    report = {}
    def pose(deg):
        for n in ("dig_boom", "crumb_boom"):
            ob[n].rotation_euler.x = math.radians(deg)
        bpy.context.view_layer.update()
        return bpy.context.evaluated_depsgraph_get()
    dg = pose(0)
    lo = [1e9] * 3
    hi = [-1e9] * 3
    for o in ob:
        if o.type == "MESH":
            for p in world_points(o, dg):
                for k in range(3):
                    lo[k], hi[k] = min(lo[k], p[k]), max(hi[k], p[k])
    report["size_m"] = {"length": round(hi[1] - lo[1], 2), "width": round(hi[0] - lo[0], 2), "height": round(hi[2] - lo[2], 2), "lowest": round(lo[2], 3)}
    assert abs(lo[2]) < 0.03, f"not standing on the ground: {lo[2]}"
    for name, barrel in (("lift", 1.06), ("crumb", 1.36)):
        d = []
        for deg in range(0, 51, 5):
            pose(deg)
            a, b = ob[name + "_eye_a_L"].matrix_world.translation, ob[name + "_eye_b_L"].matrix_world.translation
            d.append((b - a).length)
        report[name + "_cylinder_m"] = [round(min(d), 3), round(max(d), 3)]
        assert min(d) > barrel + 0.05, f"{name}: closed length {min(d):.2f} shorter than the barrel"
        assert max(d) < 2 * barrel - 0.09, f"{name}: rod leaves the barrel at {max(d):.2f}"
    dg = pose(50)
    report["trench_depth_m"] = round(-min(p.z for i in range(g["CHAIN_N"]) for p in world_points(ob[f"chain_link_{i:02d}"], dg)), 2)
    pose(0)
    ms = {}
    drawn = 0
    for o in ob:
        if o.type == "MESH":
            t = sum(len(p.vertices) - 2 for p in o.data.polygons)
            ms[o.data.name] = t
            drawn += t
    report["triangles_drawn"], report["triangles_stored"] = drawn, sum(ms.values())
    report["largest_meshes"] = dict(sorted(ms.items(), key=lambda x: -x[1])[:8])
    flicker = {me.name: coplanar(me) for me in {o.data for o in ob if o.type == "MESH"}}
    report["coplanar_faces (l, f, u from the pivot)"] = {k: v[:12] for k, v in flicker.items() if v}
    report["objects"], report["meshes"], report["materials"] = len(ob), len(ms), len(bpy.data.materials)
    return report


def finish(out, g):
    os.makedirs(out, exist_ok=True)
    sc = bpy.context.scene
    sc.render.fps = 24
    rep = check(g)
    animate(g)
    sc.frame_start, sc.frame_end = 0, 72
    sc.frame_set(0)
    for o in bpy.data.objects:  # the clips play on demand, not all at once
        if o.animation_data:
            for t in o.animation_data.nla_tracks:
                t.mute = True
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out, "trencher.blend"), compress=True)
    for o in bpy.data.objects:
        if o.animation_data:
            for t in o.animation_data.nla_tracks:
                t.mute = False
    bpy.ops.export_scene.gltf(filepath=os.path.join(out, "trencher.glb"), export_format="GLB", export_extras=True, export_yup=True,
                              export_animation_mode="NLA_TRACKS", export_image_format="JPEG", export_image_quality=88, export_apply=False,
                              export_force_sampling=False, export_optimize_animation_size=True)
    rep["glb_mb"] = round(os.path.getsize(os.path.join(out, "trencher.glb")) / 1e6, 2)
    rep["blend_mb"] = round(os.path.getsize(os.path.join(out, "trencher.blend")) / 1e6, 2)
    print(json.dumps(rep, indent=1))
