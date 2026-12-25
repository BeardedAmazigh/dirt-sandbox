"""The delivered files, opened one by one: python3 validate.py [folder]

Every .blend: its moving parts turn about their own pivots. Every .glb, through Blender's importer: hierarchy and materials. Then each
grapple's .glb is hung on the machine's .glb by its AttachmentMount, opened, closed and turned.
"""
import json
import math
import os
import sys
import bpy
from mathutils import Matrix, Vector

D = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(__file__))
F = {n: json.load(open(os.path.join(D, n + ".json"))) for n in ("HeavyRockHandler50T", "RockGrapple", "SortingGrapple")}


class Objects:
    """bpy.data.objects of the file now open (the collection itself does not outlive a load)."""
    __getitem__ = lambda s, n: bpy.data.objects[n]
    __iter__ = lambda s: iter(bpy.data.objects)
    __contains__ = lambda s, n: n in bpy.data.objects


ob = Objects()
B = lambda p: Vector((p[0], -p[2], p[1]))   # the game's axes to Blender's
at = lambda n: ob[n].matrix_world.translation.copy()


def upd():
    bpy.context.view_layer.update()
    return bpy.context.evaluated_depsgraph_get()


def lowest(names):
    dg = upd()
    return min((ob[n].evaluated_get(dg).matrix_world @ v.co).z for n in names for v in ob[n].data.vertices)


def work(prefix, meta, where):
    """Opens, closes and turns a grapple; the opening is measured between the teeth themselves."""
    j, n = meta["jaws"], meta["nodes"]
    teeth = [next(c for c in ob[n[k]].children if c.name.startswith(n[k] + ("Teeth" if prefix == "Rock" else "Wear"))) for k in ("left_jaw", "right_jaw")]
    got = {}
    for o in ob:  # what plays or hides nothing of the pose set here
        if o.animation_data and o.name.startswith((prefix, "Rock")):
            o.animation_data_clear()
    for a in (0, j["open_deg"]):
        for k, s in (("left_jaw", -1), ("right_jaw", 1)):
            ob[n[k]].rotation_mode = "XYZ"
            ob[n[k]].rotation_euler = (s * math.radians(a), 0, 0)
        dg = upd()
        inv = ob[n["housing"]].evaluated_get(dg).matrix_world.inverted()
        low = [min((inv @ t.evaluated_get(dg).matrix_world @ v.co).z for v in t.data.vertices) for t in teeth]
        tips = [[(inv @ t.evaluated_get(dg).matrix_world @ v.co) for v in t.data.vertices] for t in teeth]
        got[a] = round(min(p.y for p in tips[1]) - max(p.y for p in tips[0]) if a else 0.0, 2)
        assert abs(low[0] - low[1]) < 1e-3, (prefix, low)     # the two sides alike
    r = ob[n["rotator"]]
    r.rotation_mode = "XYZ"
    p = at(n["rotator"])
    for t in range(0, 361, 60):
        r.rotation_euler.z = math.radians(t)
        upd()
        assert (at(n["rotator"]) - p).length < 1e-6
        d = at(n["left_jaw"]) - p
        assert abs(math.hypot(d.x, d.y) - abs(j["left_at"][2])) < 1e-3
    print(f"  {where}: jaws 0 to {j['open_deg']} deg, {abs(got[j['open_deg']])} m clear between the open jaws' points; a full turn on one axis")


for n, m in F.items():
    bpy.ops.wm.open_mainfile(filepath=os.path.join(D, n + ".blend"))
    upd()
    print(n + ".blend:", len([o for o in ob if o.type == "MESH"]), "meshes, collections", sorted(c.name for c in bpy.data.collections), "images packed:", all(i.packed_file for i in bpy.data.images if i.type == "IMAGE"))
    if n.startswith("Heavy"):
        for k, name in (("swing", "UpperStructure"), ("boomFoot", "Boom"), ("boomStick", "Stick"), ("bucket", "AttachmentMount"), ("rocker", "MountRocker"), ("linkB", "MountLink")):
            assert (at(name) - B(m["pivots"][k])).length < 1e-3, (name, at(name))
        for g in ("RockGrapple", "SortingGrapple"):
            assert (at(g) - B(m["pivots"]["coupling"])).length < 1e-3
        assert abs(lowest([o.name for o in ob if "Shoe_" in o.name])) < 0.02
    else:
        for k, node in (("left_at", "left_jaw"), ("right_at", "right_jaw")):
            assert (at(m["nodes"][node]) - B(m["jaws"][k])).length < 1e-3
        work(n[:-7], m, n + ".blend")
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=os.path.join(D, n + ".glb"))
    got = {x.name for x in bpy.data.materials if x.users}
    assert set(m["materials"]) <= got, set(m["materials"]) - got
    need = [v for v in m["nodes"].values() if isinstance(v, str)]
    assert all(v in ob for v in need), [v for v in need if v not in ob]
    print(n + ".glb:", len([o for o in ob if o.type == "MESH"]), "meshes,", len(got), "materials, clips", sorted({a.name.split("_")[0] for a in bpy.data.actions})[:3], "... hierarchy whole")
for g in ("RockGrapple", "SortingGrapple"):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=os.path.join(D, "HeavyRockHandler50T.glb"))
    for o in [ob["RockGrapple"]] + list(ob["RockGrapple"].children_recursive):
        bpy.data.objects.remove(o)   # the mount as it is, bare
    bpy.ops.import_scene.gltf(filepath=os.path.join(D, g + ".glb"))
    ob[g].parent = ob["AttachmentMount"]
    ob[g].matrix_parent_inverse = Matrix()
    ob[g].location = B(F["HeavyRockHandler50T"]["mount"]["couplingLocal"])
    upd()
    assert (at(g) - B(F["HeavyRockHandler50T"]["pivots"]["coupling"])).length < 1e-3
    work(g[:-7], F[g], f"{g}.glb on HeavyRockHandler50T.glb")
print("all files good")
