"""Reads trencher.glb back and checks it against the .blend:  python check_glb.py <dir>"""
import json
import struct
import sys
import bpy
from mathutils import Matrix
d = sys.argv[1]
b = open(d + "/trencher.glb", "rb").read()
j = json.loads(b[20:20 + struct.unpack("<I", b[12:16])[0]])
print("nodes", len(j["nodes"]), "meshes", len(j["meshes"]), "materials", len(j["materials"]), "images", len(j["images"]))
print("clips", [(a["name"], len(a["channels"])) for a in j["animations"]])
used = sorted({m.get("name") for m in j["materials"]})
print(used, "extensions", j.get("extensionsUsed"))
root = next(n for n in j["nodes"] if n["name"] == "trencher")
print("extras", root["extras"])
bpy.ops.wm.open_mainfile(filepath=d + "/trencher.blend")
bpy.context.view_layer.update()
dg = bpy.context.evaluated_depsgraph_get()
want = {o.name: o.evaluated_get(dg).matrix_world.copy() for o in bpy.data.objects}
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=d + "/trencher.glb")
for o in bpy.data.objects:
    if o.animation_data:
        for t in o.animation_data.nla_tracks:
            t.mute = True
        o.animation_data.action = None
worst, bad = 0, []
nodes = {n["name"]: i for i, n in enumerate(j["nodes"])}
par = {c: i for i, n in enumerate(j["nodes"]) for c in n.get("children", [])}
from mathutils import Quaternion, Vector
def local(n):
    t, r, s = n.get("translation", (0, 0, 0)), n.get("rotation", (0, 0, 0, 1)), n.get("scale", (1, 1, 1))
    return Matrix.LocRotScale(Vector(t), Quaternion((r[3], r[0], r[1], r[2])), Vector(s))
def world(i):
    m = local(j["nodes"][i])
    while i in par:
        i = par[i]
        m = local(j["nodes"][i]) @ m
    return m
Z = Matrix(((1, 0, 0, 0), (0, 0, 1, 0), (0, -1, 0, 0), (0, 0, 0, 1)))  # Blender's axes to glTF's
for name, m in want.items():
    g = world(nodes[name])
    e = max(abs(a - c) for r1, r2 in zip(Z @ m @ Z.inverted(), g) for a, c in zip(r1, r2))
    worst = max(worst, e)
    if e > 1e-3:
        bad.append((name, round(e, 3)))
print("placed as in the .blend: worst difference", round(worst, 5), bad[:8])
assert not bad

# The belts' clips loop: each link ends its clip where the one a pattern on stands at rest.
binary = b[20 + struct.unpack("<I", b[12:16])[0] + 8:]
def vecs(acc, n):
    a = j["accessors"][acc]
    v = j["bufferViews"][a["bufferView"]]
    o = v.get("byteOffset", 0) + a.get("byteOffset", 0)
    f = struct.unpack_from(f"<{a['count'] * n}f", binary, o)
    return [f[i:i + n] for i in range(0, len(f), n)]
for clip, prefix, count, shift in (("chain_run", "chain_link_", 56, -4), ("tracks_forward", "track_shoe_L_", 46, 4)):
    an = next(a for a in j["animations"] if a["name"] == clip)
    off = 0
    for c in an["channels"]:
        name = j["nodes"][c["target"]["node"]]["name"]
        if name.startswith(prefix) and c["target"]["path"] == "translation":
            i = int(name[len(prefix):])
            k = vecs(an["samplers"][c["sampler"]]["output"], 3)
            rest = lambda n: j["nodes"][nodes[f"{prefix}{n % count:02d}"]]["translation"]
            off = max(off, max(abs(p - q) for p, q in zip(k[0], rest(i))), max(abs(p - q) for p, q in zip(k[-1], rest(i + shift))))
    print(clip, "loops; worst gap", round(off, 5))
    assert off < 1e-3

# In lower_boom each cylinder and its rod stay in line, pointing at each other's eye, to the end.
an = next(a for a in j["animations"] if a["name"] == "lower_boom")
final = {}
for c in an["channels"]:
    if c["target"]["path"] == "rotation":
        final[c["target"]["node"]] = vecs(an["samplers"][c["sampler"]]["output"], 4)[-1]
for i, q in final.items():
    j["nodes"][i]["rotation"] = q
gap = 0
for n in ("lift", "crumb"):
    for s in "LR":
        A, B = world(nodes[f"{n}_cyl_{s}"]), world(nodes[f"{n}_rod_{s}"])
        d = (B.translation - A.translation).normalized()
        for m in (A, B):
            gap = max(gap, (m.to_3x3() @ Vector((0, 0, 1)) - d).length)
print("lower_boom: channels", len(an["channels"]), "cylinders off their line by", round(gap, 5))
assert gap < 0.01
