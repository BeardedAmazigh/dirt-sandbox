"""HeavyRockHandler50T.blend, with both its grapples, to the game's kind of model:
python3 export_game.py HeavyRockHandler50T.blend ../../native/assets/models/rockhandler.glb

One node per moving part, its triangles in its own frame (origin: its pivot), flat vertex colours, materials `paint` and
`glass`: the native engine's rig loaders repaint and light it like the other machines. The jaw of each grapple is stored
once: the other one is it turned half round (checked here). (native/src/machines/rock_handler_rig.hpp).
"""
import json
import struct
import sys
import bpy
import numpy as np

SRC, OUT = sys.argv[-2:]
bpy.ops.wm.open_mainfile(filepath=SRC)
# sRGB, as seen; the yellow is found by its hue and takes the fleet's paint.
COLOUR = {
    "paint_yellow": (0.86, 0.62, 0.10), "paint_black": (0.15, 0.15, 0.155), "undercarriage": (0.19, 0.19, 0.195),
    "paint_red": (0.72, 0.11, 0.09), "tool_steel": (0.44, 0.44, 0.45), "marking_white": (0.80, 0.80, 0.78), "steel_worn": (0.40, 0.38, 0.35), "track_steel": (0.27, 0.255, 0.24),
    "grille_black": (0.09, 0.09, 0.095), "rubber": (0.10, 0.10, 0.105), "chrome": (0.78, 0.79, 0.80), "interior": (0.20, 0.20, 0.21),
    "lamp_clear": (0.86, 0.87, 0.84), "lamp_red": (0.62, 0.10, 0.08), "lamp_amber": (0.80, 0.42, 0.08), "glass": (0.2, 0.25, 0.3), "grapple_steel": (0.20, 0.20, 0.205),
    "lamp_warm": (0.90, 0.86, 0.70), "grille_yellow": (0.62, 0.45, 0.09),
}
linear = lambda c: tuple(x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c)
# part: the objects in it, and the one whose origin is the part's own; what is merged is taken at its place on the machine
house = [o.name for o in bpy.data.objects["UpperStructure"].children_recursive if o.type == "MESH"]
arm = {o.name for o in bpy.data.objects["Boom"].children_recursive} | {"Boom", "BoomAssembly"}
house = ["UpperStructure"] + [n for n in house if n not in arm and not n.startswith(("BoomCylinder", "COL_"))]
PARTS = {
    "under": ["Undercarriage", "LeftTrack", "RightTrack"], "house": [n for n in house if "Glass" not in n], "glass": [n for n in house if "Glass" in n],
    "boom": ["Boom"], "stick": ["Stick", "MountLines"], "bucket": ["AttachmentMount"], "hose": ["MountHose_L_01"], "rocker": ["MountRocker"], "link": ["MountLink"],
    "boomCyl": ["BoomCylinder_L"], "boomRod": ["BoomRod_L"], "stickCyl": ["StickCylinder"], "stickRod": ["StickRod"], "bucketCyl": ["MountCylinder"], "bucketRod": ["MountRod"],
    "coupling": ["RockGrapple"], "rotator": ["RockRotator"], "head": ["RockUpperHousing"],
    "rockJaw": ["RockLeftJaw", "RockLeftJawTeeth", "RockLeftJawWear"], "rockCyl": ["RockLeftJawCylinder"], "rockRod": ["RockLeftJawRod"],
    "sortJaw": ["SortingLeftJaw", "SortingLeftJawTines", "SortingLeftJawWear"], "sortCyl": ["SortingLeftJawCylinder"], "sortRod": ["SortingLeftJawRod"],
    "trackShoe": ["LeftShoe_00"], "trackSprocket": ["LeftSprocket"], "trackIdler": ["LeftIdler"], "trackRoller": ["LeftRoller_1"], "trackCarrier": ["LeftCarrier_1"],
}
# What is stored once must fit both its places.
points = lambda n: {tuple(round(c, 3) + 0.0 for c in v.co) for v in bpy.data.objects[n].data.vertices}
near = lambda a, b: all(min((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 + (p[2] - q[2]) ** 2 for q in b) < 1e-5 for p in list(a)[::7])
for n in PARTS["rockJaw"] + PARTS["sortJaw"]:
    assert near({(-x, -y, z) for x, y, z in points(n)}, points(n.replace("Left", "Right"))), n
for a, b in (("RockGrapple", "SortingGrapple"), ("RockRotator", "SortingRotator"), ("RockUpperHousing", "SortingUpperHousing")):
    assert near(points(a), points(b)), a
AT = {"house": "UpperStructure", "glass": "UpperStructure"}
blob, views, accessors, nodes, meshes = b"", [], [], [], []


def accessor(a, ctype, kind, target, **k):
    global blob
    blob += b"\0" * (-len(blob) % 4)
    views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": a.nbytes, "target": target})
    blob += a.tobytes()
    accessors.append({"bufferView": len(views) - 1, "componentType": ctype, "count": len(a), "type": kind, **k})
    return len(accessors) - 1


total = 0
for name, obs in PARTS.items():
    P, C = [], []
    for n in obs:
        ob = bpy.data.objects[n]
        me = ob.data
        if me is None:
            continue  # the joint itself
        me.calc_loop_triangles()
        own = bpy.data.objects[AT.get(name, obs[0])]
        m = own.matrix_world.inverted() @ ob.matrix_world  # none for the part's own object
        v = np.array([tuple(m @ x.co) for x in me.vertices])
        for t in me.loop_triangles:
            col = linear(COLOUR[me.materials[t.material_index].name])
            for i in t.vertices:
                P.append((v[i][0], v[i][2], -v[i][1]))
                C.append(col)
    P, C = np.array(P, np.float32), np.round(np.array(C) * 65535).astype(np.uint16)
    key = np.concatenate([np.round(P, 5), C.astype(np.float32)], 1)
    _, first, index = np.unique(key, axis=0, return_index=True, return_inverse=True)
    total += len(P) // 3
    P, C = P[first], np.concatenate([C[first], np.full((len(first), 1), 65535, np.uint16)], 1)
    print(f"{name:14s} {len(index) // 3:6d} triangles  {np.round(P.min(0), 2)} to {np.round(P.max(0), 2)}")
    prim = {"attributes": {"POSITION": accessor(P, 5126, "VEC3", 34962, min=P.min(0).tolist(), max=P.max(0).tolist()),
                           "COLOR_0": accessor(C, 5123, "VEC4", 34962, normalized=True)},
            "indices": accessor(index.astype(np.uint32).ravel(), 5125, "SCALAR", 34963), "material": int(name == "glass")}
    meshes.append({"name": name, "primitives": [prim]})
    nodes.append({"name": name, "mesh": len(meshes) - 1})
blob += b"\0" * (-len(blob) % 4)
doc = {"asset": {"version": "2.0", "generator": "art/HeavyRockHandler50T/export_game.py"}, "scene": 0, "scenes": [{"nodes": list(range(len(nodes)))}],
       "nodes": nodes, "meshes": meshes, "materials": [{"name": "paint"}, {"name": "glass"}], "accessors": accessors, "bufferViews": views,
       "buffers": [{"byteLength": len(blob)}]}
j = json.dumps(doc, separators=(",", ":")).encode()
j += b" " * (-len(j) % 4)
with open(OUT, "wb") as f:
    f.write(struct.pack("<III", 0x46546C67, 2, 28 + len(j) + len(blob)) + struct.pack("<II", len(j), 0x4E4F534A) + j + struct.pack("<II", len(blob), 0x004E4942) + blob)
print("triangles stored", total, "bytes", 28 + len(j) + len(blob))
