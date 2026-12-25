"""Walker_MkII.blend to the game's kind of model: python3 export_game.py Walker_MkII.blend ../../native/assets/models/walker2.glb

As art/HeavyRockHandler50T/export_game.py: one node per moving part, its triangles in its own frame (origin: its pivot), flat
vertex colours, materials `paint` and `glass`. What the walker had keeps the very colours it had. A track module is stored once:
the game turns it round for the right side. (native/src/machines/walker2_rig.hpp)
"""
import json
import struct
import sys
import bpy
import numpy as np

SRC, OUT = sys.argv[-2:]
bpy.ops.wm.open_mainfile(filepath=SRC)
COLOUR = {  # sRGB, as seen; the yellow is found by its hue and takes the fleet's paint
    "paint_yellow": (0.86, 0.62, 0.10), "paint_black": (0.15, 0.15, 0.155), "undercarriage": (0.19, 0.19, 0.195), "steel_worn": (0.40, 0.38, 0.35),
    "track_steel": (0.27, 0.255, 0.24), "rubber": (0.10, 0.10, 0.105), "chrome": (0.78, 0.79, 0.80), "interior": (0.20, 0.20, 0.21),
    "lamp_red": (0.62, 0.10, 0.08), "lamp_warm": (0.90, 0.86, 0.70), "glass": (0.2, 0.25, 0.3), "grapple_steel": (0.20, 0.20, 0.205),
}
linear = lambda c: tuple(x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c)
PARTS = {
    "base": ["MainChassis"], "chassis": ["ChassisFrame"], "house": ["UpperBody", "EngineCompartment", "OperatorCabin"], "cab": ["CabinSill", "CabinInterior"], "glass": ["CabinGlass"],
    "boom": ["Boom"], "stick": ["Stick"], "bucket": ["Bucket"], "rocker": ["BucketRocker"], "hlink": ["BucketLink"],
    "cylBoomA": ["BoomCylinder_L"], "cylBoomB": ["BoomCylinder_R"], "cylStickA": ["StickCylinder_L"], "cylStickB": ["StickCylinder_R"], "cylBucketA": ["BucketCylinder_L"], "cylBucketB": ["BucketCylinder_R"],
    "trackFrame": ["FrontLeft_TrackFrame"], "arm": ["FrontLeft_SuspensionArm"], "spring": ["FrontLeft_Spring"], "damper": ["FrontLeft_HydraulicDamper"], "damperRod": ["FrontLeft_DamperRod"],
    "trackSprocket": ["FrontLeft_DriveSprocket"], "trackIdler": ["FrontLeft_Idler"], "trackRoller": ["FrontLeft_Roller_1"], "trackCarrier": ["FrontLeft_Carrier_1"], "trackShoe": ["FrontLeft_Shoe_00"],
}
AT = {"house": "UpperBody", "glass": "UpperBody", "cab": "UpperBody"}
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
        me.calc_loop_triangles()
        own = bpy.data.objects[AT.get(name, obs[0])]
        m = own.matrix_world.inverted() @ ob.matrix_world  # none for the part's own object
        v = np.array([tuple(m @ x.co) for x in me.vertices])
        old = me.color_attributes.get("Col")
        for t in me.loop_triangles:
            flat = linear(COLOUR[me.materials[t.material_index].name])
            for i, lp in zip(t.vertices, t.loops):
                P.append((v[i][0], v[i][2], -v[i][1]))
                C.append(tuple(old.data[lp].color)[:3] if old and name != "glass" else flat)
    P, C = np.array(P, np.float32), np.round(np.clip(np.array(C), 0, 1) * 65535).astype(np.uint16)
    key = np.concatenate([np.round(P, 5), C.astype(np.float32)], 1)
    _, first, index = np.unique(key, axis=0, return_index=True, return_inverse=True)
    total += len(P) // 3
    P, C = P[first], np.concatenate([C[first], np.full((len(first), 1), 65535, np.uint16)], 1)
    print(f"{name:14s} {len(index.ravel()) // 3:6d} triangles  {np.round(P.min(0), 2)} to {np.round(P.max(0), 2)}")
    prim = {"attributes": {"POSITION": accessor(P, 5126, "VEC3", 34962, min=P.min(0).tolist(), max=P.max(0).tolist()),
                           "COLOR_0": accessor(C, 5123, "VEC4", 34962, normalized=True)},
            "indices": accessor(index.astype(np.uint32).ravel(), 5125, "SCALAR", 34963), "material": int(name == "glass")}
    meshes.append({"name": name, "primitives": [prim]})
    nodes.append({"name": name, "mesh": len(meshes) - 1})
blob += b"\0" * (-len(blob) % 4)
doc = {"asset": {"version": "2.0", "generator": "art/Walker_MkII/export_game.py", "copyright": "upper works: Interplanetary Excavator by Nordban, CC BY-NC 4.0"}, "scene": 0, "scenes": [{"nodes": list(range(len(nodes)))}],
       "nodes": nodes, "meshes": meshes, "materials": [{"name": "paint"}, {"name": "glass"}], "accessors": accessors, "bufferViews": views,
       "buffers": [{"byteLength": len(blob)}]}
j = json.dumps(doc, separators=(",", ":")).encode()
j += b" " * (-len(j) % 4)
with open(OUT, "wb") as f:
    f.write(struct.pack("<III", 0x46546C67, 2, 28 + len(j) + len(blob)) + struct.pack("<II", len(j), 0x4E4F534A) + j + struct.pack("<II", len(blob), 0x004E4942) + blob)
print("triangles stored", total, "bytes", 28 + len(j) + len(blob))
