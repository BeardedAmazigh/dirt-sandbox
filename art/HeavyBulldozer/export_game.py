"""HeavyBulldozer.blend to the game's kind of model:
python3 export_game.py HeavyBulldozer.blend ../../native/assets/models/dozer72.glb

One node per moving part, on the machine at rest (blade down, ripper up), flat vertex colours, materials `paint` and
`glass`: the native engine's rig loaders repaint and light it like the other machines (native/src/machines/dozer72_rig.hpp).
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
    "paint_yellow": (0.86, 0.62, 0.10), "paint_yellow_worn": (0.80, 0.57, 0.12), "paint_black": (0.15, 0.15, 0.155), "undercarriage": (0.19, 0.19, 0.195),
    "blade_steel": (0.36, 0.345, 0.33), "steel_worn": (0.40, 0.38, 0.35), "track_steel": (0.27, 0.255, 0.24),
    "grille_black": (0.09, 0.09, 0.095), "grille_yellow": (0.70, 0.50, 0.09), "rubber": (0.10, 0.10, 0.105), "chrome": (0.78, 0.79, 0.80), "interior": (0.20, 0.20, 0.21),
    "lamp_clear": (0.86, 0.87, 0.84), "lamp_red": (0.62, 0.10, 0.08), "lamp_amber": (0.80, 0.42, 0.08), "glass": (0.2, 0.25, 0.3),
}
linear = lambda c: tuple(x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c)
# part: the objects in it. Taken at their place on the machine at rest, but for the track's gear (OWN), in its own frame.
names = sorted(o.name for o in bpy.data.objects if o.type == "MESH" and not o.name.startswith("COL_"))
fixed = ["MainBody", "Counterweight", "EngineCompartment", "Exhaust", "Lights", "Undercarriage", "LeftTrack", "RightTrack"]
PARTS = {
    "body": fixed + [n for n in names if n.startswith(("Cabin", "LeftDoor", "RightDoor")) and "Glass" not in n], "glass": [n for n in names if "Glass" in n],
    "moldboard": ["BladeBody", "CuttingEdge", "CornerBitLeft", "CornerBitRight"], "ripperArms": ["RipperArms"],
    "ripperFrame": ["RipperFrame"] + [n for n in names if n.startswith(("RipperShank_", "RipperTooth_"))],
    **{s + n: [s + n] for s in ("Left", "Right") for n in ("PushArm", "LiftCylinder", "LiftRod", "TiltCylinder", "TiltRod", "RipperLiftCylinder", "RipperLiftRod",
                                                           "RipperTiltCylinder", "RipperTiltRod")},
    "trackShoe": ["LeftShoe_00"], "trackSprocket": ["LeftSprocket"], "trackFrontIdler": ["LeftFrontIdler"], "trackRearIdler": ["LeftRearIdler"],
    "trackRoller": ["LeftRoller_1"], "trackCarrier": ["LeftCarrier_1"],
}
OWN = {"trackShoe", "trackSprocket", "trackFrontIdler", "trackRearIdler", "trackRoller", "trackCarrier"}
left = {n for n in names if "Shoe_" not in n and not any(k in n for k in ("Roller_", "Carrier_", "Idler", "Sprocket"))} - {n for v in PARTS.values() for n in v}
assert not left, left  # every other object of the machine is in a part
blob, views, accessors, nodes, meshes = b"", [], [], [], []


def accessor(a, ctype, kind, target, **k):
    global blob
    blob += b"\0" * (-len(blob) % 4)
    views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": a.nbytes, "target": target})
    blob += a.tobytes()
    accessors.append({"bufferView": len(views) - 1, "componentType": ctype, "count": len(a), "type": kind, **k})
    return len(accessors) - 1


total = 0
view = bpy.context.evaluated_depsgraph_get()
for name, obs in PARTS.items():
    P, C = [], []
    for n in obs:
        ob = bpy.data.objects[n]
        me = ob.data
        me.calc_loop_triangles()
        m = ob.evaluated_get(view).matrix_world  # as its joints and the constraints of its cylinder leave it
        v = np.array([tuple(x.co if name in OWN else m @ x.co) for x in me.vertices])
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
doc = {"asset": {"version": "2.0", "generator": "art/HeavyBulldozer/export_game.py"}, "scene": 0, "scenes": [{"nodes": list(range(len(nodes)))}],
       "nodes": nodes, "meshes": meshes, "materials": [{"name": "paint"}, {"name": "glass"}], "accessors": accessors, "bufferViews": views,
       "buffers": [{"byteLength": len(blob)}]}
j = json.dumps(doc, separators=(",", ":")).encode()
j += b" " * (-len(j) % 4)
with open(OUT, "wb") as f:
    f.write(struct.pack("<III", 0x46546C67, 2, 28 + len(j) + len(blob)) + struct.pack("<II", len(j), 0x4E4F534A) + j + struct.pack("<II", len(blob), 0x004E4942) + blob)
print("triangles stored", total, "bytes", 28 + len(j) + len(blob))
