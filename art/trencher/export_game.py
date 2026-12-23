"""trencher.blend to the game's kind of model: python3 export_game.py trencher.blend ../../native/assets/models/trencher.glb

One node per moving part, its triangles in its own frame (origin: its pivot), flat vertex colours, materials `paint` and
`glass`: the native engine's rig loaders repaint and light it like the other machines (native/src/machines/trencher_rig.hpp).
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
    "paint_yellow": (0.86, 0.62, 0.10), "grille_yellow": (0.70, 0.50, 0.09), "paint_black": (0.15, 0.15, 0.155),
    "grille_black": (0.09, 0.09, 0.095), "steel_worn": (0.42, 0.40, 0.37), "track_steel": (0.27, 0.255, 0.24),
    "rubber": (0.10, 0.10, 0.105), "chrome": (0.78, 0.79, 0.80), "aluminium": (0.62, 0.63, 0.64), "interior": (0.20, 0.20, 0.21),
    "lamp_clear": (0.86, 0.87, 0.84), "lamp_red": (0.62, 0.10, 0.08), "lamp_amber": (0.80, 0.42, 0.08), "glass": (0.2, 0.25, 0.3),
}
linear = lambda c: tuple(x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c)
# part: the objects in it; those standing still are merged at their place on the machine
PARTS = {
    "body": ["chassis", "cab", "cab_door", "track_frame_L", "track_frame_R"], "glass": ["cab_glass", "cab_door_glass"],
    "digBoom": ["dig_boom"], "chainSprocket": ["chain_sprocket"], "chainNose": ["chain_nose_wheel"],
    "linkWide": ["chain_link_00"], "linkPlain": ["chain_link_01"], "linkInner": ["chain_link_02"],
    "augerArm": ["auger_arm"], "augerL": ["auger_L"], "augerR": ["auger_R"],
    "crumbBoom": ["crumb_boom"], "crumbSlide": ["crumb_slide"], "crumbShoe": ["crumb_shoe"],
    "liftCyl": ["lift_cyl_L"], "liftRod": ["lift_rod_L"], "crumbCyl": ["crumb_cyl_L"], "crumbRod": ["crumb_rod_L"],
    "trackShoe": ["track_shoe_L_00"], "trackSprocket": ["track_sprocket_L"], "trackIdler": ["track_idler_L"],
}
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
        v = np.array([tuple(ob.matrix_world @ x.co) if name in ("body", "glass") else tuple(x.co) for x in me.vertices])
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
doc = {"asset": {"version": "2.0", "generator": "art/trencher/export_game.py"}, "scene": 0, "scenes": [{"nodes": list(range(len(nodes)))}],
       "nodes": nodes, "meshes": meshes, "materials": [{"name": "paint"}, {"name": "glass"}], "accessors": accessors, "bufferViews": views,
       "buffers": [{"byteLength": len(blob)}]}
j = json.dumps(doc, separators=(",", ":")).encode()
j += b" " * (-len(j) % 4)
with open(OUT, "wb") as f:
    f.write(struct.pack("<III", 0x46546C67, 2, 28 + len(j) + len(blob)) + struct.pack("<II", len(j), 0x4E4F534A) + j + struct.pack("<II", len(blob), 0x004E4942) + blob)
print("triangles stored", total, "bytes", 28 + len(j) + len(blob))
