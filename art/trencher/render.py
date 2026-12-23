"""Pictures of trencher.blend, from the reference sheet's sides:  python render.py <trencher.blend> <out dir> [views] [boom degrees] [width] [samples]"""
import math
import os
import sys
import bpy
from mathutils import Vector

blend, out = sys.argv[1:3]
views = sys.argv[3].split(",") if len(sys.argv) > 3 else ["left", "right", "front", "rear", "top", "hero"]
deg = float(sys.argv[4]) if len(sys.argv) > 4 else 0
width = int(sys.argv[5]) if len(sys.argv) > 5 else 1200
samples = int(sys.argv[6]) if len(sys.argv) > 6 else 24
bpy.ops.wm.open_mainfile(filepath=os.path.abspath(blend))
sc = bpy.context.scene
for n in ("dig_boom", "crumb_boom"):
    bpy.data.objects[n].rotation_euler.x = math.radians(deg)
w = bpy.data.worlds.new("studio")
sc.world = w
w.use_nodes = True
w.node_tree.nodes["Background"].inputs[0].default_value = (0.75, 0.78, 0.82, 1)
w.node_tree.nodes["Background"].inputs[1].default_value = 0.7
if deg == 0:
    me = bpy.data.meshes.new("floor")
    me.from_pydata([(-60, -60, 0), (60, -60, 0), (60, 60, 0), (-60, 60, 0)], [], [(0, 1, 2, 3)])
    fm = bpy.data.materials.new("floor")
    fm.use_nodes = True
    fm.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.42, 0.42, 0.43, 1)
    me.materials.append(fm)
    sc.collection.objects.link(bpy.data.objects.new("floor", me))
def area(loc, size, power):
    l = bpy.data.lights.new("a", "AREA")
    l.size, l.energy = size, power
    o = bpy.data.objects.new("a", l)
    o.location = loc
    o.rotation_euler = (Vector((0, -1, 1)) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
    sc.collection.objects.link(o)
area((7, -7, 8), 5, 1500)
area((-8, -3, 7), 6, 900)
area((2, 9, 6), 5, 800)
sc.render.engine = "CYCLES"
sc.cycles.samples = samples
sc.cycles.use_denoising = True
sc.cycles.max_bounces = 4
sc.view_settings.view_transform = "Standard"
sc.view_settings.exposure = -0.25
cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
sc.collection.objects.link(cam)
sc.camera = cam
V = {  # from, at, lens (0: orthographic, then its width), height / width
    "left": ((30, -1.6, 1.35), (0, -1.6, 1.35), 9.4, 0.36), "right": ((-30, -1.6, 1.35), (0, -1.6, 1.35), 9.4, 0.36),
    "front": ((0, -30, 1.45), (0, 0, 1.45), 3.6, 0.9), "rear": ((0, 30, 1.45), (0, 0, 1.45), 3.6, 0.9), "top": ((0, -1.6, 30), (0, -1.6, 0), 9.4, 0.36),
    "hero": ((8.6, -9.6, 3.4), (0.1, -1.75, 1.15), -50, 0.5), "back": ((6.5, 8.6, 4.2), (0, -0.8, 1.1), -48, 0.56),
    "chain": ((4.6, -9.0, 2.2), (0, -4.3, 1.0), -50, 0.6), "cab": ((6.4, -5.0, 2.7), (0.5, -0.9, 1.5), -50, 0.6), "engine": ((5.6, 3.6, 3.6), (0.2, 0.9, 1.45), -50, 0.6),
    "hoses": ((-4.6, -5.2, 3.8), (-0.2, -1.5, 1.55), -45, 0.6), "dig": ((11, -5, 1.0), (0, -1.6, 0.2), -45, 0.62)}
for v in views:
    a, b, lens, ratio = V[v]
    cam.location = a
    cam.rotation_euler = (Vector(b) - Vector(a)).to_track_quat("-Z", "Y").to_euler()
    if v == "top":
        cam.rotation_euler = (0, 0, math.radians(90))  # the digging end to the left, as on the sheet
    cam.data.type = "ORTHO" if lens > 0 else "PERSP"
    if lens > 0:
        cam.data.ortho_scale = lens
    else:
        cam.data.lens = -lens
    sc.render.resolution_x, sc.render.resolution_y = width, int(width * ratio)
    sc.render.resolution_percentage = 100
    sc.render.filepath = os.path.join(os.path.abspath(out), v + ".png")
    bpy.ops.render.render(write_still=True)
