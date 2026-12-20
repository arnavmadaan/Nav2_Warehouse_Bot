"""Floor lettering for the warehouse, as one mesh.

    blender -b --factory-startup -P design/build_labels.py
"""
import math, subprocess
from pathlib import Path
import bpy

LABELS = [("A1", 1.75, 2.8, .55), ("A3", 1.75, -2.5, .45),   # text, x, y, size
          ("A1", 10.5, 2.8, .55), ("A2", 10.5, 0, .55), ("A3", 10.5, -2.5, .45),
          ("IN", -.85, 2.1, .50), ("OUT", 11.25, -2.0, .50), ("CHARGE", -.75, -3.8, .28)]
bpy.ops.wm.read_factory_settings(use_empty=True)
font = bpy.data.fonts.load(subprocess.run(["fc-match", "-f", "%{file}", "JetBrainsMono Nerd Font:style=Bold"],
                                          capture_output=True, text=True).stdout)
mat = bpy.data.materials.new("paint"); mat.use_nodes = True
b = mat.node_tree.nodes["Principled BSDF"]
b.inputs["Base Color"].default_value = (.03, .03, .035, 1); b.inputs["Roughness"].default_value = .8
for text, x, y, size in LABELS:
    cu = bpy.data.curves.new(text, "FONT")
    cu.body, cu.size, cu.font, cu.align_x, cu.align_y = text, size, font, "CENTER", "CENTER"
    cu.materials.append(mat)
    ob = bpy.data.objects.new(text, cu); bpy.context.scene.collection.objects.link(ob)
    ob.location, ob.rotation_euler = (x, y, .003), (0, 0, -math.pi / 2)   # read from the west
    ob.select_set(True); bpy.context.view_layer.objects.active = ob
bpy.ops.object.convert(target="MESH"); bpy.ops.object.join()
bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
out = Path(__file__).resolve().parent.parent / "src/amr_gazebo/meshes/labels.glb"
bpy.ops.export_scene.gltf(filepath=str(out), export_format="GLB", use_selection=True, export_yup=False)
