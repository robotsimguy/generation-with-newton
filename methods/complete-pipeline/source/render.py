"""Render contrasting desk views using the editable Blender scene."""
import bpy
from pathlib import Path
import sys
scene=bpy.context.scene
destination=Path(sys.argv[-1])
scene.cycles.samples=9
scene.render.resolution_percentage=72
for name,file in [('Desk three-quarter','desk-overview.png'),('Desk overhead','desk-overhead.png'),('Desk details','desk-detail.png')]:
    scene.camera=bpy.data.objects[name]
    scene.render.filepath=str(destination/file)
    bpy.ops.render.render(write_still=True)
