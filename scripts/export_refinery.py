"""Blender background script. Export the visible authored refinery in world space."""
from pathlib import Path
import bpy
import numpy as np

out = Path(__file__).resolve().parents[1] / "work/refinery.npz"
out.parent.mkdir(parents=True, exist_ok=True)
positions, colors = [], []
graph = bpy.context.evaluated_depsgraph_get()
for obj in bpy.context.scene.objects:
    if obj.type not in {"MESH", "CURVE"} or obj.hide_render or all(c.hide_render for c in obj.users_collection):
        continue
    evaluated = obj.evaluated_get(graph)
    mesh = evaluated.to_mesh()
    mesh.calc_loop_triangles()
    matrix = np.array(evaluated.matrix_world)
    vertices = np.array([tuple(v.co) for v in mesh.vertices])
    if len(vertices):
        vertices = vertices @ matrix[:3, :3].T + matrix[:3, 3]
        for tri in mesh.loop_triangles:
            material = mesh.materials[tri.material_index] if len(mesh.materials) > tri.material_index else None
            color = material.diffuse_color[:3] if material else (0.5, 0.5, 0.5)
            positions.append(vertices[list(tri.vertices)])
            colors.append(color)
    evaluated.to_mesh_clear()
np.savez(out, positions=np.array(positions, dtype="float32"), colors=np.array(colors, dtype="float32"))
print("Exported", len(positions), "triangles to", out)
