"""Finish the refinery parcel after merge_refinery.py. Run once per fresh import."""
import json
import struct
from pathlib import Path

import numpy as np

assets = Path(__file__).resolve().parents[1] / "anti_drone/web/static/assets"
scene = assets / "ny_i95_scene.bin"
world_path = assets / "ny-i95-world.json"
data = scene.read_bytes()
h, nv, ni, nt = struct.unpack_from("<4I", data, 8)
manifest = json.loads(data[24:24+h])
batches = {batch["name"]: batch for batch in manifest["batches"]}
if "Refinery/00" not in batches or "Parcel/asphalt" in batches:
    raise SystemExit("Use a freshly merged refinery scene.")
offset = 24 + h
vertices = np.frombuffer(data, "<f4", nv * 12, offset).reshape(-1, 12)
indices = np.frombuffer(data, "<u4", ni, offset + nv * 48)
terrain = []
rubble = batches["Rubble_Ground"]
for tri in vertices[indices[rubble["firstIndex"]:rubble["firstIndex"]+rubble["count"]], :3].reshape(-1,3,3):
    normal = np.cross(tri[1]-tri[0], tri[2]-tri[0])
    if abs(normal[2]) > 0.3 * np.linalg.norm(normal):
        terrain.append(tri.round(3).astype(float).tolist())

world = json.loads(world_path.read_bytes())
site = world["training_site"]
cx, cy = site["center"]
ground = site["ground_z"]
new_vertices, new_indices = [], []
def rectangle(x, y, u, v, z, height=0):
    corners = [(x,y), (u,y), (u,v), (x,v)]
    def face(points, normal):
        start = nv + len(new_vertices)
        for px,py,pz in points:
            new_vertices.append((cx+px,cy+py,ground+pz,*normal,1,0,0,1,px/8,py/8))
        new_indices.extend([start,start+1,start+2,start,start+2,start+3])
    face([(px,py,z+height) for px,py in corners], (0,0,1))
    if height:
        for i, (a,b) in enumerate(zip(corners,corners[1:]+corners[:1])):
            face([(*a,z),(*b,z),(*b,z+height),(*a,z+height)], [(0,-1,0),(1,0,0),(0,1,0),(-1,0,0)][i])

def finish_batch(name, source, color, start):
    batch = dict(batches[source], name="Parcel/"+name, firstIndex=ni+start,
                 count=len(new_indices)-start, baseColorFactor=[*color,1.0])
    manifest["batches"].append(batch)

# The fenced artwork occupies 89 x 60 m. Surround it with a paved service
# apron, a dropped entrance facing the street, and a continuous painted edge.
pad = [-48,-33,48,33]
entrance = [-63,-9,-48,1]
for rect in (pad, entrance):
    rectangle(*rect, -0.22, 0.24)
finish_batch("asphalt","Cracked_Asphalt",[0.84,0.83,0.79],0)
start = len(new_indices)
for rect in [(-48,-33,48,-32.58),(-48,32.58,48,33),(47.58,-32.58,48,32.58),
             (-48,-32.58,-47.58,-9),(-48,1,-47.58,32.58)]:
    rectangle(*rect, 0.03, 0.19)
finish_batch("precast curb","Refinery/00",[0.49,0.47,0.42],start)
start = len(new_indices)
for rect in [(-47.38,-32.38,47.38,-32.12),(-47.38,32.12,47.38,32.38),
             (47.12,-32.12,47.38,32.12),(-47.38,-32.12,-47.12,-9),(-47.38,1,-47.12,32.12),
             (-63,-8.8,-47.2,-8.55),(-63,0.55,-47.2,0.8),(-51,-8.5,-50.45,0.55)]:
    rectangle(*rect,0.045)
finish_batch("safety paint","Refinery/00",[0.92,0.60,0.12],start)
for rect in (pad, entrance):
    x,y,u,v = rect
    pts = [[cx+x,cy+y,ground+0.22],[cx+u,cy+y,ground+0.22],
           [cx+u,cy+v,ground+0.22],[cx+x,cy+v,ground+0.22]]
    terrain.extend([[pts[0],pts[1],pts[2]], [pts[0],pts[2],pts[3]]])
site["parcel_outline"] = [[cx+x, cy+y] for x,y in
    [(-48,-33),(48,-33),(48,33),(-48,33),(-48,1),(-63,1),(-63,-9),(-48,-9),(-48,-33)]]
world["terrain_triangles"] = terrain
header = json.dumps(manifest,separators=(",",":")).encode()
header += b" " * (-len(header)%4)
scene.write_bytes(b"NYI95P01"+struct.pack("<4I",len(header),nv+len(new_vertices),ni+len(new_indices),nt)
                  +header+vertices.tobytes()+np.asarray(new_vertices,"<f4").tobytes()
                  +indices.tobytes()+np.asarray(new_indices,"<u4").tobytes()+data[-nt:])
world_path.write_text(json.dumps(world,ensure_ascii=False,separators=(",",":")),encoding="utf-8")
print(len(terrain), "ground faces;", (ni+len(new_indices))//3, "total triangles")
