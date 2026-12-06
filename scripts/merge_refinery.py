"""Bake the authored Simutrans refinery into the existing NY scene and collision atlas.

Run after export_refinery.py, on the original NY asset produced by compile_ny_i95_world.py.
The source artwork and attribution are described in docs/REFINERY.md.
"""
import json
import struct
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "anti_drone/web/static/assets"
scene = ASSETS / "ny_i95_scene.bin"
source = scene.read_bytes()
length, nv, ni, texture_bytes = struct.unpack_from("<4I", source, 8)
manifest = json.loads(source[24:24+length])
if any(b["name"].startswith("Refinery/") for b in manifest["batches"]):
    raise SystemExit("Start with the original city binary before merging again.")
start = 24 + length
vertices = source[start:start + nv * 48]
start += len(vertices)
indices = source[start:start + ni * 4]
textures = source[start + len(indices):]

raw = np.load(ROOT / "work/refinery.npz")
points, color = raw["positions"], raw["colors"]
lo, hi = points.min(axis=(0,1)), points.max(axis=(0,1))
cx, cy, ground = -245., -625., 45.
scale = 89. / (hi[0] - lo[0])
points[:,:,:2] -= (lo[:2] + hi[:2]) / 2
points = points * scale + [cx, cy, ground]
points = np.round(points / 0.10) * 0.10
normal = np.cross(points[:,1]-points[:,0], points[:,2]-points[:,0])
area = np.linalg.norm(normal, axis=1)
keep = (area > 0.004) & (points[:,:,2].max(axis=1) >= ground - 0.3)
points, color = points[keep], color[keep]
normal = np.round(normal[keep] / area[keep,None], 2)
# Share vertices within coplanar parts and materials; preserve the original finishes.
colors, groups = np.unique(np.round(color, 3), axis=0, return_inverse=True)
vparts, iparts = [vertices], [indices]
for i, rgb in enumerate(colors):
    mask = groups == i
    p = points[mask].reshape(-1,3)
    vn, inverse = np.unique(np.column_stack((p, np.repeat(normal[mask],3,axis=0))).astype("<f4"),axis=0,return_inverse=True)
    v = np.zeros((len(vn),12),dtype="<f4")
    v[:,:6], v[:,6], v[:,9] = vn, 1, 1
    idx = inverse.reshape(-1).astype("<u4") + nv
    batch = dict(manifest["batches"][0], name=f"Refinery/{i:02d}", firstIndex=ni, count=len(idx),
                 castShadow=True, bcTex=-1, mrTex=-1, nmTex=-1, metallic=0.12,
                 roughness=0.75, baseColorFactor=[*map(float,rgb),1.0], alphaCutoff=0)
    batch["pass"] = 0
    manifest["batches"].append(batch)
    vparts.append(v.tobytes()); iparts.append(idx.tobytes())
    nv += len(v); ni += len(idx)
header = json.dumps(manifest,separators=(",",":")).encode()
header += b" " * (-len(header)%4)
scene.write_bytes(b"NYI95P01"+struct.pack("<4I",len(header),nv,ni,texture_bytes)+header+b"".join(vparts)+b"".join(iparts)+textures)

# Sample the actual structure silhouette into 3 m cells. Hairline pipes below
# roof level are represented conservatively by the local cell's highest surface.
step = 3
xmin,ymin = cx-45,cy-33
grid = Image.new("I",(31,23),0)
draw = ImageDraw.Draw(grid)
heights = np.ceil((points[:,:,2].max(1)-ground)/2).astype(int)
for i in np.argsort(heights):
    if heights[i] <= 0: continue
    poly = [((x-xmin)/step,(y-ymin)/step) for x,y,z in points[i]]
    draw.polygon(poly, fill=int(heights[i]))
heights = np.array(grid)
worldfile = ASSETS / "ny-i95-world.json"
world = json.loads(worldfile.read_bytes())
world["buildings"] = [b for b in world["buildings"] if not str(b["id"]).startswith("refinery-")]
for row,values in enumerate(heights):
    col = 0
    while col < len(values):
        end = col + 1
        while end < len(values) and values[end] == values[col]: end += 1
        if values[col]:
            x,y = xmin+step*col,ymin+step*row
            u,v = xmin+step*end,y+step
            world["buildings"].append(dict(id=f"refinery-{row}-{col}",name="Industrial refinery",kind="refinery",
                height=ground+2*int(values[col]),base_z=ground,collision=True,
                polygon=[[x,y],[u,y],[u,v],[x,v],[x,y]],height_source="imported_mesh"))
        col = end
world["training_site"].update(label="Restricted industrial refinery",center=[cx,cy],ground_z=ground,
    clearance_polygon=[[cx-50,cy-50],[cx+50,cy-50],[cx+50,cy+50],[cx-50,cy+50]],
    approach_corridor=[[cx+x,cy+y] for x,y in [(-125,-90),(-80,-60),(-40,-25),(-10,-10),(0,0)]],
    note="Fictional mission on a vacant rubble parcel in the original city mesh.")
worldfile.write_text(json.dumps(world,ensure_ascii=False,separators=(",",":")),encoding="utf-8")
print("Integrated",len(points),"refinery triangles.",scene.stat().st_size,"bytes in combined city.")
