"""Extend the missing western city blocks using meshes and materials in the bundled city.

Run once on the output of finish_refinery_parcel.py. Only NumPy is required.
"""
from collections import defaultdict
import json
from pathlib import Path
import struct

import numpy as np

assets = Path(__file__).resolve().parents[1] / "anti_drone/web/static/assets"
scene = assets / "ny_i95_scene.bin"
twin = assets / "ny-i95-world.json"
world = json.loads(twin.read_bytes())
data = scene.read_bytes()
length, nv, ni, nt = struct.unpack_from("<4I", data, 8)
offset = 24 + length
header = json.loads(data[24:offset])
batches = {part["name"]: part for part in header["batches"]}
if "Parcel/asphalt" not in batches or any(name.startswith("District/") for name in batches):
    raise SystemExit("Use a freshly finished refinery parcel.")
vertices = np.frombuffer(data, "<f4", nv*12, offset).reshape(-1, 12)
indices = np.frombuffer(data, "<u4", ni, offset+48*nv)
added_vertices = []
groups = defaultdict(list)
roads = world["roads"]
terrain = world["terrain_triangles"]
next_id = max(int(b["id"]) for b in world["buildings"] if b["id"].isdigit()) + 1


def grade(x, y):
    # Match the western sidewalk's actual northern and southern elevations.
    north = min(1., max(0., (y+845)/80))
    return 43.14 + 1.11*north + 0.014*min(0., x+387)


def quad(material, points, uv_scale=8):
    normal = np.cross(np.subtract(points[1], points[0]), np.subtract(points[2], points[0]))
    normal /= np.linalg.norm(normal)
    start = nv + len(added_vertices)
    for x,y,z in points:
        added_vertices.append([x,y,z,*normal,1,0,0,1,x/uv_scale,y/uv_scale])
    groups[material].extend([start,start+1,start+2,start,start+2,start+3])


def paving(x,y,u,v, material="Cracked_Asphalt", lift=0, physical=True):
    points = [[a,b,grade(a,b)+lift] for a,b in [(x,y),(u,y),(u,v),(x,v)]]
    quad(material, points)
    if physical:
        terrain.extend([[points[0],points[1],points[2]],[points[0],points[2],points[3]]])


def road(name, start, end, width):
    roads.append(dict(name=name,kind="residential",width=width,points=[start,end]))


def building_shells(material):
    """Weld position seams for component discovery only. Retain authored UV seams."""
    batch = batches[material]
    tris = indices[batch["firstIndex"]:batch["firstIndex"]+batch["count"]].reshape(-1,3)
    _, welded = np.unique(vertices[tris,:3].reshape(-1,3).round(2),axis=0,return_inverse=True)
    welded = welded.reshape(-1,3)
    parents = list(range(int(welded.max())+1))
    def root(i):
        while i != parents[i]:
            parents[i] = parents[parents[i]]
            i = parents[i]
        return i
    for a,b,c in welded:
        parents[root(b)] = root(a)
        parents[root(c)] = root(a)
    parts = defaultdict(list)
    for i,(a,_,_) in enumerate(welded):
        parts[root(a)].append(i)
    result = []
    for faces in parts.values():
        subset = tris[faces]
        pts = vertices[subset,:3].reshape(-1,3)
        size = np.ptp(pts,axis=0)
        if len(faces)>=28 and min(size[:2])>20 and max(size[:2])<145 and size[2]>18:
            result.append(subset)
    return sorted(result,key=lambda part: int(part.min()))


materials = ["City_Block_1","City_Block_2","City_Block_3","Garage"]
shells = {name:building_shells(name) for name in materials}
def building(x,y,width,depth,height,material,variant,name):
    global next_id
    ids = shells[material][variant % len(shells[material])]
    unique, local = np.unique(ids,return_inverse=True)
    mesh = vertices[unique].copy()
    lo = mesh[:,:3].min(0)
    scale = np.array([width,depth,height])/np.ptp(mesh[:,:3],axis=0)
    base = min(grade(x,y),grade(x+width,y+depth)) - 0.45
    if x > -350:
        base = 44.5  # existing refinery lot
    mesh[:,:3] = (mesh[:,:3]-lo)*scale+[x,y,base]
    mesh[:,3:6] /= scale
    mesh[:,3:6] /= np.maximum(np.linalg.norm(mesh[:,3:6],axis=1,keepdims=True),1e-8)
    mesh[:,6:9] *= scale
    mesh[:,6:9] /= np.maximum(np.linalg.norm(mesh[:,6:9],axis=1,keepdims=True),1e-8)
    groups[material].extend((local.ravel()+nv+len(added_vertices)).tolist())
    added_vertices.extend(mesh)
    world["buildings"].append(dict(id=str(next_id),name=name,kind="garages" if material=="Garage" else "apartments",
        height_source="scene_mesh",height=round(base+height,2),base_z=round(base,2),collision=True,
        polygon=[[x,y],[x+width,y],[x+width,y+depth],[x,y+depth],[x,y]]))
    next_id += 1


# Streets continue from the cut edges in the original city mesh. Subdivide at
# grade changes to keep road, curb and building foundations in the same frame.
columns = [-787,-652,-510,-377]
rows = [-1366,-1215,-1068,-927,-805,-665,-525]
for j,(y,v) in enumerate(zip(rows,rows[1:])):
    for i,(x,u) in enumerate(zip(columns,columns[1:])):
        cuts = sorted({y,v,*[h for h in (-845,-765) if y<h<v]})
        for a,b in zip(cuts,cuts[1:]):
            paving(x,a,u+2 if i==len(columns)-2 else u,b)
        paving(x+6,y+7,u-6,v-7,"original_sidewalks",0.17)
        # A pair of individually textured buildings leaves a service courtyard.
        w = (u-x-40)/2
        for side in range(2):
            seed = j*7+i*3+side
            height = 16+((seed*11)%30)
            if i==2 and j>=4:
                height = 11+seed%12
            building(x+12+side*(w+14), y+15+(seed%3)*3, w, (v-y)*(.49+.07*(seed%4)),
                     height,materials[seed%4],seed,"West district block "+str(j*3+i+1))
    if j:
        road("District cross street",[columns[0],y],[columns[-1],y],12)
for x in columns[1:-1]:
    road("District avenue",[x,rows[0]],[x,rows[-1]],12)

# Close the missing junction between the existing avenue and its cross street.
for a,b in [(-846,-805),(-805,-765)]:
    paving(-378,a,-287,b)
road("Avenue junction",[-377,-805],[-299,-805],16)
road("Avenue connection",[-342,-846],[-342,-765],20)

# Low-rise service buildings on the two vacant ends of the refinery block.
building(-283,-750,48,45,14,"Garage",0,"Vehicle maintenance depot")
building(-278,-573,38,30,12,"City_Block_2",7,"Works offices")

# Painted lane dividers and zebra crossings connect the block faces visually.
def stripe(x,y,u,v):
    paving(x,y,u,v,"lane paint",0.035,False)

for x in columns[1:-1]:
    for y,v in zip(rows,rows[1:]):
        for t in np.arange(y+14,v-12,13):
            stripe(x-0.16,float(t),x+0.16,float(t)+5)
for y in rows[1:-1]:
    for x,u in zip(columns,columns[1:]):
        for t in np.arange(x+14,u-12,13):
            stripe(float(t),y-0.16,float(t)+5,y+0.16)
    for x in columns[1:-1]:
        for shift in range(-5,6,2):
            stripe(x+shift,y+10,x+shift+0.82,y+13)
# Continue both original carriageways up to the junction. Sample the authored
# lane texture across the entire road section, including its centre lines.
road_batch = batches["nyc_road"]
road_indices = indices[road_batch["firstIndex"]:road_batch["firstIndex"]+road_batch["count"]].reshape(-1,3)
for face in road_indices:
    src = vertices[face]
    sample_y = -750.
    if src[:,0].max() < -358 or src[:,0].min() > -308 or not src[:,1].min()<sample_y<src[:,1].max():
        continue
    ends = []
    for a,b in zip(src,np.roll(src,-1,axis=0)):
        if (a[1]<sample_y) != (b[1]<sample_y):
            ends.append(a+(b-a)*((sample_y-a[1])/(b[1]-a[1])))
    if len(ends)!=2: continue
    left,right = sorted(ends,key=lambda point:point[0])
    for south,north in [(-843.,-817.),(-783.,-763.)]:
        first = len(added_vertices)
        pts = [(left,south),(right,south),(right,north),(left,north)]
        for edge,y in pts:
            vertex = edge.copy()
            vertex[1:3] = [y,grade(edge[0],y)+0.12+max(0.,edge[2]-44.3)]
            vertex[10] += (y-sample_y)/60
            added_vertices.append(vertex)
        groups["nyc_road"].extend(nv+first+i for i in [0,1,2,0,2,3])
for x in range(-353,-308,4):
    stripe(x,-785,x+1.4,-782.5)

# The western cut in the source map opens onto a landscaped horizon. Keep the
# distant scenic slopes outside the surveyed artwork and independent of its UVs.
ridge_x = [-2250,-1650,-1230,-1000,-788]
ridge_y = list(range(-1600,1401,200))
def ridge(x,y):
    return grade(-787,y)-0.45 + max(0.,-788-x)*0.024*(1.1+0.65*np.cos(y/190))
for x,u in zip(ridge_x,ridge_x[1:]):
    for y,v in zip(ridge_y,ridge_y[1:]):
        coords = [(x,y),(u,y),(u,v),(x,v)]
        ground_points = [[a,b,float(ridge(a,b))] for a,b in coords]
        quad("Main_Grass",ground_points,40)
        if u>=-1230:
            terrain.extend([[ground_points[0],ground_points[1],ground_points[2]],
                            [ground_points[0],ground_points[2],ground_points[3]]])

# Reuse sampled double-sided foliage from the original tree atlas. Plant in
# verges and courtyards, never across the refinery entrance or vehicle lanes.
tree_batch = batches["Trees_Sheet"]
tree_source = indices[tree_batch["firstIndex"]:tree_batch["firstIndex"]+12].reshape(-1,3)
tree_ids, tree_local = np.unique(tree_source,return_inverse=True)
def trees(x,y,z,length):
    mesh = vertices[tree_ids].copy()
    xyz = mesh[:,:3]
    low, high = xyz.min(0),xyz.max(0)
    xyz -= [(low[0]+high[0])/2,(low[1]+high[1])/2,low[2]]
    xyz *= length/max(high[:2]-low[:2])
    xyz += [x,y,z]
    groups["Trees_Sheet"].extend((tree_local.ravel()+nv+len(added_vertices)).tolist())
    added_vertices.extend(mesh)
for j,(y,v) in enumerate(zip(rows,rows[1:])):
    for x,u in zip(columns,columns[1:]):
        py = v-16
        paving(x+13,py-4,u-13,py+4,"Main_Grass",0.20)
        trees((x+u)/2,py,grade((x+u)/2,py)+0.2,42)
for x in [-825,-910,-1070,-1250]:
    for y in range(-1390,1100,70):
        trees(x,y,ridge(x,y),65)

for material, group in groups.items():
    source = batches["material_0"] if material=="lane paint" else batches[material]
    batch = dict(source,name="District/"+material,firstIndex=ni,count=len(group))
    if material=="lane paint":
        batch.update(baseColorFactor=[0.86,0.82,0.63,1.0],castShadow=False)
    header["batches"].append(batch)
    ni += len(group)
# Store each material batch's world-space bounds once, so both WebGL passes
# can reject batches outside their view without scanning vertices at launch.
all_positions = np.vstack((vertices[:,:3], np.asarray(added_vertices)[:,:3]))
all_indices = np.concatenate([indices,*[np.asarray(group) for group in groups.values()]])
for batch in header["batches"]:
    first = batch["firstIndex"]
    positions = all_positions[all_indices[first:first+batch["count"]]]
    batch["bounds"] = [*np.floor(positions.min(0)).tolist(), *np.ceil(positions.max(0)).tolist()]
packed = json.dumps(header,separators=(",",":")).encode()
packed += b" " * (-len(packed)%4)
out_indices = b"".join(np.asarray(group,"<u4").tobytes() for group in groups.values())
scene.write_bytes(b"NYI95P01"+struct.pack("<4I",len(packed),nv+len(added_vertices),ni,nt)+packed+
    vertices.tobytes()+np.asarray(added_vertices,"<f4").tobytes()+indices.tobytes()+out_indices+data[-nt:])
twin.write_text(json.dumps(world,ensure_ascii=False,separators=(",",":")),encoding="utf-8")
print(len(added_vertices),"new vertices in",len(groups),"material batches;",ni//3,"total triangles")
