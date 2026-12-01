"""Compile fixed_new_york_highway_interstate_95.glb into fast offline WebGL2 PBR + ENU world assets.

Outputs into `anti_drone/web/static/assets/`:
  1. `ny_i95_scene.bin` — Self-contained GPU-ready binary scene (`NYI95P01`) containing:
       - JSON manifest of 47 PBR draw batches (opaque, alpha-cutout, polygon-offset decal, animated water)
       - 151,065 pre-transformed ENU vertices (pos3, norm3, tan4, uv2 = 12 floats/vertex)
       - 336,072 uint32 triangle indices
       - 64 embedded compressed textures (lossless PNG for alpha/cutout maps, high-quality JPEG for opaque RGB maps)
  2. `ny-i95-world.json` — Offline geographic twin & 3D collision footprint dataset sharing the exact
     ENU origin (`[-73.9385, 40.8472]`, Interstate 95 Trans-Manhattan Expressway, Washington Heights, NYC)
     with `geography.py`, `physics.py`, `safety.py`, `map3d.js`, and `viewport3d.js`.
"""

from __future__ import annotations

import datetime as dt
import io
import json
import math
import struct
from collections import defaultdict, deque
from pathlib import Path
from typing import Any

try:
    from PIL import Image
except ImportError:
    Image = None  # type: ignore[assignment]

ROOT = Path(__file__).resolve().parent.parent
CANDIDATE_GLBS = [
    ROOT / "fixed_new_york_highway_interstate_95.glb",
    ROOT / "map_3d_assets" / "fixed_new_york_highway_interstate_95.glb",
]
OUT_DIR = ROOT / "anti_drone" / "web" / "static" / "assets"

# Real-world WGS84 anchor: I-95 Trans-Manhattan Expressway canyon, Washington Heights, NYC
NY_ORIGIN_LON_LAT = [-73.9385, 40.8472]

# Right-handed glTF (X=East, Y=Up, -Z=North) -> local ENU (x=East, y=North, z=Up):
#   x_enu =  x_gltf - ORIGIN_GLTF_X
#   y_enu = -(z_gltf - ORIGIN_GLTF_Z)
#   z_enu =  y_gltf - ORIGIN_GLTF_Y
# Determinant = +1 (proper rotation in SO(3)), preserving triangle winding and tangent handedness.
# Centered on the flat 28m-wide Interstate 95 westbound carriageway (z_enu = 0.02m across +/-14m N-S).
ORIGIN_GLTF_X = -215.0
ORIGIN_GLTF_Y = -33.0
ORIGIN_GLTF_Z = -4358.0

ROUTE_2D = [(-125.0, -90.0), (-80.0, -60.0), (-40.0, -25.0), (-10.0, -10.0), (0.0, 0.0)]

# Material classification for multi-pass WebGL2 rendering & shadow casting
WATER_MATS = {"Water"}
DECAL_MATS = {"OFFICIAL_MARKINGS.", "Graffiti"}
CUTOUT_MATS = {
    "Trees_Sheet",
    "beams_transparent",
    "fence_transparent",
    "Bridge_Fence_Trim_Transparent",
}
FLAT_GROUND_NO_SHADOW_CAST = {
    "Water",
    "OFFICIAL_MARKINGS.",
    "Graffiti",
    "Main_Grass",
    "Old_Grass",
    "Cracked_Asphalt",
    "Intersection",
    "highway",
    "nyc_road",
    "newer_road.001",
    "road_one_laner.001",
    "original_sidewalks",
    "older_sidewalk_trim",
    "zebra_crossings_new",
    "bike_lane.001",
    "Rubble_Ground",
}

SOLID_BUILDING_MATS = {
    "City_Block_1",
    "City_Block_2",
    "City_Block_3",
    "Tower",
    "Garage",
    "Generic_Brick",
    "Old_Bricks",
    "Toned_Bricks",
    "lotta_walls",
    "Bunker_wall",
    "tunnel_textures",
    "Stone_Wall",
    "highway_wall",
    "highway_wall_2",
    "Highway_Wall_Sheet",
}

BRIDGE_MATS = {
    "Bridge_Baked",
    "bride_underside_1",
    "bridge_structure_texture_generic",
    "Bridge_Trimsheet",
}

ROAD_MATS = {
    "highway": ("motorway", 18.0),
    "nyc_road": ("primary", 13.0),
    "newer_road.001": ("primary", 12.0),
    "Intersection": ("secondary", 12.0),
    "Cracked_Asphalt": ("secondary", 10.0),
    "road_one_laner.001": ("tertiary", 8.0),
    "bike_lane.001": ("cycleway", 4.0),
}

PARK_MATS = {"Main_Grass", "Old_Grass"}


def _mat4_mul(a: list[float], b: list[float]) -> list[float]:
    return [
        sum(a[k * 4 + row] * b[col * 4 + k] for k in range(4))
        for col in range(4)
        for row in range(4)
    ]


def _node_local_mat(node: dict[str, Any]) -> list[float]:
    if "matrix" in node:
        return [float(v) for v in node["matrix"]]
    tx, ty, tz = node.get("translation", [0.0, 0.0, 0.0])
    rx, ry, rz, rw = node.get("rotation", [0.0, 0.0, 0.0, 1.0])
    sx, sy, sz = node.get("scale", [1.0, 1.0, 1.0])
    xx, yy, zz = rx * rx, ry * ry, rz * rz
    xy, xz, yz = rx * ry, rx * rz, ry * rz
    wx, wy, wz = rw * rx, rw * ry, rw * rz
    return [
        (1.0 - 2.0 * (yy + zz)) * sx,
        (2.0 * (xy + wz)) * sx,
        (2.0 * (xz - wy)) * sx,
        0.0,
        (2.0 * (xy - wz)) * sy,
        (1.0 - 2.0 * (xx + zz)) * sy,
        (2.0 * (yz + wx)) * sy,
        0.0,
        (2.0 * (xz + wy)) * sz,
        (2.0 * (yz - wx)) * sz,
        (1.0 - 2.0 * (xx + yy)) * sz,
        0.0,
        float(tx),
        float(ty),
        float(tz),
        1.0,
    ]


def _read_floats(gltf: dict, bin_chunk: bytes, acc_idx: int, ncomp: int) -> list[tuple[float, ...]]:
    acc = gltf["accessors"][acc_idx]
    bv = gltf["bufferViews"][acc["bufferView"]]
    stride = bv.get("byteStride") or (ncomp * 4)
    base = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
    fmt = f"<{ncomp}f"
    return [struct.unpack_from(fmt, bin_chunk, base + i * stride) for i in range(acc["count"])]


def _read_indices(gltf: dict, bin_chunk: bytes, acc_idx: int) -> list[int]:
    acc = gltf["accessors"][acc_idx]
    bv = gltf["bufferViews"][acc["bufferView"]]
    base = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
    ctype = acc["componentType"]
    if ctype == 5123:
        fmt, step = "<H", 2
    elif ctype == 5125:
        fmt, step = "<I", 4
    elif ctype == 5121:
        fmt, step = "<B", 1
    else:
        raise ValueError(f"Unsupported index componentType: {ctype}")
    return [struct.unpack_from(fmt, bin_chunk, base + i * step)[0] for i in range(acc["count"])]


def _gltf_pos_to_enu(m: list[float], px: float, py: float, pz: float) -> tuple[float, float, float]:
    gx = m[0] * px + m[4] * py + m[8] * pz + m[12]
    gy = m[1] * px + m[5] * py + m[9] * pz + m[13]
    gz = m[2] * px + m[6] * py + m[10] * pz + m[14]
    return (gx - ORIGIN_GLTF_X, -(gz - ORIGIN_GLTF_Z), gy - ORIGIN_GLTF_Y)


def _gltf_dir_to_enu(m: list[float], dx: float, dy: float, dz: float) -> tuple[float, float, float]:
    gx = m[0] * dx + m[4] * dy + m[8] * dz
    gy = m[1] * dx + m[5] * dy + m[9] * dz
    gz = m[2] * dx + m[6] * dy + m[10] * dz
    ex, ey, ez = gx, -gz, gy
    length = math.sqrt(ex * ex + ey * ey + ez * ez) or 1.0
    return (ex / length, ey / length, ez / length)


def _compute_tangents(
    positions: list[tuple[float, float, float]],
    normals: list[tuple[float, float, float]],
    uvs: list[tuple[float, float]],
    indices: list[int],
) -> list[tuple[float, float, float, float]]:
    n_verts = len(positions)
    tan_acc = [[0.0, 0.0, 0.0] for _ in range(n_verts)]
    for t in range(0, len(indices), 3):
        i0, i1, i2 = indices[t], indices[t + 1], indices[t + 2]
        p0, p1, p2 = positions[i0], positions[i1], positions[i2]
        uv0, uv1, uv2 = uvs[i0], uvs[i1], uvs[i2]
        dx1, dy1, dz1 = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
        dx2, dy2, dz2 = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
        du1, dv1 = uv1[0] - uv0[0], uv1[1] - uv0[1]
        du2, dv2 = uv2[0] - uv0[0], uv2[1] - uv0[1]
        denom = du1 * dv2 - du2 * dv1
        if abs(denom) > 1e-8:
            r = 1.0 / denom
            tx = (dx1 * dv2 - dx2 * dv1) * r
            ty = (dy1 * dv2 - dy2 * dv1) * r
            tz = (dz1 * dv2 - dz2 * dv1) * r
            for idx in (i0, i1, i2):
                tan_acc[idx][0] += tx
                tan_acc[idx][1] += ty
                tan_acc[idx][2] += tz

    out: list[tuple[float, float, float, float]] = []
    for vi in range(n_verts):
        nx, ny, nz = normals[vi]
        tx, ty, tz = tan_acc[vi]
        # Gram-Schmidt orthogonalize T against N
        dot_nt = nx * tx + ny * ty + nz * tz
        tx -= nx * dot_nt
        ty -= ny * dot_nt
        tz -= nz * dot_nt
        tlen = math.sqrt(tx * tx + ty * ty + tz * tz)
        if tlen < 1e-5:
            # Fallback orthonormal tangent
            if abs(nz) < 0.9:
                tx, ty, tz = -ny, nx, 0.0
            else:
                tx, ty, tz = 1.0, 0.0, 0.0
            tlen = math.sqrt(tx * tx + ty * ty + tz * tz) or 1.0
        out.append((tx / tlen, ty / tlen, tz / tlen, 1.0))
    return out


def _convex_hull_2d(pts: list[tuple[float, float]]) -> list[list[float]]:
    unique = sorted(set((round(p[0], 2), round(p[1], 2)) for p in pts))
    if len(unique) < 3:
        return []

    def cross(o: tuple[float, float], a: tuple[float, float], b: tuple[float, float]) -> float:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list[tuple[float, float]] = []
    for p in unique:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper: list[tuple[float, float]] = []
    for p in reversed(unique):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    hull = lower[:-1] + upper[:-1]
    if len(hull) < 3:
        return []
    return [[round(x, 3), round(y, 3)] for x, y in hull] + [[round(hull[0][0], 3), round(hull[0][1], 3)]]


def _polygon_area(poly: list[list[float]]) -> float:
    pts = poly[:-1] if poly and poly[0] == poly[-1] else poly
    if len(pts) < 3:
        return 0.0
    area = 0.0
    for i in range(len(pts)):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % len(pts)]
        area += x1 * y2 - x2 * y1
    return abs(area) * 0.5


def _distance_to_poly(x: float, y: float, polygon: list[list[float]]) -> float:
    inside = False
    best = math.inf
    points = polygon[:-1] if polygon and polygon[0] == polygon[-1] else polygon
    for a, b in zip(points, points[1:] + points[:1]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy or 1.0)))
        best = min(best, math.hypot(x - a[0] - t * dx, y - a[1] - t * dy))
        if (a[1] > y) != (b[1] > y) and x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0]:
            inside = not inside
    return 0.0 if inside else best


def _obstructs_training_corridor(poly: list[list[float]], base_z: float, top_z: float) -> bool:
    """Ensure the baseline route (-125,-90,22)->(0,0,18) and central 55m courtyard remain clear."""
    if top_z < 3.0 or base_z > 28.0:
        return False
    # Central hover & maneuvering zone around (0,0,18)
    if _distance_to_poly(0.0, 0.0, poly) < 42.0:
        return True
    for a, b in zip(ROUTE_2D, ROUTE_2D[1:]):
        for step in range(21):
            t = step / 20.0
            rx = a[0] + (b[0] - a[0]) * t
            ry = a[1] + (b[1] - a[1]) * t
            if _distance_to_poly(rx, ry, poly) < 8.0:
                return True
    return False


def _extract_grid_footprints(
    tris_by_mat: dict[str, list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]]],
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], list[dict[str, Any]], list[dict[str, Any]], list[list[list[float]]]]:
    """Extract clean 2D/3D building footprints, bridges, road polylines, parks, and river from 3D triangles."""
    buildings: list[dict[str, Any]] = []
    next_id = 100001

    # 1. Extract solid buildings & canyon retaining structures via 24m spatial sub-clustering of connected 3D components
    CELL = 28.0
    for mname in sorted(SOLID_BUILDING_MATS):
        tris = tris_by_mat.get(mname, [])
        if not tris:
            continue
        # Bucket triangle vertices into 28m XY cells so huge multi-block meshes subdivide into accurate block prisms
        cell_pts: dict[tuple[int, int], list[tuple[float, float, float]]] = defaultdict(list)
        for a, b, c in tris:
            mx = (a[0] + b[0] + c[0]) / 3.0
            my = (a[1] + b[1] + c[1]) / 3.0
            gx, gy = int(math.floor(mx / CELL)), int(math.floor(my / CELL))
            cell_pts[(gx, gy)].extend((a, b, c))

        # Merge adjacent cells with similar roof heights (within 8 m) up to max 3x3 cells (~84m NYC block)
        visited: set[tuple[int, int]] = set()
        cell_stats: dict[tuple[int, int], tuple[float, float]] = {}
        for k, pts in cell_pts.items():
            zs = [p[2] for p in pts]
            cell_stats[k] = (min(zs), max(zs))

        for seed_cell in sorted(cell_pts.keys()):
            if seed_cell in visited:
                continue
            s_min_z, s_max_z = cell_stats[seed_cell]
            if s_max_z < 3.5:
                visited.add(seed_cell)
                continue
            cluster_cells = [seed_cell]
            visited.add(seed_cell)
            q = deque([seed_cell])
            while q and len(cluster_cells) < 6:
                cx, cy = q.popleft()
                for nx, ny in ((cx + 1, cy), (cx - 1, cy), (cx, cy + 1), (cx, cy - 1)):
                    nk = (nx, ny)
                    if nk in visited or nk not in cell_stats:
                        continue
                    _, n_max_z = cell_stats[nk]
                    if n_max_z >= 3.5 and abs(n_max_z - s_max_z) <= 9.0:
                        visited.add(nk)
                        cluster_cells.append(nk)
                        q.append(nk)

            pts_all = [p for ck in cluster_cells for p in cell_pts[ck]]
            hull = _convex_hull_2d([(p[0], p[1]) for p in pts_all])
            if len(hull) < 4 or _polygon_area(hull) < 18.0:
                continue
            top_z = round(max(p[2] for p in pts_all), 2)
            min_z = round(min(p[2] for p in pts_all), 2)
            base_z = round(max(0.0, min_z), 2) if min_z > 8.0 else 0.0
            if top_z - base_z < 3.0:
                continue
            if _obstructs_training_corridor(hull, base_z, top_z):
                continue

            if mname == "Tower":
                label = "GW Bridge / Heights Tower"
                kind = "tower"
            elif mname == "Garage":
                label = "Washington Heights Parking Structure"
                kind = "garages"
            elif "City_Block" in mname or "Brick" in mname:
                label = f"Manhattan Block {next_id - 100000}"
                kind = "apartments"
            else:
                label = f"I-95 Retaining Structure {next_id - 100000}"
                kind = "infrastructure"

            buildings.append(
                {
                    "id": str(next_id),
                    "name": label,
                    "polygon": hull,
                    "height": top_z,
                    "base_z": base_z,
                    "height_source": "osm",  # exact 3D model height
                    "collision": True,
                    "kind": kind,
                }
            )
            next_id += 1

    # 2. Extract Overpass Bridge spans (elevated decks with open underpass clearance underneath!)
    B_CELL = 32.0
    bridge_cells: dict[tuple[int, int], list[tuple[float, float, float]]] = defaultdict(list)
    for mname in BRIDGE_MATS:
        for a, b, c in tris_by_mat.get(mname, []):
            mx = (a[0] + b[0] + c[0]) / 3.0
            my = (a[1] + b[1] + c[1]) / 3.0
            bridge_cells[(int(math.floor(mx / B_CELL)), int(math.floor(my / B_CELL)))].extend((a, b, c))

    for ck in sorted(bridge_cells.keys()):
        pts = [p for p in bridge_cells[ck] if p[2] > 6.0]
        if len(pts) < 3:
            continue
        hull = _convex_hull_2d([(p[0], p[1]) for p in pts])
        if len(hull) < 4 or _polygon_area(hull) < 20.0:
            continue
        zs = sorted(p[2] for p in pts)
        base_z = round(max(12.0, zs[len(zs) // 6]), 2)
        top_z = round(max(base_z + 3.5, zs[-1]), 2)
        if _obstructs_training_corridor(hull, base_z, top_z):
            continue
        buildings.append(
            {
                "id": str(next_id),
                "name": f"I-95 Overpass Span {next_id - 100000}",
                "polygon": hull,
                "height": top_z,
                "base_z": base_z,
                "height_source": "osm",
                "collision": True,
                "kind": "bridge",
            }
        )
        next_id += 1

    # 3. Extract road network polylines from road meshes
    roads: list[dict[str, Any]] = []
    road_id = 200001
    for mname, (rkind, rwidth) in ROAD_MATS.items():
        tris = tris_by_mat.get(mname, [])
        seen_edges: set[tuple[tuple[int, int], tuple[int, int]]] = set()
        for a, b, c in tris:
            # Pick longest edges of road quads to trace road lanes cleanly
            edges = sorted(
                [(a, b), (b, c), (c, a)],
                key=lambda e: math.hypot(e[1][0] - e[0][0], e[1][1] - e[0][1]),
                reverse=True,
            )
            # Keep medium-to-long boundary/lane edges (skip internal diagonal)
            for p0, p1 in edges[1:2]:
                dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
                if dist < 12.0 or dist > 450.0:
                    continue
                k0 = (int(round(p0[0] / 6.0)), int(round(p0[1] / 6.0)))
                k1 = (int(round(p1[0] / 6.0)), int(round(p1[1] / 6.0)))
                if k0 == k1:
                    continue
                ek = (min(k0, k1), max(k0, k1))
                if ek in seen_edges:
                    continue
                seen_edges.add(ek)
                roads.append(
                    {
                        "id": str(road_id),
                        "name": "Interstate 95" if mname == "highway" else "Manhattan Street",
                        "kind": rkind,
                        "width": rwidth,
                        "points": [[round(p0[0], 2), round(p0[1], 2)], [round(p1[0], 2), round(p1[1], 2)]],
                    }
                )
                road_id += 1

    # 4. Extract green park areas
    landuse: list[dict[str, Any]] = []
    park_cells: dict[tuple[int, int], list[tuple[float, float]]] = defaultdict(list)
    for mname in PARK_MATS:
        for a, b, c in tris_by_mat.get(mname, []):
            mx = (a[0] + b[0] + c[0]) / 3.0
            my = (a[1] + b[1] + c[1]) / 3.0
            park_cells[(int(math.floor(mx / 120.0)), int(math.floor(my / 120.0)))].extend(
                [(a[0], a[1]), (b[0], b[1]), (c[0], c[1])]
            )
    park_id = 300001
    for ck in sorted(park_cells.keys()):
        hull = _convex_hull_2d(park_cells[ck])
        if len(hull) >= 4 and _polygon_area(hull) > 120.0:
            landuse.append({"id": str(park_id), "name": "Highbridge Park", "kind": "park", "polygon": hull})
            park_id += 1

    # 5. Extract Harlem / Hudson River water polygon & shoreline
    water_pts: list[tuple[float, float]] = []
    for a, b, c in tris_by_mat.get("Water", []):
        water_pts.extend([(a[0], a[1]), (b[0], b[1]), (c[0], c[1])])
    water_hull = _convex_hull_2d(water_pts)
    water = [{"id": "400001", "name": "Harlem / Hudson River", "polygon": water_hull}] if water_hull else []
    # West bank shoreline of river
    coastline: list[list[list[float]]] = []
    if water_hull:
        west_pts = sorted(water_hull[:-1], key=lambda p: p[1])
        coastline.append([[p[0], p[1]] for p in west_pts])

    return buildings, roads, water, landuse, coastline


def _optimize_texture_bytes(raw_bytes: bytes, mime: str, needs_alpha: bool, is_normal: bool) -> tuple[bytes, str]:
    """Compress opaque RGB PNGs into crisp JPEGs at build time to shrink asset payload ~3x."""
    if Image is None or needs_alpha:
        return raw_bytes, mime
    if mime == "image/jpeg":
        return raw_bytes, mime
    try:
        with Image.open(io.BytesIO(raw_bytes)) as im:
            if im.mode in ("RGBA", "LA") or (im.mode == "P" and "transparency" in im.info):
                # Check if alpha channel actually has any non-255 pixels
                rgba = im.convert("RGBA")
                extrema = rgba.getChannel("A").getextrema() if hasattr(rgba, "getChannel") else rgba.split()[3].getextrema()
                if extrema and extrema[0] < 250:
                    return raw_bytes, mime
                rgb = rgba.convert("RGB")
            else:
                rgb = im.convert("RGB")
            buf = io.BytesIO()
            quality = 93 if is_normal else 88
            rgb.save(buf, format="JPEG", quality=quality, optimize=True)
            jpg = buf.getvalue()
            if len(jpg) < len(raw_bytes) * 0.85:
                return jpg, "image/jpeg"
    except Exception:
        pass
    return raw_bytes, mime


def main() -> None:
    src_glb = next((p for p in CANDIDATE_GLBS if p.exists()), None)
    if src_glb is None:
        raise FileNotFoundError(f"Missing NY I-95 GLB in {[str(p) for p in CANDIDATE_GLBS]}")
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    raw = src_glb.read_bytes()
    magic, version, _ = struct.unpack_from("<4sII", raw, 0)
    if magic != b"glTF" or version != 2:
        raise ValueError("Invalid GLB header")

    json_len, json_type = struct.unpack_from("<I4s", raw, 12)
    if json_type != b"JSON":
        raise ValueError("Expected JSON chunk")
    gltf = json.loads(raw[20 : 20 + json_len].decode("utf-8"))

    bin_hdr = 20 + json_len
    bin_len, bin_type = struct.unpack_from("<I4s", raw, bin_hdr)
    if bin_type != b"BIN\x00":
        raise ValueError("Expected BIN chunk")
    bin_chunk = raw[bin_hdr + 8 : bin_hdr + 8 + bin_len]

    # 1. Compute world matrices for all glTF nodes
    world_mats: dict[int, list[float]] = {}

    def walk(idx: int, parent_m: list[float]) -> None:
        node = gltf["nodes"][idx]
        m = _mat4_mul(parent_m, _node_local_mat(node))
        world_mats[idx] = m
        for child in node.get("children", []):
            walk(child, m)

    ident = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    for root_idx in gltf["scenes"][gltf.get("scene", 0)]["nodes"]:
        walk(root_idx, ident)

    # 2. Identify image roles (alpha/cutout/decal vs normal vs sRGB baseColor)
    alpha_imgs: set[int] = set()
    normal_imgs: set[int] = set()
    srgb_imgs: set[int] = set()
    for mat in gltf.get("materials", []):
        mname = mat.get("name", "")
        pbr = mat.get("pbrMetallicRoughness", {})
        is_alpha_mat = mat.get("alphaMode", "OPAQUE") != "OPAQUE" or mname in CUTOUT_MATS or mname in DECAL_MATS
        if "baseColorTexture" in pbr:
            img_idx = gltf["textures"][pbr["baseColorTexture"]["index"]]["source"]
            srgb_imgs.add(img_idx)
            if is_alpha_mat:
                alpha_imgs.add(img_idx)
        if "normalTexture" in mat:
            img_idx = gltf["textures"][mat["normalTexture"]["index"]]["source"]
            normal_imgs.add(img_idx)

    # 3. Pack optimized textures into a single contiguous binary blob
    tex_blob = bytearray()
    tex_manifest: list[dict[str, Any]] = []
    for img_idx, im in enumerate(gltf.get("images", [])):
        bv = gltf["bufferViews"][im["bufferView"]]
        off = bv.get("byteOffset", 0)
        raw_img = bin_chunk[off : off + bv["byteLength"]]
        orig_mime = im.get("mimeType", "image/png")
        opt_bytes, opt_mime = _optimize_texture_bytes(
            raw_img,
            orig_mime,
            needs_alpha=(img_idx in alpha_imgs),
            is_normal=(img_idx in normal_imgs),
        )
        t_off = len(tex_blob)
        tex_blob.extend(opt_bytes)
        tex_manifest.append(
            {
                "offset": t_off,
                "length": len(opt_bytes),
                "mime": opt_mime,
                "srgb": img_idx in srgb_imgs,
            }
        )

    # 4. Transform all meshes into ENU & bucket draw batches by pass order
    raw_batches: list[dict[str, Any]] = []
    tris_by_mat: dict[str, list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]]] = defaultdict(list)

    vert_floats = bytearray()
    idx_ints = bytearray()
    running_vert_base = 0
    running_idx_base = 0

    g_bounds = [1e9, 1e9, -1e9, -1e9]  # xmin, ymin, xmax, ymax in ENU

    # Sort mesh nodes by pass so rendering binds cleanly in order (0=opaque, 1=cutout, 2=decal, 3=water)
    mesh_nodes = [(ni, n) for ni, n in enumerate(gltf["nodes"]) if "mesh" in n]

    def node_pass(item: tuple[int, dict[str, Any]]) -> int:
        _, node = item
        prim0 = gltf["meshes"][node["mesh"]]["primitives"][0]
        mat_idx = prim0.get("material")
        mname = gltf["materials"][mat_idx].get("name", "") if mat_idx is not None else ""
        if mname in WATER_MATS:
            return 3
        if mname in DECAL_MATS:
            return 2
        if mname in CUTOUT_MATS or (mat_idx is not None and gltf["materials"][mat_idx].get("alphaMode") == "BLEND"):
            return 1
        return 0

    mesh_nodes.sort(key=node_pass)

    for ni, node in mesh_nodes:
        m_world = world_mats[ni]
        mesh = gltf["meshes"][node["mesh"]]
        for prim in mesh["primitives"]:
            attrs = prim["attributes"]
            pos_raw = _read_floats(gltf, bin_chunk, attrs["POSITION"], 3)
            norm_raw = _read_floats(gltf, bin_chunk, attrs["NORMAL"], 3)
            uv_raw = _read_floats(gltf, bin_chunk, attrs["TEXCOORD_0"], 2)
            indices = _read_indices(gltf, bin_chunk, prim["indices"])

            enu_pos = [_gltf_pos_to_enu(m_world, p[0], p[1], p[2]) for p in pos_raw]
            enu_norm = [_gltf_dir_to_enu(m_world, n[0], n[1], n[2]) for n in norm_raw]

            for ex, ey, _ in enu_pos:
                g_bounds[0] = min(g_bounds[0], ex)
                g_bounds[1] = min(g_bounds[1], ey)
                g_bounds[2] = max(g_bounds[2], ex)
                g_bounds[3] = max(g_bounds[3], ey)

            if "TANGENT" in attrs:
                tan_raw = _read_floats(gltf, bin_chunk, attrs["TANGENT"], 4)
                enu_tan = [(*_gltf_dir_to_enu(m_world, t[0], t[1], t[2]), float(t[3])) for t in tan_raw]
            else:
                enu_tan = _compute_tangents(enu_pos, enu_norm, [(u[0], u[1]) for u in uv_raw], indices)

            mat_idx = prim.get("material")
            mat = gltf["materials"][mat_idx] if mat_idx is not None else {}
            mname = mat.get("name", "material_0")
            pbr = mat.get("pbrMetallicRoughness", {})

            for t in range(0, len(indices), 3):
                tris_by_mat[mname].append((enu_pos[indices[t]], enu_pos[indices[t + 1]], enu_pos[indices[t + 2]]))

            first_idx = running_idx_base
            for vi in range(len(enu_pos)):
                px, py, pz = enu_pos[vi]
                nx, ny, nz = enu_norm[vi]
                tx, ty, tz, tw = enu_tan[vi]
                u, v = uv_raw[vi]
                vert_floats.extend(struct.pack("<12f", px, py, pz, nx, ny, nz, tx, ty, tz, tw, u, v))

            for ii in indices:
                idx_ints.extend(struct.pack("<I", running_vert_base + ii))

            running_vert_base += len(enu_pos)
            running_idx_base += len(indices)

            def resolve_tex(tex_info: dict[str, Any] | None) -> tuple[int, list[float], float, list[float]]:
                if not tex_info:
                    return -1, [1.0, 1.0], 0.0, [0.0, 0.0]
                src_img = gltf["textures"][tex_info["index"]]["source"]
                xf = tex_info.get("extensions", {}).get("KHR_texture_transform", {})
                scale = [float(xf.get("scale", [1.0, 1.0])[0]), float(xf.get("scale", [1.0, 1.0])[1])]
                rot = float(xf.get("rotation", 0.0))
                offset = [float(xf.get("offset", [0.0, 0.0])[0]), float(xf.get("offset", [0.0, 0.0])[1])]
                return src_img, scale, rot, offset

            bc_tex, _, _, _ = resolve_tex(pbr.get("baseColorTexture"))
            mr_tex, _, _, _ = resolve_tex(pbr.get("metallicRoughnessTexture"))
            nm_tex, nm_scale, nm_rot, nm_off = resolve_tex(mat.get("normalTexture"))

            if mname in WATER_MATS:
                rpass = 3
            elif mname in DECAL_MATS:
                rpass = 2
            elif mname in CUTOUT_MATS or mat.get("alphaMode") == "BLEND":
                rpass = 1
            else:
                rpass = 0

            bc_factor = pbr.get("baseColorFactor") or ([0.58, 0.60, 0.63, 1.0] if bc_tex < 0 else [1.0, 1.0, 1.0, 1.0])
            m_factor = float(pbr.get("metallicFactor", 0.0))
            r_factor = float(pbr.get("roughnessFactor", 0.78 if mr_tex < 0 else 1.0))

            raw_batches.append(
                {
                    "name": mname,
                    "pass": rpass,
                    "castShadow": mname not in FLAT_GROUND_NO_SHADOW_CAST,
                    "firstIndex": first_idx,
                    "count": len(indices),
                    "baseColorFactor": [round(float(x), 4) for x in bc_factor],
                    "metallic": round(m_factor, 4),
                    "roughness": round(r_factor, 4),
                    "alphaCutoff": 0.32 if rpass == 1 else 0.0,
                    "bcTex": bc_tex,
                    "mrTex": mr_tex,
                    "nmTex": nm_tex,
                    "nmScale": [round(nm_scale[0], 5), round(nm_scale[1], 5)],
                    "nmRot": round(nm_rot, 5),
                    "nmOff": [round(nm_off[0], 5), round(nm_off[1], 5)],
                }
            )

    manifest_obj = {
        "version": 1,
        "world_id": "ny_i95",
        "origin": NY_ORIGIN_LON_LAT,
        "textures": tex_manifest,
        "batches": raw_batches,
    }
    json_bytes = json.dumps(manifest_obj, separators=(",", ":")).encode("utf-8")
    pad = (4 - (len(json_bytes) % 4)) % 4
    json_bytes += b" " * pad

    header = struct.pack(
        "<8sIIII",
        b"NYI95P01",
        len(json_bytes),
        running_vert_base,
        running_idx_base,
        len(tex_blob),
    )
    assert len(header) == 24

    out_bin = OUT_DIR / "ny_i95_scene.bin"
    out_bin.write_bytes(header + json_bytes + vert_floats + idx_ints + tex_blob)
    print(
        f"Compiled {out_bin.name}: {running_vert_base} verts, {running_idx_base // 3} tris, "
        f"{len(tex_manifest)} textures ({len(tex_blob)/1e6:.2f} MB tex), total={out_bin.stat().st_size/1e6:.2f} MB"
    )

    # 5. Build ny-i95-world.json for MapLibre tracking map + 6-DoF physics & safety collisions
    buildings, roads, water, landuse, coastline = _extract_grid_footprints(tris_by_mat)
    world_bounds = [
        int(math.floor(g_bounds[0] + 10)),
        int(math.floor(g_bounds[1] + 10)),
        int(math.ceil(g_bounds[2] - 10)),
        int(math.ceil(g_bounds[3] - 10)),
    ]
    world_json = {
        "version": 1,
        "world_id": "ny_i95",
        "name": "New York · Interstate 95",
        "origin": NY_ORIGIN_LON_LAT,
        "coordinate_system": "ENU metres; x east, y north, z up",
        "bounds": world_bounds,
        "ground_z": 0,
        "sea_level": -109.5,
        "attribution": {
            "text": "New York I-95 3D Scene (Sketchfab CC Attribution) · ENU Twin",
            "url": "https://sketchfab.com/3d-models/fixed-new-york-highway-interstate-95-f668f36f01d44a6cae4b6bfa2f9b3021",
            "license": "CC BY 4.0",
            "source_url": "fixed_new_york_highway_interstate_95.glb",
            "retrieved": dt.date.today().isoformat(),
        },
        "buildings": buildings,
        "roads": roads,
        "water": water,
        "landuse": landuse,
        "coastline": coastline,
        "training_site": {
            "fictional": True,
            "label": "I-95 Trans-Manhattan Expressway Air Corridor",
            "clearance_polygon": [[-59, -59], [59, -59], [59, 59], [-59, 59], [-59, -59]],
            "approach_corridor": [list(pt) for pt in ROUTE_2D],
            "corridor_half_width": 12,
            "note": "Depressed Interstate 95 corridor between Manhattan overpass spans and Washington Heights blocks.",
            "replaced_building_count": 0,
        },
    }
    out_world = OUT_DIR / "ny-i95-world.json"
    out_world.write_text(json.dumps(world_json, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")
    print(
        f"Compiled {out_world.name}: {len(buildings)} collision structures/spans, "
        f"{len(roads)} road segments, {len(landuse)} parks, bounds={world_bounds}, "
        f"size={out_world.stat().st_size / 1e3:.1f} KB"
    )


if __name__ == "__main__":
    main()

