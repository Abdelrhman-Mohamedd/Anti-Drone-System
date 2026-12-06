"""Shared, offline geographic definitions used by rendering and collision checks."""
from __future__ import annotations

from functools import lru_cache
import json
import math
from pathlib import Path
from typing import Any

ORIGIN = (-73.9385, 40.8472)  # NYC I-95 Washington Heights [longitude, latitude]
NY_I95_ORIGIN = ORIGIN
METERS_PER_DEGREE = 111319.490793
ASSETS_DIR = Path(__file__).resolve().parent / 'web/static/assets'
NY_WORLD_PATH = ASSETS_DIR / 'ny-i95-world.json'

WORLDS: dict[str, dict[str, Any]] = {
    'ny_i95': {
        'world_id': 'ny_i95',
        'name': 'New York · Interstate 95',
        'origin': NY_I95_ORIGIN,
        'path': NY_WORLD_PATH,
        'world_url': '/assets/ny-i95-world.json',
        'scene_bin_url': '/assets/ny_i95_scene.bin',
        'height_note': '3D building and overpass elevations extracted directly from the NY I-95 ENU mesh.',
    },
}


def _spec(world_id: str = 'ny_i95') -> dict[str, Any]:
    if world_id not in WORLDS:
        raise ValueError(f'Unknown geographic world: {world_id}')
    return WORLDS[world_id]


def to_geographic(x: float, y: float, world_id: str = 'ny_i95') -> tuple[float, float]:
    """Convert local east/north metres to longitude/latitude at the active world origin."""
    origin = _spec(world_id)['origin']
    return (origin[0] + x / (METERS_PER_DEGREE * math.cos(math.radians(origin[1]))),
            origin[1] + y / METERS_PER_DEGREE)


def to_local(lon: float, lat: float, world_id: str = 'ny_i95') -> tuple[float, float]:
    origin = _spec(world_id)['origin']
    return ((lon - origin[0]) * METERS_PER_DEGREE * math.cos(math.radians(origin[1])),
            (lat - origin[1]) * METERS_PER_DEGREE)


@lru_cache(maxsize=4)
def load_world(world_id: str = 'ny_i95') -> dict:
    """Load the versioned bundled extract once; no runtime network requests."""
    spec = _spec(world_id)
    world = json.loads(spec['path'].read_text(encoding='utf-8'))
    if world.get('version') != 1 or world.get('origin') != list(spec['origin']):
        raise ValueError(f"Unsupported or mismatched {spec['name']} world data")
    return world


@lru_cache(maxsize=4)
def _terrain_grid(world_id):
    grid = {}
    for a, b, c in load_world(world_id).get('terrain_triangles', []):
        dx, dy, dz = (b[i] - a[i] for i in range(3))
        ex, ey, ez = (c[i] - a[i] for i in range(3))
        det = dx * ey - dy * ex
        if abs(det) < 1e-7:
            continue
        face = (*a, ey / det, -ex / det, -dy / det, dx / det, dz, ez)
        for ix in range(math.floor(min(a[0], b[0], c[0])/32), math.floor(max(a[0], b[0], c[0])/32)+1):
            for iy in range(math.floor(min(a[1], b[1], c[1])/32), math.floor(max(a[1], b[1], c[1])/32)+1):
                grid.setdefault((ix, iy), []).append(face)
    return grid


def terrain_height(x, y, world_id='ny_i95'):
    """Highest solid ground under this point in the local vertical datum."""
    height = 0.0
    faces = _terrain_grid(world_id).get((math.floor(x/32), math.floor(y/32)), ())
    for ax, ay, az, ux, uy, vx, vy, dz, ez in faces:
        u = (x-ax)*ux + (y-ay)*uy
        v = (x-ax)*vx + (y-ay)*vy
        if u >= -1e-7 and v >= -1e-7 and u+v <= 1.0000001:
            height = max(height, az+u*dz+v*ez)
    return height


def geography_metadata(world_id: str = 'ny_i95') -> dict:
    spec = _spec(world_id)
    world = load_world(world_id)
    return {
        'world_id': spec['world_id'],
        'available_worlds': ['ny_i95'],
        'name': spec['name'],
        'origin': list(spec['origin']),
        'coordinate_system': world['coordinate_system'],
        'world_url': spec['world_url'],
        'scene_bin_url': spec['scene_bin_url'],
        'ground_z': world.get('ground_z', 0),
        'sea_level': world.get('sea_level', -1.2),
        'attribution': world['attribution'],
        'training_site': world['training_site'],
        'building_count': len(world['buildings']),
        'height_note': spec['height_note'],
    }


def _nearest_footprint_edge(x: float, y: float, polygon: list):
    """Return signed distance, vector from boundary to point, and nearest edge."""
    inside = False
    best = math.inf
    offset = edge = (0.0, 0.0)
    for i, a in enumerate(polygon):
        b = polygon[(i + 1) % len(polygon)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        length_sq = dx * dx + dy * dy
        if not length_sq:
            continue
        t = max(0, min(1, ((x - a[0]) * dx + (y - a[1]) * dy) / length_sq))
        ox, oy = x - a[0] - t * dx, y - a[1] - t * dy
        squared = ox * ox + oy * oy
        if squared < best:
            best, offset, edge = squared, (ox, oy), (dx, dy)
        if (a[1] > y) != (b[1] > y) and x < dx * (y - a[1]) / dy + a[0]:
            inside = not inside
    distance = math.sqrt(best)
    return (-distance if inside else distance), offset, edge


def distance_to_footprint(x: float, y: float, polygon: list) -> float:
    """Horizontal distance to a closed footprint, zero inside (including edges)."""
    distance, _, _ = _nearest_footprint_edge(x, y, polygon)
    return max(0.0, distance)


def footprint_wall_normal(x: float, y: float, polygon: list):
    """Signed clearance and outward unit normal, including at an edge or vertex."""
    distance, (ox, oy), (dx, dy) = _nearest_footprint_edge(x, y, polygon)
    if abs(distance) > 1e-10:
        return distance, ox / distance, oy / distance
    # Exactly on an edge, its outward side depends on the ring winding.
    area2 = sum(a[0] * b[1] - a[1] * b[0] for a, b in zip(polygon, polygon[1:] + polygon[:1]))
    length = math.hypot(dx, dy)
    direction = 1 if area2 >= 0 else -1
    return distance, direction * dy / length, -direction * dx / length


@lru_cache(maxsize=16)
def nearby_collision_buildings(half_size: float = 1220, world_id: str = 'ny_i95') -> tuple[dict, ...]:
    """Only include footprints near the containment area in the physics hot path."""
    return tuple(b for b in load_world(world_id)['buildings'] if b.get('collision') and
                 min(p[0] for p in b['polygon']) <= half_size and
                 max(p[0] for p in b['polygon']) >= -half_size and
                 min(p[1] for p in b['polygon']) <= half_size and
                 max(p[1] for p in b['polygon']) >= -half_size)
