"""Shared, offline geographic definitions used by rendering and collision checks."""
from __future__ import annotations

from functools import lru_cache
import json
import math
from pathlib import Path
from typing import Any

ORIGIN = (32.302, 31.265)  # Port Said [longitude, latitude]
NY_I95_ORIGIN = (-73.9385, 40.8472)  # NYC I-95 Washington Heights [longitude, latitude]
METERS_PER_DEGREE = 111319.490793
ASSETS_DIR = Path(__file__).resolve().parent / 'web/static/assets'
WORLD_PATH = ASSETS_DIR / 'port-said-world.json'
NY_WORLD_PATH = ASSETS_DIR / 'ny-i95-world.json'

WORLDS: dict[str, dict[str, Any]] = {
    'port_said': {
        'world_id': 'port_said',
        'name': 'Port Said coast',
        'origin': ORIGIN,
        'path': WORLD_PATH,
        'world_url': '/assets/port-said-world.json',
        'scene_bin_url': None,
        'height_note': 'Building heights without OSM height/level tags are estimated.',
    },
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


def _spec(world_id: str = 'port_said') -> dict[str, Any]:
    if world_id not in WORLDS:
        raise ValueError(f'Unknown geographic world: {world_id}')
    return WORLDS[world_id]


def to_geographic(x: float, y: float, world_id: str = 'port_said') -> tuple[float, float]:
    """Convert local east/north metres to longitude/latitude at the active world origin."""
    origin = _spec(world_id)['origin']
    return (origin[0] + x / (METERS_PER_DEGREE * math.cos(math.radians(origin[1]))),
            origin[1] + y / METERS_PER_DEGREE)


def to_local(lon: float, lat: float, world_id: str = 'port_said') -> tuple[float, float]:
    origin = _spec(world_id)['origin']
    return ((lon - origin[0]) * METERS_PER_DEGREE * math.cos(math.radians(origin[1])),
            (lat - origin[1]) * METERS_PER_DEGREE)


@lru_cache(maxsize=4)
def load_world(world_id: str = 'port_said') -> dict:
    """Load the versioned bundled extract once; no runtime network requests."""
    spec = _spec(world_id)
    world = json.loads(spec['path'].read_text(encoding='utf-8'))
    if world.get('version') != 1 or world.get('origin') != list(spec['origin']):
        raise ValueError(f"Unsupported or mismatched {spec['name']} world data")
    return world


def geography_metadata(world_id: str = 'port_said') -> dict:
    spec = _spec(world_id)
    world = load_world(world_id)
    return {
        'world_id': spec['world_id'],
        'available_worlds': ['ny_i95', 'port_said'],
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


def distance_to_footprint(x: float, y: float, polygon: list) -> float:
    """Horizontal distance to a closed footprint, zero inside (including edges)."""
    inside = False
    best = math.inf
    points = polygon[:-1] if polygon and polygon[0] == polygon[-1] else polygon
    for a, b in zip(points, points[1:] + points[:1]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = max(0, min(1, ((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy or 1)))
        best = min(best, math.hypot(x - a[0] - t * dx, y - a[1] - t * dy))
        if (a[1] > y) != (b[1] > y) and x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0]:
            inside = not inside
    return 0.0 if inside else best


@lru_cache(maxsize=16)
def nearby_collision_buildings(half_size: float = 170, world_id: str = 'port_said') -> tuple[dict, ...]:
    """Only include footprints near the containment area in the physics hot path."""
    return tuple(b for b in load_world(world_id)['buildings'] if b.get('collision') and
                 min(p[0] for p in b['polygon']) <= half_size and
                 max(p[0] for p in b['polygon']) >= -half_size and
                 min(p[1] for p in b['polygon']) <= half_size and
                 max(p[1] for p in b['polygon']) >= -half_size)
