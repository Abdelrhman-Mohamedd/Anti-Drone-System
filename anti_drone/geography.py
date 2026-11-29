"""Shared, offline geographic definition used by rendering and collision checks."""
from __future__ import annotations

from functools import lru_cache
import json
import math
from pathlib import Path

ORIGIN = (32.302, 31.265)  # longitude, latitude
METERS_PER_DEGREE = 111319.490793
WORLD_PATH = Path(__file__).resolve().parent / 'web/static/assets/port-said-world.json'


def to_geographic(x: float, y: float) -> tuple[float, float]:
    """Convert local east/north metres to longitude/latitude at the shared origin."""
    return (ORIGIN[0] + x / (METERS_PER_DEGREE * math.cos(math.radians(ORIGIN[1]))),
            ORIGIN[1] + y / METERS_PER_DEGREE)


def to_local(lon: float, lat: float) -> tuple[float, float]:
    return ((lon - ORIGIN[0]) * METERS_PER_DEGREE * math.cos(math.radians(ORIGIN[1])),
            (lat - ORIGIN[1]) * METERS_PER_DEGREE)


@lru_cache(maxsize=1)
def load_world() -> dict:
    """Load the versioned bundled extract once; no runtime network requests."""
    world = json.loads(WORLD_PATH.read_text(encoding='utf-8'))
    if world.get('version') != 1 or world.get('origin') != list(ORIGIN):
        raise ValueError('Unsupported or mismatched Port Said world data')
    return world


def geography_metadata() -> dict:
    world = load_world()
    return {'name': 'Port Said coast', 'origin': list(ORIGIN), 'coordinate_system': world['coordinate_system'],
            'world_url': '/assets/port-said-world.json', 'ground_z': 0,
            'attribution': world['attribution'], 'training_site': world['training_site'],
            'building_count': len(world['buildings']), 'height_note': 'Building heights without OSM height/level tags are estimated.'}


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


@lru_cache(maxsize=8)
def nearby_collision_buildings(half_size: float = 170) -> tuple[dict, ...]:
    """Only include footprints near the containment area in the physics hot path."""
    return tuple(b for b in load_world()['buildings'] if b.get('collision') and
                 min(p[0] for p in b['polygon']) <= half_size and
                 max(p[0] for p in b['polygon']) >= -half_size and
                 min(p[1] for p in b['polygon']) <= half_size and
                 max(p[1] for p in b['polygon']) >= -half_size)
