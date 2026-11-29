"""Build the bundled, attributed Port Said ENU scene from an OpenStreetMap extract.

Run with --input an Overpass JSON or OSM XML file to rebuild without networking.
The central fictional training enclosure and approach corridor deliberately replace
the local mapped structures; the rest of the extract keeps its mapped footprint.
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import math
from pathlib import Path
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET

ORIGIN = (32.302, 31.265)
METERS_PER_DEGREE = 111319.490793
BOUNDS = (31.259, 32.295, 31.272, 32.309)
ROUTE = [(-125, -90), (-80, -60), (-40, -25), (-10, -10), (0, 0)]
OUTPUT = Path(__file__).resolve().parents[1] / "anti_drone/web/static/assets/port-said-world.json"


def local_position(lon: float, lat: float) -> list[float]:
    return [round((lon - ORIGIN[0]) * METERS_PER_DEGREE * math.cos(math.radians(ORIGIN[1])), 3),
            round((lat - ORIGIN[1]) * METERS_PER_DEGREE, 3)]


def segment_distance(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(0, min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy or 1)))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def touches_training_area(points):
    """Reserve a reproducible virtual facility/route while retaining the city beyond."""
    for p in points:
        if max(abs(p[0]), abs(p[1])) < 59:
            return True
        if min(segment_distance(p, a, b) for a, b in zip(ROUTE, ROUTE[1:])) < 12:
            return True
    return False


def clip_segment(a, b, bounds):
    xmin, ymin, xmax, ymax = bounds
    dx, dy = b[0] - a[0], b[1] - a[1]
    start, end = 0.0, 1.0
    for p, q in ((-dx, a[0] - xmin), (dx, xmax - a[0]), (-dy, a[1] - ymin), (dy, ymax - a[1])):
        if p == 0:
            if q < 0:
                return None
            continue
        t = q / p
        if p < 0:
            start = max(start, t)
        else:
            end = min(end, t)
        if start > end:
            return None
    return [[round(a[0] + start * dx, 3), round(a[1] + start * dy, 3)],
            [round(a[0] + end * dx, 3), round(a[1] + end * dy, 3)]]


def clip_lines(points, bounds):
    lines = []
    current = []
    for a, b in zip(points, points[1:]):
        segment = clip_segment(a, b, bounds)
        if segment:
            if current and current[-1] == segment[0]:
                current.append(segment[1])
            else:
                if current:
                    lines.append(current)
                current = segment
        elif current:
            lines.append(current)
            current = []
    if current:
        lines.append(current)
    return lines


def xml_elements(data):
    root = ET.fromstring(data)
    nodes = {n.attrib['id']: {'lat': float(n.attrib['lat']), 'lon': float(n.attrib['lon'])} for n in root.findall('node')}
    return [{'id': int(w.attrib['id']), 'tags': {t.attrib['k']: t.attrib['v'] for t in w.findall('tag')},
             'geometry': [nodes[n.attrib['ref']] for n in w.findall('nd') if n.attrib['ref'] in nodes]}
            for w in root.findall('way')]


def numeric(value, fallback):
    try:
        return float(str(value).split(';')[0].replace(' m', '').strip())
    except (ValueError, TypeError):
        return fallback


def build_world(elements, source_url):
    world = {'version': 1, 'origin': list(ORIGIN), 'coordinate_system': 'ENU metres; x east, y north, z up',
             'bounds': [-670, -670, 670, 2250], 'ground_z': 0, 'sea_level': -1.2,
             'attribution': {'text': '© OpenStreetMap contributors', 'url': 'https://www.openstreetmap.org/copyright',
                             'license': 'ODbL 1.0', 'source_url': source_url,
                             'retrieved': dt.date.today().isoformat()},
             'buildings': [], 'roads': [], 'water': [], 'landuse': [], 'coastline': [],
             'training_site': {'fictional': True, 'label': 'Virtual research training enclosure',
                               'clearance_polygon': [[-59, -59], [59, -59], [59, 59], [-59, 59], [-59, -59]],
                               'approach_corridor': ROUTE, 'corridor_half_width': 12,
                               'note': 'Mapped structures in the training enclosure and approach corridor are replaced by the controlled simulation facility.'}}
    removed = 0
    for el in elements:
        tags = el.get('tags', {})
        points = [local_position(p['lon'], p['lat']) for p in el.get('geometry', [])]
        if len(points) < 2:
            continue
        common = {'id': str(el.get('id', '')), 'name': tags.get('name:en', tags.get('name', ''))}
        if 'building' in tags and len(points) >= 4:
            if touches_training_area(points):
                removed += 1
                continue
            height_source = 'osm' if 'height' in tags else 'levels' if 'building:levels' in tags else 'estimated'
            # Missing heights remain estimates, with deterministic floor counts
            # instead of an implausibly uniform skyline. The identifier only
            # selects an illustrative height; it is not evidence of real height.
            kind = tags.get('building', 'yes')
            assumed_levels = 2 if kind in ('industrial', 'warehouse', 'garages', 'shed') else 3 + int(el.get('id', 0)) % 5
            height = numeric(tags.get('height'), numeric(tags.get('building:levels'), assumed_levels) * 3.1)
            world['buildings'].append({**common, 'polygon': points, 'height': round(max(3, min(65, height)), 2),
                                       'height_source': height_source, 'collision': True,
                                       'kind': tags.get('building', 'yes')})
        elif 'highway' in tags:
            kind = tags['highway']
            width = numeric(tags.get('width'), {'primary': 16, 'secondary': 12, 'tertiary': 10,
                                                'residential': 7, 'service': 4, 'footway': 2, 'pedestrian': 5}.get(kind, 7))
            for segment in clip_lines(points, world['bounds']):
                world['roads'].append({**common, 'kind': kind, 'width': max(1.2, min(30, width)), 'points': segment})
        elif tags.get('natural') == 'coastline':
            world['coastline'].extend(clip_lines(points, world['bounds']))
        elif tags.get('natural') == 'water' or tags.get('waterway') == 'riverbank':
            world['water'].append({**common, 'polygon': points})
        elif 'landuse' in tags or tags.get('leisure') in ('park', 'garden'):
            world['landuse'].append({**common, 'kind': tags.get('landuse', tags.get('leisure')), 'polygon': points})
    world['training_site']['replaced_building_count'] = removed
    for i, coast in enumerate(world['coastline']):
        # This extract's westward Mediterranean shoreline has land on its left
        # (south), as defined by OSM's coastline direction convention.
        if coast[0][0] > coast[-1][0]:
            world['water'].append({'id': f'mediterranean-{i}', 'name': 'Mediterranean Sea',
                                   'polygon': coast + [[coast[-1][0], world['bounds'][3]],
                                                        [coast[0][0], world['bounds'][3]], coast[0]]})
    return world


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path)
    parser.add_argument('--extra-input', type=Path, action='append', default=[])
    parser.add_argument('--source-url', default='https://overpass-api.de/api/interpreter')
    parser.add_argument('--out', type=Path, default=OUTPUT)
    args = parser.parse_args()
    if args.input:
        raw = args.input.read_bytes()
    else:
        bbox = ','.join(map(str, BOUNDS))
        query = f'[out:json][timeout:35];(way[building]({bbox});way[highway]({bbox});way[natural=coastline]({bbox});way[natural=water]({bbox});way[landuse]({bbox}););out geom;'
        request = urllib.request.Request(args.source_url, data=urllib.parse.urlencode({'data': query}).encode(), headers={'User-Agent': 'AERIS educational simulator/1.0'})
        with urllib.request.urlopen(request, timeout=50) as response:
            raw = response.read()
    if raw.lstrip().startswith(b'<'):
        elements = xml_elements(raw)
    else:
        elements = json.loads(raw)['elements']
    for extra in args.extra_input:
        raw = extra.read_bytes()
        elements.extend(xml_elements(raw) if raw.lstrip().startswith(b'<') else json.loads(raw)['elements'])
    elements = list({el['id']: el for el in elements}.values())
    world = build_world(elements, args.source_url)
    if not world['buildings'] or not world['roads']:
        raise ValueError('The extract must contain mapped buildings and roads; no fabricated geography will be substituted.')
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(world, ensure_ascii=False, separators=(',', ':')), encoding='utf-8')
    print(f"Saved {len(world['buildings'])} buildings, {len(world['roads'])} roads to {args.out}")


if __name__ == '__main__':
    main()
