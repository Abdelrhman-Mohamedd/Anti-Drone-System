# Port Said geographic reconstruction

The flight scene and map share one bundled dataset, `anti_drone/web/static/assets/port-said-world.json`.
The origin is longitude **32.302**, latitude **31.265**; x is east, y is north and z is up in metres.
The coordinate conversion is a local tangent-plane approximation using the cosine of the origin latitude.
At this small scene extent it is adequate for a visual educational simulator, rather than a surveying system.

The extract contains actual OpenStreetMap building footprints, street polylines, land-use polygons and
the Mediterranean shoreline. It was downloaded from the official OpenStreetMap map API on 2026-11-29.
Attribution: **© OpenStreetMap contributors**, licensed under [ODbL 1.0](https://www.openstreetmap.org/copyright).
The local metre-coordinate extract is a transformed database; the attribution and source URL travel with it.

Buildings preserve footprint positions and use `height` tags, or 3.1 metres per `building:levels` when
available. Missing heights use a clearly identified deterministic **3–7 floor estimate** (two floors
for tagged warehouses/industrial sheds), rather than claiming real building heights. Facade materials, windows,
rooftop details, palms, road widths without width tags, and lighting are illustrative. This is a
geographic reconstruction, not photogrammetry or a claim that every displayed facade is surveyed.

The **virtual research training enclosure**, 118 × 118 metres at the origin, and its approach corridor
replace six mapped structures to preserve the reproducible assignment mission. The protected geofence
remains 100 × 100 metres inside it. The campus obstacles retain the exact backend `SiteGeometry.buildings`
boxes and heights; the route and safety envelope remain the assignment's controlled assumptions.
Neither this enclosure nor its industrial/research buildings represent an actual protected facility.

The main renderer reads only the local JSON asset. The adjacent 3D tracking map renders those same objects
without geographic tiles, so the required simulation works offline. Both consume the same ENU drone
position, altitude, attitude, route and safety bounds, and both expose exact ENU ↔ WGS84 conversion
matching `anti_drone/geography.py`. Explicit start-location selection accepts either local ENU metres or
geographic latitude/longitude and validates world bounds, altitude (`2–60 m`), and `2.0 m` clearance
against all bundled OSM and training-enclosure collision footprints. Diagnostic overlays (trails,
geofence boundaries, and reported ghost position) are off by default for natural presentation. An optional
basemap must not replace this dataset or silently introduce different collision heights.

To regenerate from saved official OSM XML extracts:

```powershell
python scripts/fetch_port_said.py --input work/geography/osm-port-said.xml --extra-input work/geography/osm-port-said-coast.xml --source-url "https://www.openstreetmap.org/api/0.6/map?bbox=32.296,31.260,32.308,31.285"
```

Alternatively omit `--input` to request an Overpass extract. Downloads happen only when this maintenance
script is run; launching or flying the simulator makes no geographic network request.
