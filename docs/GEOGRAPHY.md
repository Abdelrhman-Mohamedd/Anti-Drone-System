# New York I-95 Geographic and 3D Model

The bundled `ny_i95_scene.bin` PBR scene and `ny-i95-world.json` geographic twin
are the project's only environment. The original city mesh and an imported refinery share one binary. The ENU
origin is longitude -73.9385, latitude 40.8472; x east, y north, z up in metres.
Physics, navigation conversion, start-position validation, tracking map, and
numerical experiments all use this world.

## Source and attribution

[New York Interstate 95 scene](https://sketchfab.com/3d-models/fixed-new-york-highway-interstate-95-f668f36f01d44a6cae4b6bfa2f9b3021)
is bundled with the recorded CC BY 4.0 attribution. Preserve the attribution in
`ny-i95-world.json` when redistributing. The scene compiler is
`scripts/compile_ny_i95_world.py`; normal operation uses the included compiled
assets and does not require compilation, network access, or extra packages.

Before the refinery import, the city has 112,024 triangles and 47 PBR draw batches. Its twin contains 584
building/infrastructure footprint records and 3,657 road features. Those records
are derived from the mesh; they are not claims about independently surveyed
building counts or heights. Elevated structures carry base/deck heights so the
collision model permits valid underpass flight and blocks deck contact.

## Mission and operating assumptions

The fictional protected zone is 100 by 100 m. The outer simulation safety envelope
is 2,400 by 2,400 m, altitude 2-220 m. Threat identification uses 1,150 m; automatic
effect stopping uses a 15 m perimeter margin. The approach corridor and fictional industrial compound are teaching constructs and do not authorize real flight or site targeting.
The route ends at the airborne imagery objective. The imported Simutrans refinery contributes 158,619 triangles and 180 mesh-derived collision prisms. Flight Studio and the minimap display the same fictional installation. See the [model credits and build notes](REFINERY.md).

## Synchronized 2D map and optional street context

The minimap converts actual simulated ENU reference position to longitude/latitude
with the same origin and scale as 3D. Its arrow converts simulation yaw (counter-
clockwise from east) into map heading (clockwise from north). Reported/spoofed
position is a separate optional diagnostic; it does not move the reference marker.
Clicking the 2D minimap queries the rendered 3D scene surface height
(`surfaceHeightAt`, backed by a NY plateau terrain-hole fallback on the server)
so launch picks always clear elevated New York streets and roofs, while preserving
north-up `pitch: 0, bearing: 0` framing in 2D mode.

The assigned origin locates the artistic scene in New York, but does not establish
surveyed alignment of every mesh street/building with actual geography. Optional
OpenStreetMap raster tiles provide real street context, with approximate model
registration. They are loaded only on explicit opt-in; the default and fallback
remain fully offline. Physics and collision always use the local New York model.
Visible OpenStreetMap attribution and normal browser caching are preserved. There
is no bulk download or prefetch. See the [OSM tile policy](https://operations.osmfoundation.org/policies/tiles/)
and [MapLibre raster source example](https://maplibre.org/maplibre-gl-js/docs/examples/add-a-raster-tile-source/).

## Limits

Rendering uses the PBR mesh; collision/safety use approximate footprint prisms,
base elevations, inelastic wall/roof contact, and high-speed (`>= 6.0 m/s`) crash
detection. The same 3D building footprints drive urban-canyon/overpass GNSS sky
occlusion (`sensors.py`), 2.45 GHz NLOS RF shadowing (`rf_channel.py`), and
Defender Radar/EO-IR LOS occlusion (`tracker.py`). This is not full triangle-level
collision, electromagnetic ray-tracing, a photogrammetric survey, validated
aerodynamics, or an aviation map. All effects and evaluated results are synthetic.
No live tile servers are needed.
