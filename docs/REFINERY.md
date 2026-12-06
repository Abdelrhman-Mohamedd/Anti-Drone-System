# Refinery model and parcel

The industrial compound is the complete oil refinery from the Simutrans pak128.Britain artwork collection. Its fence, tanks, process towers, pipework, and buildings retain their authored arrangement. The placement in the New York teaching scene is fictional. [Original editable Blender model](https://github.com/jamespetts/Pak128.Britain-blends/blob/master/industries/oil-refinery.blend)

The Simutrans Team publishes this artwork under the Artistic License. The project's bundled copy of the upstream notice identifies the copyright holders and distribution terms. The original city carries its own CC BY 4.0 attribution. [Refinery license](REFINERY-LICENSE.txt) · [City attribution](GEOGRAPHY.md)

## Changes made on 6 December 2026

The import converts the visible Blender geometry into native scene batches, scales the compound to 89 m across and places it on an existing rubble parcel. It preserves the city geometry and texture library. An asphalt apron matches the local street material. Raised precast edging and painted lines mark the ground boundary, with a dropped entrance on the street side. The authored refinery fence sits inside this boundary. The horizontal outline is also visible on the minimap.

Physical contact uses the rubble ground triangles, a conservative pad clearance surface and 180 mesh-derived structure prisms. The picker intersects the rendered mesh. Spawn and waypoint validation use the physical clearance model, which intentionally smooths small details such as handrails. Heights shown in the coordinate form use the local scene datum. A map click keeps the user's horizontal choice and raises the point when necessary for clearance.

## Reproduce the bundled assets

1. Obtain the original linked Blender file. The SHA-256 for the source used here is `047a9ccf55dcdb457f533500691064247bba25a4f6b1680d7f4c2c912b803f0b`. Open the legacy file with Blender 2.79 and save a converted copy, with automatic script execution disabled.
2. Run a current Blender in background mode on the converted file with `--disable-autoexec --python scripts/export_refinery.py`. This writes `work/refinery.npz`.
3. Compile a fresh original city binary and geographic twin with `scripts/compile_ny_i95_world.py` using the source city GLB. Run `python scripts/merge_refinery.py` followed by `python scripts/finish_refinery_parcel.py` and `python scripts/build_refinery_district.py` with NumPy and Pillow available.
4. Start Flight Studio normally. Both compiled assets ship with the project and run offline.


## Surrounding blocks

The western district fills a missing section of the city mesh with eighteen blocks, two service buildings beside the refinery, connected streets, and planted verges. The city artwork supplies the building shells, facade textures and foliage. The extended blocks and distant green slopes are fictional scenery. The geographic twin includes the new streets, building collision volumes and ground within the flight envelope.
