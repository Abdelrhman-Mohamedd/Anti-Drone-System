"""Compile drone_3d_assets/source/drone_gltf.glb into fast offline WebGL2 PBR assets.

Extracts the 4 embedded 2048x2048 PBR texture atlases (diffuse, specular-glossiness,
normal, ambient occlusion) and packs all 77 high-detail mesh parts (59,376 vertices,
83,712 triangles) into a single GPU-ready binary buffer (`drone_pbr.bin`) split into
5 draw groups:
  - Group 0: Static chassis, camera gimbal, battery, flight controller boards, arms, legs
  - Group 1..4: Spinning rotor assemblies M1 (FL), M2 (FR), M3 (RR), M4 (RL), each
    centered around its exact motor shaft axis in ENU body coordinates (+X Fwd, +Y Left, +Z Up).
"""

from __future__ import annotations

import json
import struct
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC_GLB = ROOT / "drone_3d_assets" / "source" / "drone_gltf.glb"
OUT_DIR = ROOT / "anti_drone" / "web" / "static" / "assets"

# Physical scale: 0.024 m per glTF unit -> ~0.61 m prop-tip wingspan, 0.27 m motor hub radius
SCALE = 0.024
CENTER_GX = 0.0
CENTER_GY = 3.83104086
CENTER_GZ = 0.24560022

# Map physics.py motor indices (0: FL, 1: FR, 2: RR, 3: RL) -> glTF rotor suffix & shaft center (gx, gz)
ROTOR_SPECS = [
    (4, +8.5391, +7.5121),  # M1 Front-Left  (+bx, +by)
    (1, -8.5391, +7.5121),  # M2 Front-Right (+bx, -by)
    (2, -8.5391, -7.0209),  # M3 Rear-Right  (-bx, -by)
    (3, +8.5391, -7.0209),  # M4 Rear-Left   (-bx, +by)
]

SPINNING_PREFIXES = (
    "prop_",
    "prop_motor_bolt_",
    "motor_",
    "prop_bolt_nut_",
    "prop_bolt_cap_",
)


def _read_accessor_floats(gltf: dict, bin_chunk: bytes, acc_idx: int, num_comp: int) -> list[tuple[float, ...]]:
    acc = gltf["accessors"][acc_idx]
    bv = gltf["bufferViews"][acc["bufferView"]]
    stride = bv.get("byteStride") or (num_comp * 4)
    base = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
    fmt = f"<{num_comp}f"
    out = []
    for i in range(acc["count"]):
        out.append(struct.unpack_from(fmt, bin_chunk, base + i * stride))
    return out


def _read_indices(gltf: dict, bin_chunk: bytes, acc_idx: int) -> list[int]:
    acc = gltf["accessors"][acc_idx]
    bv = gltf["bufferViews"][acc["bufferView"]]
    base = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
    ctype = acc["componentType"]
    if ctype == 5123:  # UNSIGNED_SHORT
        fmt, step = "<H", 2
    elif ctype == 5125:  # UNSIGNED_INT
        fmt, step = "<I", 4
    elif ctype == 5121:  # UNSIGNED_BYTE
        fmt, step = "<B", 1
    else:
        raise ValueError(f"Unsupported index componentType: {ctype}")
    return [struct.unpack_from(fmt, bin_chunk, base + i * step)[0] for i in range(acc["count"])]


def _classify_rotor_group(node_name: str) -> int:
    """Return 0 for chassis, or 1..4 for rotor M1..M4."""
    base_name = node_name.split(".")[0]
    if base_name.startswith("motor_base"):
        return 0
    for prefix in SPINNING_PREFIXES:
        if base_name.startswith(prefix):
            suffix = base_name[len(prefix) :]
            if suffix in ("1", "2", "3", "4"):
                gltf_id = int(suffix)
                for rotor_idx, (gid, _, _) in enumerate(ROTOR_SPECS):
                    if gid == gltf_id:
                        return rotor_idx + 1
    return 0


def main() -> None:
    if not SRC_GLB.exists():
        raise FileNotFoundError(f"Missing source GLB: {SRC_GLB}")
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    raw = SRC_GLB.read_bytes()
    magic, version, _ = struct.unpack_from("<4sII", raw, 0)
    if magic != b"glTF" or version != 2:
        raise ValueError("Invalid GLB header")

    json_len, json_type = struct.unpack_from("<I4s", raw, 12)
    if json_type != b"JSON":
        raise ValueError("Expected JSON chunk")
    gltf = json.loads(raw[20 : 20 + json_len].decode("utf-8"))

    bin_hdr_offset = 20 + json_len
    bin_len, bin_type = struct.unpack_from("<I4s", raw, bin_hdr_offset)
    if bin_type != b"BIN\x00":
        raise ValueError("Expected BIN chunk")
    bin_chunk = raw[bin_hdr_offset + 8 : bin_hdr_offset + 8 + bin_len]

    # 1. Extract the 4 embedded 2048x2048 PNG PBR atlases
    tex_names = [
        "drone_diffuse.png",
        "drone_specgloss.png",
        "drone_normal.png",
        "drone_ao.png",
    ]
    for idx, fname in enumerate(tex_names):
        im = gltf["images"][idx]
        bv = gltf["bufferViews"][im["bufferView"]]
        off = bv.get("byteOffset", 0)
        img_bytes = bin_chunk[off : off + bv["byteLength"]]
        out_path = OUT_DIR / fname
        out_path.write_bytes(img_bytes)
        print(f"Wrote {out_path.name} ({len(img_bytes) / 1e6:.2f} MB)")

    # 2. Compute ENU body-frame hub centers for rotors M1..M4
    hub_enu: list[tuple[float, float, float]] = []
    for _, gx, gz in ROTOR_SPECS:
        bx = (gz - CENTER_GZ) * SCALE
        by = (gx - CENTER_GX) * SCALE
        bz = (5.7115 - CENTER_GY) * SCALE  # prop disc plane z height in body frame
        hub_enu.append((bx, by, bz))

    # 3. Collect vertices & indices bucketed into 5 draw groups (0=chassis, 1..4=rotors)
    group_meshes: list[list[tuple[int, dict]]] = [[] for _ in range(5)]
    for node in gltf["nodes"]:
        if "mesh" not in node:
            continue
        grp = _classify_rotor_group(node.get("name", ""))
        mesh = gltf["meshes"][node["mesh"]]
        for prim in mesh["primitives"]:
            group_meshes[grp].append((grp, prim))

    vert_floats = bytearray()
    idx_ints = bytearray()
    group_ranges: list[tuple[int, int]] = []
    running_vert_base = 0
    running_idx_base = 0

    for grp in range(5):
        grp_idx_start = running_idx_base
        pivot_x = hub_enu[grp - 1][0] if grp > 0 else 0.0
        pivot_y = hub_enu[grp - 1][1] if grp > 0 else 0.0

        for _, prim in group_meshes[grp]:
            attrs = prim["attributes"]
            pos_list = _read_accessor_floats(gltf, bin_chunk, attrs["POSITION"], 3)
            norm_list = _read_accessor_floats(gltf, bin_chunk, attrs["NORMAL"], 3)
            tan_list = _read_accessor_floats(gltf, bin_chunk, attrs["TANGENT"], 4)
            uv_list = _read_accessor_floats(gltf, bin_chunk, attrs["TEXCOORD_0"], 2)
            indices = _read_indices(gltf, bin_chunk, prim["indices"])

            v_count = len(pos_list)
            for vi in range(v_count):
                gx, gy, gz = pos_list[vi]
                nx, ny, nz = norm_list[vi]
                tx, ty, tz, tw = tan_list[vi]
                u, v = uv_list[vi]

                # Right-handed basis transform (det = +1):
                # bx (Forward) = +gz, by (Left) = +gx, bz (Up) = +gy
                bx = (gz - CENTER_GZ) * SCALE - pivot_x
                by = (gx - CENTER_GX) * SCALE - pivot_y
                bz = (gy - CENTER_GY) * SCALE

                bnx, bny, bnz = nz, nx, ny
                btx, bty, btz = tz, tx, ty

                vert_floats.extend(
                    struct.pack("<12f", bx, by, bz, bnx, bny, bnz, btx, bty, btz, tw, u, v)
                )

            for ii in indices:
                idx_ints.extend(struct.pack("<I", running_vert_base + ii))

            running_vert_base += v_count
            running_idx_base += len(indices)

        group_ranges.append((grp_idx_start, running_idx_base - grp_idx_start))
        print(f"Group {grp}: {group_ranges[-1][1] // 3} triangles")

    # 4. Write binary header (112 bytes) + vertex buffer + index buffer
    # Header layout (<8sIIII 12f 10I = 8 + 16 + 48 + 40 = 112 bytes):
    #   magic (8s) = b"DRNPBR01"
    #   num_groups (I) = 5
    #   total_verts (I)
    #   total_indices (I)
    #   stride_floats (I) = 12
    #   4 * (hub_x, hub_y, hub_z) (12f)
    #   5 * (first_index, index_count) (10I)
    header = struct.pack(
        "<8sIIII12f10I",
        b"DRNPBR01",
        5,
        running_vert_base,
        running_idx_base,
        12,
        *(coord for h in hub_enu for coord in h),
        *(val for rng in group_ranges for val in rng),
    )
    assert len(header) == 112

    out_bin = OUT_DIR / "drone_pbr.bin"
    out_bin.write_bytes(header + vert_floats + idx_ints)
    print(
        f"Compiled {out_bin.name}: {running_vert_base} verts, "
        f"{running_idx_base // 3} tris, {out_bin.stat().st_size / 1e6:.2f} MB"
    )


if __name__ == "__main__":
    main()

