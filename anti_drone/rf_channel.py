"""Offline RF propagation and link-budget model (2.4 GHz C2, Telemetry, and C-UAS emitter).

Models Friis free-space path loss, 3D line-of-sight (LOS) building shadowing
across the shared New York I-95 geometry, thermal noise floor, signal-to-noise
ratio (SNR), jamming-to-signal ratio (J/S), RF capture margin, and separate
C2 uplink vs. telemetry downlink link quality.

100% software simulation — no real radio hardware or RF transmission exists.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

from .config import ScenarioConfig
from .geography import distance_to_footprint, load_world, nearby_collision_buildings, terrain_height
from .models import Vec3, clamp, vec_dist

# 2.45 GHz ISM band Friis constant: 20*log10(f_Hz) + 20*log10(4*pi/c) ≈ 40.23 dB
FSPL_2450MHZ_1M_DB = 40.23
THERMAL_NOISE_FLOOR_DBM = -95.0  # Typical 1 MHz UAV RC/telemetry receiver sensitivity noise floor
BUILDING_SHADOW_DB = 12.0  # Per-building concrete/urban NLOS attenuation (dB)
MAX_NLOS_SHADOW_DB = 30.0  # Urban diffraction/multipath floor cap (dB)


@dataclass(frozen=True)
class RfLinkState:
    time_s: float
    # Legitimate hostile GCS -> UAV C2 uplink
    c2_distance_m: float
    c2_rssi_dbm: float
    c2_snr_db: float
    c2_los_blocked: bool
    c2_nlos_loss_db: float
    # Defender C-UAS RF emitter -> UAV
    def_distance_m: float
    def_rssi_dbm: float
    def_los_blocked: bool
    def_nlos_loss_db: float
    # Electronic-warfare ratios at UAV receiver
    js_ratio_db: float
    rf_capture_margin_db: float
    jam_efficiency: float
    # UAV -> Defender / GCS telemetry & Remote-ID downlink (separate from uplink)
    telem_rssi_dbm: float
    telem_snr_db: float
    telem_los_blocked: bool
    telem_available: bool

    def to_dict(self) -> Dict[str, Any]:
        return {
            "c2_distance_m": round(self.c2_distance_m, 1),
            "c2_rssi_dbm": round(self.c2_rssi_dbm, 1),
            "c2_snr_db": round(self.c2_snr_db, 1),
            "c2_los_blocked": self.c2_los_blocked,
            "c2_nlos_loss_db": round(self.c2_nlos_loss_db, 1),
            "def_distance_m": round(self.def_distance_m, 1),
            "def_rssi_dbm": round(self.def_rssi_dbm, 1),
            "def_los_blocked": self.def_los_blocked,
            "def_nlos_loss_db": round(self.def_nlos_loss_db, 1),
            "js_ratio_db": round(self.js_ratio_db, 1),
            "rf_capture_margin_db": round(self.rf_capture_margin_db, 1),
            "jam_efficiency": round(self.jam_efficiency, 3),
            "telem_rssi_dbm": round(self.telem_rssi_dbm, 1),
            "telem_snr_db": round(self.telem_snr_db, 1),
            "telem_los_blocked": self.telem_los_blocked,
            "telem_available": self.telem_available,
        }


def fspl_db(distance_m: float) -> float:
    """Free-space path loss (dB) at 2.45 GHz."""
    d = max(1.0, distance_m)
    return FSPL_2450MHZ_1M_DB + 20.0 * math.log10(d)


def logistic_jam_efficiency(js_ratio_db: float) -> float:
    """Smooth physical J/S -> jamming disruption efficiency (0..1)."""
    # At J/S = -10 dB -> ~0.05; 0 dB -> 0.50; +8 dB -> 0.91; +14 dB -> 0.98
    x = clamp(js_ratio_db / 3.5, -18.0, 18.0)
    return 1.0 / (1.0 + math.exp(-x))


class RFChannelModel:
    """Computes realistic 3D path-loss, building shadowing, J/S, and RF capture state."""

    def __init__(self, config: ScenarioConfig) -> None:
        self.cfg = config
        self._grid_cell_m = 64.0
        self._structures_grid: Dict[Tuple[int, int], Tuple[Tuple[dict, float, float, float, float], ...]] = {}
        self._indexed_world_id: Optional[str] = None
        self._indexed_extra_sig: Tuple[Tuple[str, float, float, float, float, float], ...] = ()
        self.gcs_pos: Vec3 = Vec3()
        self.defender_pos: Vec3 = Vec3()
        self.reset(config)

    def _ensure_index(self, cfg: ScenarioConfig) -> None:
        extra_sig = tuple(
            (b.name, b.x_min, b.x_max, b.y_min, b.y_max, b.height)
            for b in cfg.site.buildings
        )
        if self._indexed_world_id == cfg.site.world_id and self._indexed_extra_sig == extra_sig:
            return
        self._indexed_world_id = cfg.site.world_id
        self._indexed_extra_sig = extra_sig
        world_extent = max(abs(bound) for bound in load_world(cfg.site.world_id)["bounds"])
        obstacles = list(
            nearby_collision_buildings(
                max(cfg.site.outer_half_size + 20.0, world_extent + 1.0),
                world_id=cfg.site.world_id,
            )
        )
        for b in cfg.site.buildings:
            obstacles.append(
                {
                    "id": b.name,
                    "name": b.name,
                    "height": b.height,
                    "base_z": 0.0,
                    "polygon": [
                        [b.x_min, b.y_min],
                        [b.x_max, b.y_min],
                        [b.x_max, b.y_max],
                        [b.x_min, b.y_max],
                    ],
                }
            )
        grid: Dict[Tuple[int, int], List[Tuple[dict, float, float, float, float]]] = {}
        for obs in obstacles:
            poly = obs["polygon"]
            xmin = min(p[0] for p in poly)
            xmax = max(p[0] for p in poly)
            ymin = min(p[1] for p in poly)
            ymax = max(p[1] for p in poly)
            entry = (obs, xmin, xmax, ymin, ymax)
            for col in range(
                math.floor(xmin / self._grid_cell_m),
                math.floor(xmax / self._grid_cell_m) + 1,
            ):
                for row in range(
                    math.floor(ymin / self._grid_cell_m),
                    math.floor(ymax / self._grid_cell_m) + 1,
                ):
                    grid.setdefault((col, row), []).append(entry)
        self._structures_grid = {k: tuple(v) for k, v in grid.items()}

    def reset(self, config: Optional[ScenarioConfig] = None) -> None:
        if config is not None:
            self.cfg = config
        self._ensure_index(self.cfg)
        sx, sy, sz = self.cfg.site.default_start
        tx, ty, _ = self.cfg.site.target_waypoint
        wid = self.cfg.site.world_id
        # Hostile operator GCS positioned on street level near launch point (2 m tripod).
        # Guard against coarse terrain-triangle gaps on the elevated NY plateau so GCS never sits underground.
        gcs_ground = terrain_height(sx, sy, wid)
        if gcs_ground <= 0.1 and wid == "ny_i95" and sz >= 40.0:
            gcs_ground = min(sz - 4.0, 45.0)
        self.gcs_pos = Vec3(sx, sy, gcs_ground + 2.0)
        # Defender C-UAS RF emitter mounted on elevated mast at protected industrial facility
        self.defender_pos = Vec3(tx, ty, max(terrain_height(tx, ty, wid) + 18.0, 62.0))

    def ray_nlos_loss_db(self, tx: Vec3, rx: Vec3) -> Tuple[bool, float]:
        """Ray-march 3D segment (tx -> rx) over NY building grid for NLOS shadowing."""
        total_dist = vec_dist(tx, rx)
        if total_dist < 4.0:
            return False, 0.0
        # Coarse 16 m samples are fast and accurate for urban building footprints (typically 20-80 m wide)
        n_steps = max(2, min(64, int(math.ceil(total_dist / 16.0))))
        hit_ids = set()
        for i in range(1, n_steps):
            u = i / n_steps
            px = tx.x + (rx.x - tx.x) * u
            py = tx.y + (rx.y - tx.y) * u
            pz = tx.z + (rx.z - tx.z) * u
            cell = (math.floor(px / self._grid_cell_m), math.floor(py / self._grid_cell_m))
            for obs, xmin, xmax, ymin, ymax in self._structures_grid.get(cell, ()):
                oid = obs.get("id")
                if oid in hit_ids:
                    continue
                if px < xmin or px > xmax or py < ymin or py > ymax:
                    continue
                roof = float(obs["height"])
                base = float(obs.get("base_z", 0.0))
                if pz < base or pz > roof:
                    continue
                if distance_to_footprint(px, py, obs["polygon"]) <= 0.5:
                    hit_ids.add(oid)
                    if len(hit_ids) >= 3:
                        return True, MAX_NLOS_SHADOW_DB
        if not hit_ids:
            return False, 0.0
        return True, min(MAX_NLOS_SHADOW_DB, len(hit_ids) * BUILDING_SHADOW_DB)

    def evaluate(
        self,
        time_s: float,
        uav_pos: Vec3,
        defender_rf_active: bool = False,
        jammer_boost_db: float = 0.0,
    ) -> RfLinkState:
        """Compute full uplink, defender-emitter, and downlink RF link state."""
        c2_dist = vec_dist(self.gcs_pos, uav_pos)
        def_dist = vec_dist(self.defender_pos, uav_pos)

        if self.cfg.rf_physics_enabled:
            c2_blocked, c2_nlos = self.ray_nlos_loss_db(self.gcs_pos, uav_pos)
            def_blocked, def_nlos = self.ray_nlos_loss_db(self.defender_pos, uav_pos)
        else:
            c2_blocked, c2_nlos = False, 0.0
            def_blocked, def_nlos = False, 0.0

        # 1. C2 Uplink (Hostile GCS -> UAV)
        c2_rssi = self.cfg.gcs_tx_dbm - fspl_db(c2_dist) - c2_nlos
        c2_snr = c2_rssi - THERMAL_NOISE_FLOOR_DBM

        # 2. Defender C-UAS Emitter -> UAV
        def_eirp = self.cfg.defender_tx_dbm + jammer_boost_db
        def_rssi = def_eirp - fspl_db(def_dist) - def_nlos
        rf_capture_margin = def_rssi - c2_rssi

        if defender_rf_active:
            js_ratio = def_rssi - c2_rssi
            jam_eff = logistic_jam_efficiency(js_ratio)
        else:
            js_ratio = -99.0
            jam_eff = 0.0

        # 3. Telemetry / Remote-ID Downlink (UAV 20 dBm -> Defender site receiver)
        uav_telem_eirp = 20.0
        telem_rssi = uav_telem_eirp - fspl_db(def_dist) - def_nlos
        # Wideband barrage blackout also raises local receiver noise floor partially
        telem_noise = THERMAL_NOISE_FLOOR_DBM + (10.0 if (defender_rf_active and jammer_boost_db > 0.0) else 0.0)
        telem_snr = telem_rssi - telem_noise
        telem_available = telem_snr >= 3.0

        return RfLinkState(
            time_s=time_s,
            c2_distance_m=c2_dist,
            c2_rssi_dbm=c2_rssi,
            c2_snr_db=c2_snr,
            c2_los_blocked=c2_blocked,
            c2_nlos_loss_db=c2_nlos,
            def_distance_m=def_dist,
            def_rssi_dbm=def_rssi,
            def_los_blocked=def_blocked,
            def_nlos_loss_db=def_nlos,
            js_ratio_db=js_ratio,
            rf_capture_margin_db=rf_capture_margin,
            jam_efficiency=jam_eff,
            telem_rssi_dbm=telem_rssi,
            telem_snr_db=telem_snr,
            telem_los_blocked=def_blocked,
            telem_available=telem_available,
        )
