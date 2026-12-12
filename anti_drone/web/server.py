"""Offline local HTTP server and background 25 Hz game/simulation loop for the 3-tab 3D GUI."""

from __future__ import annotations

import copy
import csv
import io
import json
import ipaddress
import math
import mimetypes
import secrets
import re
import struct
import zlib
from tempfile import NamedTemporaryFile
import socket
import threading
import time
from collections import defaultdict, deque
from functools import lru_cache
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
from urllib.parse import urlparse

from ..config import AttackConfig, ScenarioConfig, SiteGeometry, apply_world_profile
from ..experiments import run_monte_carlo_suite
from ..geography import WORLDS, distance_to_footprint, load_world, terrain_height, to_geographic, to_local
from ..logger import SimulationSessionLogger
from ..models import Vec3
from ..simulation import SimulationEngine

STATIC_DIR = Path(__file__).resolve().parent / "static"
CORE_ATTACKS = frozenset({"gnss_spoofing", "comms_dos", "replay"})
MAX_REQUEST_BYTES = 65536


class RequestBodyTooLarge(ValueError):
    """A rejected body must not be parsed or passed to the simulator."""


def _number(body: Dict[str, Any], key: str, low: float, high: float) -> None:
    if key not in body:
        return
    value = body[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{key} must be a finite number")
    if not low <= value <= high:
        raise ValueError(f"{key} must be between {low:g} and {high:g}")


@lru_cache(maxsize=4)
def _all_world_collision_buildings(
    world_id: str = "ny_i95",
) -> Tuple[Tuple[Dict[str, Any], float, float, float, float], ...]:
    """Precompute AABBs for all collision buildings in the bundled geographic world."""
    entries: List[Tuple[Dict[str, Any], float, float, float, float]] = []
    for building in load_world(world_id)["buildings"]:
        if not building.get("collision"):
            continue
        poly = building["polygon"]
        xs = [p[0] for p in poly]
        ys = [p[1] for p in poly]
        entries.append((building, min(xs), max(xs), min(ys), max(ys)))
    return tuple(entries)


def _attack_snapshot(atk: AttackConfig) -> Dict[str, Any]:
    """Return the canonical snapshot of armed attack parameters."""
    return {
        "attack_type": str(atk.attack_type),
        "duration_s": float(atk.duration_s),
        "spoof_bias_xyz": [
            float(atk.spoof_bias_xyz[0]),
            float(atk.spoof_bias_xyz[1]),
            float(atk.spoof_bias_xyz[2]),
        ],
        "spoof_mode": str(atk.spoof_mode),
        "spoof_ramp_s": float(atk.spoof_ramp_s),
        "dos_drop_rate": float(atk.dos_drop_rate),
        "dos_latency_s": float(atk.dos_latency_s),
        "dos_blackout": bool(atk.dos_blackout),
        "replay_window_s": float(atk.replay_window_s),
        "unauth_command": str(atk.unauth_command),
        "target_requires_auth": bool(atk.target_requires_auth),
        "auto_safety_abort": bool(atk.auto_safety_abort),
    }


def _apply_body_to_attack_snapshot(base: Dict[str, Any], body: Dict[str, Any]) -> Dict[str, Any]:
    """Overlay any attack fields present in a request body onto a snapshot copy."""
    snap = copy.deepcopy(base)
    if "attack_type" in body:
        snap["attack_type"] = str(body["attack_type"])
    if "duration_s" in body:
        snap["duration_s"] = float(body["duration_s"])
    if any(key in body for key in ("spoof_bias_x", "spoof_bias_y", "spoof_bias_z")):
        bx = float(body.get("spoof_bias_x", snap["spoof_bias_xyz"][0]))
        by = float(body.get("spoof_bias_y", snap["spoof_bias_xyz"][1]))
        bz = float(body.get("spoof_bias_z", snap["spoof_bias_xyz"][2]))
        snap["spoof_bias_xyz"] = [bx, by, bz]
    if "spoof_mode" in body:
        snap["spoof_mode"] = str(body["spoof_mode"])
    if "spoof_ramp_s" in body:
        snap["spoof_ramp_s"] = float(body["spoof_ramp_s"])
    if "dos_drop_rate" in body:
        snap["dos_drop_rate"] = max(0.0, min(1.0, float(body["dos_drop_rate"])))
    if "dos_latency_s" in body:
        snap["dos_latency_s"] = max(0.0, float(body["dos_latency_s"]))
    if "dos_blackout" in body:
        snap["dos_blackout"] = bool(body["dos_blackout"])
    if "replay_window_s" in body:
        snap["replay_window_s"] = max(1.0, float(body["replay_window_s"]))
    if "unauth_command" in body:
        snap["unauth_command"] = str(body["unauth_command"])
    if "target_requires_auth" in body:
        snap["target_requires_auth"] = bool(body["target_requires_auth"])
    if "auto_safety_abort" in body:
        snap["auto_safety_abort"] = bool(body["auto_safety_abort"])
    return snap


def _finite_number(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def _format_start_location(x: float, y: float, z: float, cfg: ScenarioConfig) -> Dict[str, Any]:
    lon, lat = to_geographic(x, y, world_id=cfg.site.world_id)
    safety_lim = cfg.site.outer_half_size - 5.0
    engage_lim = cfg.site.outer_half_size - cfg.safety.safety_abort_margin_m
    return {
        "x": round(float(x), 4),
        "y": round(float(y), 4),
        "z": round(float(z), 4),
        "lat": round(float(lat), 8),
        "lon": round(float(lon), 8),
        "within_safety_envelope": bool(abs(x) <= safety_lim and abs(y) <= safety_lim),
        "within_engagement_envelope": bool(abs(x) <= engage_lim and abs(y) <= engage_lim),
    }


def _parse_and_validate_start_location(raw: Any, cfg: ScenarioConfig) -> Tuple[float, float, float]:
    """Parse local (x, y, z) or geographic (lat, lon, z) start location and check bounds/obstacles."""
    world_id = cfg.site.world_id
    if isinstance(raw, (list, tuple)):
        if len(raw) not in (2, 3):
            raise ValueError("start list must be [x, y, z] or [x, y]")
        x = _finite_number(raw[0], "x")
        y = _finite_number(raw[1], "y")
        z = _finite_number(raw[2], "z") if len(raw) == 3 else 20.0
    elif isinstance(raw, dict):
        has_x = "x" in raw and raw["x"] is not None
        has_y = "y" in raw and raw["y"] is not None
        has_lat = "lat" in raw and raw["lat"] is not None
        has_lon = "lon" in raw and raw["lon"] is not None
        has_xy = has_x or has_y
        has_geo = has_lat or has_lon
        if not has_xy and not has_geo:
            raise ValueError("Provide local (x, y) or geographic (lat, lon) coordinates")
        if has_xy and not (has_x and has_y):
            raise ValueError("Both x and y are required for local coordinates")
        if has_geo and not (has_lat and has_lon):
            raise ValueError("Both lat and lon are required for geographic coordinates")
        z = _finite_number(raw["z"], "z") if ("z" in raw and raw["z"] is not None) else 20.0
        if has_xy and has_geo:
            x = _finite_number(raw["x"], "x")
            y = _finite_number(raw["y"], "y")
            lat = _finite_number(raw["lat"], "lat")
            lon = _finite_number(raw["lon"], "lon")
            if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
                raise ValueError("lat must be in [-90, 90] and lon in [-180, 180]")
            gx, gy = to_local(lon, lat, world_id=world_id)
            if math.hypot(x - gx, y - gy) > 1.0:
                raise ValueError("Local (x, y) and geographic (lat, lon) coordinates do not match")
        elif has_geo:
            lat = _finite_number(raw["lat"], "lat")
            lon = _finite_number(raw["lon"], "lon")
            if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
                raise ValueError("lat must be in [-90, 90] and lon in [-180, 180]")
            x, y = to_local(lon, lat, world_id=world_id)
        else:
            x = _finite_number(raw["x"], "x")
            y = _finite_number(raw["y"], "y")
    else:
        raise ValueError("start must be an object with (x, y) or (lat, lon), or a [x, y, z] list")

    min_alt, max_alt = cfg.safety.min_alt, cfg.safety.max_alt
    floor = terrain_height(x, y, world_id)
    if isinstance(raw, dict) and raw.get("surface_pick") is True:
        # A click requests open air above the selected surface. Explicit ENU
        # altitude from the form/API retains its absolute meaning.
        # If the coarse terrain triangle extract has a gap at (x, y) on the
        # elevated NY plateau (e.g., streets where mesh ground sits at ~44 m),
        # sample nearby terrain points so a 2D map click never spawns underground.
        effective_floor = floor
        if effective_floor <= 0.1 and world_id == "ny_i95":
            nearby_h: List[float] = []
            for radius in (35.0, 75.0, 140.0):
                for angle_i in range(8):
                    ang = angle_i * (math.pi / 4.0)
                    h = terrain_height(x + radius * math.cos(ang), y + radius * math.sin(ang), world_id)
                    if h > 1.0:
                        nearby_h.append(h)
                if nearby_h:
                    break
            if nearby_h:
                effective_floor = max(nearby_h)
            else:
                ts = load_world(world_id).get("training_site") or {}
                tc = ts.get("center")
                if tc and math.hypot(x - float(tc[0]), y - float(tc[1])) <= 420.0:
                    effective_floor = float(ts.get("ground_z", 45.0))
        roof = effective_floor
        for building, xmin, xmax, ymin, ymax in _all_world_collision_buildings(world_id):
            margin = cfg.safety.min_clearance
            if xmin-margin <= x <= xmax+margin and ymin-margin <= y <= ymax+margin:
                if distance_to_footprint(x, y, building["polygon"]) < margin:
                    roof = max(roof, float(building["height"]))
        z = max(z, math.ceil(roof + max(3.0, cfg.safety.min_clearance + 1)))
    if floor > 0 and z < floor + min_alt:
        raise ValueError(f"Point is below the local ground clearance. Set altitude >= {floor+min_alt:.1f} m.")
    if not (min_alt <= z <= max_alt):
        raise ValueError(f"z must be between {min_alt:g} and {max_alt:g}")

    world = load_world(world_id)
    bounds = world["bounds"]
    inset = 20.0
    min_x, min_y = float(bounds[0]) + inset, float(bounds[1]) + inset
    max_x, max_y = float(bounds[2]) - inset, float(bounds[3]) - inset
    if not (min_x <= x <= max_x and min_y <= y <= max_y):
        wname = WORLDS.get(world_id, {}).get("name", "bundled")
        raise ValueError(
            f"Start location ({x:.1f} m E, {y:.1f} m N) is outside the bundled {wname} world bounds "
            f"(E: {min_x:.0f}..{max_x:.0f} m, N: {min_y:.0f}..{max_y:.0f} m)."
        )

    min_clearance = cfg.safety.min_clearance
    for b in cfg.site.buildings:
        poly = [
            [b.x_min, b.y_min],
            [b.x_max, b.y_min],
            [b.x_max, b.y_max],
            [b.x_min, b.y_max],
        ]
        vertical = max(0.0, z - b.height)
        if vertical < min_clearance:
            horiz = distance_to_footprint(x, y, poly)
            if math.hypot(horiz, vertical) < min_clearance:
                safe_alt = b.height + 2.5
                raise ValueError(
                    f"Start location is too close to building '{b.name}' (height {b.height:.1f} m). "
                    f"Choose a clear location or set altitude >= {safe_alt:.1f} m."
                )

    for building, xmin, xmax, ymin, ymax in _all_world_collision_buildings(world_id):
        if (
            x < xmin - min_clearance
            or x > xmax + min_clearance
            or y < ymin - min_clearance
            or y > ymax + min_clearance
        ):
            continue
        height = float(building["height"])
        base_z = float(building.get("base_z", 0.0))
        vertical = max(0.0, z - height, base_z - z)
        if vertical >= min_clearance:
            continue
        horiz = distance_to_footprint(x, y, building["polygon"])
        if math.hypot(horiz, vertical) < min_clearance:
            label = building.get("name") or f"OSM-{building['id']}"
            safe_alt = height + 2.5
            raise ValueError(
                f"Start location is too close to mapped building '{label}' (height {height:.1f} m). "
                f"Choose a clear location or set altitude >= {safe_alt:.1f} m."
            )

    return x, y, z


def _validate_attack(body: Dict[str, Any], core_only: bool = False) -> None:
    if body.get("action", "configure") not in {"configure", "authorize_arm", "launch", "stop"}:
        raise ValueError("Unknown effect action")
    allowed = CORE_ATTACKS if core_only else CORE_ATTACKS | {"none", "benign_noisy", "unauthorized_cmd"}
    if "attack_type" in body and body["attack_type"] not in allowed:
        raise ValueError("Choose GPS spoofing, communication loss, or replay" if core_only else "Unknown effect type")
    for key, low, high in (("duration_s", .5, 120), ("start_time_s", 0, 3600),
                           ("spoof_bias_x", -100, 100), ("spoof_bias_y", -100, 100),
                           ("spoof_bias_z", -40, 40), ("spoof_ramp_s", 0.5, 30),
                           ("dos_drop_rate", 0, 1), ("dos_latency_s", 0, 10),
                           ("replay_window_s", 1, 30)):
        _number(body, key, low, high)
    for key in ("dos_blackout", "target_requires_auth", "auto_safety_abort", "auto_decision"):
        if key in body and not isinstance(body[key], bool):
            raise ValueError(f"{key} must be true or false")
    if "spoof_mode" in body and body["spoof_mode"] not in {"step", "ramp"}:
        raise ValueError("spoof_mode must be step or ramp")
    if "unauth_command" in body and body["unauth_command"] not in {"RTH", "HOVER", "DIVERT"}:
        raise ValueError("Unknown synthetic command")


def _validate_control(body: Dict[str, Any]) -> None:
    allowed = {"play", "pause", "step", "reset", "set_speed", "set_seed", "set_scenario", "set_mode",
               "pilot_input", "takeoff", "descend", "land", "hold", "abort_mission", "manual_input", "set_waypoints", "reset_waypoints",
               "set_start_location", "start_session", "clear_start", "set_world"}
    action = body.get("action")
    if action not in allowed:
        raise ValueError("Unknown flight action")
    if action == "set_world" and body.get("world_id") not in WORLDS:
        raise ValueError("Unknown geographic world")
    for key, low, high in (("fwd", -9.5, 9.5), ("right", -9.5, 9.5), ("up", -4, 4),
                           ("yaw_rate", -120, 120), ("vx", -9.5, 9.5), ("vy", -9.5, 9.5),
                           ("vz", -4, 4), ("sim_speed", .5, 5), ("seed", 0, 2147483647)):
        _number(body, key, low, high)
    if "seed" in body and int(body["seed"]) != body["seed"]:
        raise ValueError("seed must be an integer")
    for key in ("pilot_mode", "keep_pilot", "authorized_uav", "auto_decision"):
        if key in body and not isinstance(body[key], bool):
            raise ValueError(f"{key} must be true or false")
    if "mode" in body:
        valid_modes = {"PILOT", "SCRIPTED", "WAYPOINT"} if action == "start_session" else {"PILOT", "SCRIPTED", "WAYPOINT", "MANUAL", "ABORTED"}
        if body["mode"] not in valid_modes:
            raise ValueError("Unknown flight mode")
    if "attack_type" in body and body["attack_type"] not in CORE_ATTACKS | {"none", "benign_noisy", "unauthorized_cmd"}:
        raise ValueError("Unknown scenario")
    if "waypoints" in body:
        points = body["waypoints"]
        if not isinstance(points, list) or not 1 <= len(points) <= 64:
            raise ValueError("Supply between 1 and 64 waypoints")
        for point in points:
            if not isinstance(point, list) or len(point) != 3:
                raise ValueError("Each waypoint needs east, north and altitude")
            for value in point:
                _finite_number(value, "waypoint")


def lan_addresses() -> List[str]:
    """Enumerate local IPv4 addresses without contacting another machine."""
    try:
        values = socket.gethostbyname_ex(socket.gethostname())[2]
    except OSError:
        values = []
    return sorted({value for value in values if not ipaddress.ip_address(value).is_loopback
                   and not ipaddress.ip_address(value).is_unspecified})


class LabAccess:
    """Short-lived, explicitly enabled access to synthetic effects on this server only."""

    def __init__(self, enabled: bool = False, port: int = 0) -> None:
        self.lan_enabled = enabled
        self.port = port
        self.lock = threading.RLock()
        self.token: Optional[str] = None
        self.expires_at = 0.0
        self.ttl_s = 900
        self._requests: Dict[str, deque] = defaultdict(deque)
        self.hosts = {"localhost", "127.0.0.1", "::1", *lan_addresses()}

    def status(self) -> Dict[str, Any]:
        with self.lock:
            remaining = max(0, int(self.expires_at - time.monotonic()))
            return {"lan_enabled": self.lan_enabled, "paired": bool(self.token and remaining),
                    "expires_in_s": remaining, "port": self.port,
                    "urls": [f"http://{host}:{self.port}/lab.html" for host in sorted(self.hosts)
                             if host not in {"localhost", "127.0.0.1", "::1"}] if self.lan_enabled else []}

    def pair(self) -> Dict[str, Any]:
        with self.lock:
            if not self.lan_enabled:
                raise ValueError("Restart with --lan to allow a second device on your private network")
            self.token = secrets.token_urlsafe(24)
            self.expires_at = time.monotonic() + self.ttl_s
            self._requests.clear()
            return {"ok": True, "token": self.token, **self.status()}

    def disable(self) -> None:
        with self.lock:
            self.token = None
            self.expires_at = 0.0
            self._requests.clear()

    def authorize(self, token: str, peer: str, mutation: bool = False) -> int:
        with self.lock:
            if (not self.lan_enabled or not self.token or time.monotonic() >= self.expires_at
                    or not token or not secrets.compare_digest(token, self.token)):
                return HTTPStatus.UNAUTHORIZED
            # Bound memory to the small classroom pairing session; one token is shared.
            key = "mutations" if mutation else "reads"
            queue = self._requests[key]
            now = time.monotonic()
            while queue and queue[0] <= now - 1:
                queue.popleft()
            if len(queue) >= (10 if mutation else 30):
                return HTTPStatus.TOO_MANY_REQUESTS
            queue.append(now)
            return HTTPStatus.OK


class SimulationControllerState:
    """Thread-safe holder for live interactive game flight and batch evaluations."""

    def __init__(
        self,
        results_dir: Path | None = None,
        start_live_pilot: bool = False,
        default_world: str = "ny_i95",
        clear_photos_on_start: bool = False,
        phone_bridge: Any = None,
    ) -> None:
        self.lock = threading.RLock()
        self.phone_bridge = phone_bridge
        self.results_dir = results_dir or Path("results")
        self.logs_dir = self.results_dir / "logs"
        self.logger = SimulationSessionLogger(self.logs_dir)
        self.photos_dir = self.results_dir / "mission-photos"
        self.photo_name = re.compile(r"mission-[a-z_]+-[0-9]+(?:[.][0-9]+)?s-[a-f0-9]{32}[.]png")
        self.pending_photos = {}
        if clear_photos_on_start:
            self.clear_photos()
        cfg = apply_world_profile(ScenarioConfig(dt=0.04 if start_live_pilot else 0.1), default_world)
        self.engine = SimulationEngine(cfg, auto_decision=not start_live_pilot, session_logger=self.logger)
        if start_live_pilot:
            self.engine.reset(cfg, auto_decision=False, pilot_mode=True, log_reason="SERVER_STARTUP_STANDBY")
            self.running: bool = False
            self.session_started: bool = False
            self.start_location_selected: bool = False
            self.start_location: Optional[Dict[str, Any]] = None
        else:
            self.running = False
            self.session_started = True
            self.start_location_selected = True
            self.start_location = _format_start_location(*cfg.site.default_start, cfg)
        self._armed_attack_snapshot: Optional[Dict[str, Any]] = None
        self.sim_speed: float = 1.0
        self.last_eval: Optional[Dict[str, Any]] = None
        summary_file = self.results_dir / "summary.json"
        if summary_file.exists():
            try:
                loaded = json.loads(summary_file.read_text(encoding="utf-8"))
                if isinstance(loaded, dict) and "summary" in loaded:
                    self.last_eval = loaded
            except Exception:
                self.last_eval = None
        self.run_history: List[Dict[str, Any]] = []
        self._recorded_current_finish: bool = False
        self._pilot_input_at: Optional[float] = None
        self.pilot_input_timeout_s = 0.6
        self.evaluation_lock = threading.Lock()
        self._stop_event = threading.Event()
        if self.phone_bridge is not None:
            self.phone_bridge.start(self)
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def clear_photos(self) -> int:
        """Delete saved mission-*.png photographs from the local gallery directory."""
        removed = 0
        with self.lock:
            self.pending_photos.clear()
            if self.photos_dir.is_dir():
                for item in list(self.photos_dir.glob("mission-*.png")):
                    if self.photo_name.fullmatch(item.name) and item.is_file():
                        item.unlink(missing_ok=True)
                        removed += 1
        return removed

    def register_photo(self):
        capture = self.engine.photo_capture
        if capture and capture["id"] not in self.pending_photos:
            name = f"mission-{capture['scenario']}-{capture['time_s']}s-{capture['id']}.png"
            capture["filename"] = name
            if not capture.get("saved"):
                self.pending_photos[capture["id"]] = capture
                if len(self.pending_photos) > 32:
                    del self.pending_photos[next(iter(self.pending_photos))]

    def save_photo(self, name, data):
        with self.lock:
            self.register_photo()
            if not self.photo_name.fullmatch(name):
                raise ValueError("Unknown photograph")
            target = self.photos_dir / name
            if target.is_file():
                return
            ticket = self.pending_photos.get(name[-36:-4])
            if not ticket or ticket["filename"] != name:
                raise ValueError("This flight has no completed exposure for that photograph")
            if (not data.startswith(b"\x89PNG\r\n\x1a\n") or len(data) < 57 or
                data[12:16] != b"IHDR" or struct.unpack(">II", data[16:24]) != (1280, 800)):
                raise ValueError("Expected a 1280 by 800 PNG photograph")
            offset = 8
            has_pixels = False
            kind = b""
            while offset + 12 <= len(data):
                size, kind = struct.unpack_from(">I4s", data, offset)
                end = offset + 8 + size
                if end+4 > len(data) or zlib.crc32(data[offset+4:end]) != int.from_bytes(data[end:end+4], "big"):
                    raise ValueError("Incomplete photograph")
                has_pixels |= kind == b"IDAT" and size > 0
                offset = end+4
                if kind == b"IEND":
                    break
            if offset != len(data) or kind != b"IEND" or not has_pixels:
                raise ValueError("Incomplete photograph")
            self.photos_dir.mkdir(parents=True, exist_ok=True)
            with NamedTemporaryFile(dir=self.photos_dir, delete=False) as stream:
                temporary = Path(stream.name)
                try:
                    stream.write(data)
                    stream.close()
                    temporary.replace(target)
                finally:
                    temporary.unlink(missing_ok=True)
            ticket["saved"] = True
            del self.pending_photos[ticket["id"]]

    def shutdown(self) -> None:
        self._stop_event.set()
        self._thread.join(timeout=2.0)
        if self.phone_bridge is not None:
            self.phone_bridge.stop()
        with self.lock:
            t_now = self.engine.backend.get_ground_truth().time_s
            self.logger.log_session_end(
                end_time_s=t_now,
                stop_reason="SERVER_SHUTDOWN",
                outcome=self.engine.outcome,
                success=self.engine.success,
            )
            self.logger.close()

    def _loop(self) -> None:
        while not self._stop_event.is_set():
            with self.lock:
                dt_sleep = self.engine.cfg.dt
                if self.phone_bridge is not None:
                    should_step = self.phone_bridge.pre_step_locked(self)
                    if should_step and not self.engine.finished:
                        self.engine.step()
                        self.phone_bridge.post_step_locked(self)
                else:
                    self._expire_pilot_input_locked()
                    if self.running and not self.engine.finished:
                        steps = max(1, int(round(self.sim_speed)))
                        for _ in range(steps):
                            if not self.engine.finished:
                                self.engine.step()
                        if self.engine.finished:
                            self.running = False
                            self._record_finished_run_locked()
            time.sleep(max(0.02, min(0.1, dt_sleep)))

    def _expire_pilot_input_locked(self) -> None:
        if self._pilot_input_at is not None and time.monotonic() - self._pilot_input_at > self.pilot_input_timeout_s:
            # Clear sticks directly: set_pilot_input can switch navigation mode,
            # while failsafe states must remain under the controller's authority.
            self.engine.controller.pilot_body_vel = Vec3()
            self.engine.controller.pilot_yaw_rate_dps = 0.0
            self._pilot_input_at = None

    def _record_finished_run_locked(self) -> None:
        if self._recorded_current_finish or not self.engine.finished:
            return
        self.register_photo()
        self._recorded_current_finish = True
        summary = self.engine.run_to_completion().to_dict()
        self.run_history.insert(0, summary)
        self.run_history = self.run_history[:40]

    def get_state(self) -> Dict[str, Any]:
        with self.lock:
            self.register_photo()
            state = self.engine.get_live_state()
            state["pending_photo"] = next(iter(self.pending_photos.values()), None)
            state["running"] = self.running
            state["sim_speed"] = self.sim_speed
            state["pilot_session"] = self.engine.controller.pilot_session
            state["session_started"] = self.session_started
            state["start_location_selected"] = self.start_location_selected
            state["start_location"] = copy.deepcopy(self.start_location) if self.start_location is not None else None
            is_armed = (
                self.engine.decision.gate_state == "AUTHORIZED"
                and self.engine.attack_sim.armed
                and self._armed_attack_snapshot is not None
            )
            state["armed_attack"] = copy.deepcopy(self._armed_attack_snapshot) if is_armed else None
            state["run_history"] = self.run_history[:15]
            state["last_eval_summary"] = self.last_eval["summary"] if self.last_eval else None
            state["phone_hil"] = self.phone_bridge.get_state(self) if self.phone_bridge is not None else None
            return state

    def handle_phone(self, body: Dict[str, Any]) -> Dict[str, Any]:
        if self.phone_bridge is None:
            raise ValueError("Phone HIL bridge is not enabled (start run_gui.py with --phone-transport)")
        action = str(body.get("action", ""))
        if action == "set_act":
            return self.phone_bridge.set_act(self, str(body.get("act", "")))
        if action == "reset":
            return self.phone_bridge.reset_act(self)
        raise ValueError("Unknown phone action (use set_act or reset)")

    def handle_control(self, body: Dict[str, Any], source: str = "host") -> Dict[str, Any]:
        _validate_control(body)
        action = str(body.get("action", ""))
        with self.lock:
            t_before = self.engine.backend.get_ground_truth().time_s
            self.register_photo()
            if action in {
                "reset", "set_seed", "set_scenario", "set_mode", "hold", "abort_mission",
                "set_start_location", "start_session", "clear_start", "set_world",
            }:
                self._pilot_input_at = None
                self.engine.controller.pilot_body_vel = Vec3()
                self.engine.controller.pilot_yaw_rate_dps = 0.0
            try:
                return self._handle_control_locked(action, body, source, t_before)
            except Exception as exc:
                self.logger.log_action(source, f"control:{action}", body, sim_time_s=t_before, ok=False, detail=str(exc))
                raise

    def _handle_control_locked(
        self, action: str, body: Dict[str, Any], source: str, t_before: float
    ) -> Dict[str, Any]:
            if action == "set_world":
                world_id = str(body.get("world_id", "ny_i95"))
                self.running = False
                self.session_started = False
                self.start_location_selected = False
                self.start_location = None
                self._recorded_current_finish = False
                self._armed_attack_snapshot = None
                apply_world_profile(self.engine.cfg, world_id)
                benchmark_site = SiteGeometry()
                self.engine.cfg.site.default_start = benchmark_site.default_start
                self.engine.cfg.site.default_waypoints = list(benchmark_site.default_waypoints)
                self.engine.cfg.dt = 0.04
                self.engine.cfg.authorized_uav = False
                self.engine.cfg.attack.attack_type = "none"
                self.engine.reset(self.engine.cfg, auto_decision=False, pilot_mode=True)
            elif action == "set_start_location":
                x, y, z = _parse_and_validate_start_location(body, self.engine.cfg)
                self.engine.cfg.site.default_start = (x, y, z)
                self.engine.cfg.dt = 0.04
                self.engine.cfg.authorized_uav = False
                if self.engine.cfg.attack.attack_type == "benign_noisy":
                    self.engine.cfg.attack.attack_type = "none"
                self.start_location = _format_start_location(x, y, z, self.engine.cfg)
                self.start_location_selected = True
                self.session_started = False
                self.running = False
                self._recorded_current_finish = False
                self._armed_attack_snapshot = None
                self.engine.reset(self.engine.cfg, auto_decision=False, pilot_mode=True)
            elif action == "start_session":
                mode = str(body.get("mode", "PILOT"))
                if "start" in body and body["start"] is not None:
                    x, y, z = _parse_and_validate_start_location(body["start"], self.engine.cfg)
                    self.engine.cfg.site.default_start = (x, y, z)
                    self.start_location = _format_start_location(x, y, z, self.engine.cfg)
                    self.start_location_selected = True
                elif mode == "PILOT" and not self.start_location_selected:
                    raise ValueError(
                        "Choose a starting location on the map or enter coordinates before starting manual flight."
                    )
                elif mode in ("SCRIPTED", "WAYPOINT"):
                    benchmark_site = SiteGeometry()
                    self.engine.cfg.site.default_start = benchmark_site.default_start
                    self.engine.cfg.site.default_waypoints = list(benchmark_site.default_waypoints)
                    self.start_location = _format_start_location(*benchmark_site.default_start, self.engine.cfg)
                    self.start_location_selected = True
                is_pilot = mode == "PILOT"
                self.engine.cfg.dt = 0.04 if is_pilot else 0.1
                self.engine.cfg.authorized_uav = bool(body.get("authorized_uav", False))
                use_auto = bool(body.get("auto_decision", False))
                if not use_auto:
                    self.engine.cfg.attack.attack_type = "none"
                elif not self.engine.cfg.authorized_uav and self.engine.cfg.attack.attack_type == "benign_noisy":
                    self.engine.cfg.attack.attack_type = "none"
                self._recorded_current_finish = False
                self._armed_attack_snapshot = None
                self.engine.reset(self.engine.cfg, auto_decision=use_auto, pilot_mode=is_pilot)
                if mode == "WAYPOINT":
                    self.engine.controller.set_mode("WAYPOINT")
                self.session_started = True
                self.running = True
            elif action == "clear_start":
                self.running = False
                self.session_started = False
                self.start_location_selected = False
                self.start_location = None
                self._recorded_current_finish = False
                self._armed_attack_snapshot = None
                self.engine.cfg.dt = 0.04
                self.engine.cfg.authorized_uav = False
                self.engine.cfg.attack.attack_type = "none"
                self.engine.reset(self.engine.cfg, auto_decision=False, pilot_mode=True)
            elif action == "play":
                if not self.session_started:
                    if self.engine.controller.pilot_session and not self.start_location_selected:
                        raise ValueError(
                            "Choose a starting location on the map or enter coordinates before starting manual flight."
                        )
                    self.session_started = True
                if self.engine.finished:
                    is_pilot = self.engine.controller.pilot_session
                    keep_auto = False if is_pilot else self.engine.auto_decision
                    if not keep_auto:
                        self.engine.cfg.attack.attack_type = "none"
                    self.engine.reset(self.engine.cfg, auto_decision=keep_auto, pilot_mode=is_pilot)
                    self._recorded_current_finish = False
                    self._armed_attack_snapshot = None
                self.running = True
            elif action == "pause":
                self.running = False
            elif action == "step":
                if not self.session_started and self.engine.controller.pilot_session and not self.start_location_selected:
                    raise ValueError(
                        "Choose a starting location on the map or enter coordinates before starting manual flight."
                    )
                self.running = False
                if not self.engine.finished:
                    self.engine.step()
                    if self.engine.finished:
                        self._record_finished_run_locked()
            elif action == "reset":
                is_pilot = bool(body.get("pilot_mode", self.engine.controller.pilot_session))
                keep_auto = False if is_pilot else self.engine.auto_decision
                if not keep_auto:
                    self.engine.cfg.attack.attack_type = "none"
                self._recorded_current_finish = False
                self._armed_attack_snapshot = None
                self.engine.cfg.dt = 0.04 if is_pilot else 0.1
                self.engine.reset(self.engine.cfg, auto_decision=keep_auto, pilot_mode=is_pilot)
                self.running = bool(is_pilot and self.session_started)
            elif action == "set_speed":
                self.sim_speed = max(0.5, min(5.0, float(body.get("sim_speed", 1.0))))
            elif action == "set_seed":
                is_pilot = self.engine.controller.pilot_session
                keep_auto = False if is_pilot else self.engine.auto_decision
                if not keep_auto:
                    self.engine.cfg.attack.attack_type = "none"
                self._recorded_current_finish = False
                self._armed_attack_snapshot = None
                self.engine.cfg.seed = int(body.get("seed", 42))
                self.engine.reset(self.engine.cfg, auto_decision=keep_auto, pilot_mode=is_pilot)
                self.running = bool(is_pilot and self.session_started)
            elif action == "set_scenario":
                # Resetting benchmark scenario preset (used on Scripted preset selector & tests)
                self.running = False
                self._recorded_current_finish = False
                self._armed_attack_snapshot = None
                atk_type = str(body.get("attack_type", "none"))
                cfg = copy.deepcopy(self.engine.cfg)
                keep_pilot = bool(body.get("keep_pilot", False))
                if keep_pilot:
                    cfg.attack.attack_type = atk_type
                else:
                    cfg.attack = AttackConfig(attack_type=atk_type)
                cfg.authorized_uav = bool(body.get("authorized_uav", atk_type == "benign_noisy"))
                if atk_type == "comms_dos":
                    cfg.attack.duration_s = 30.0
                elif atk_type == "unauthorized_cmd":
                    cfg.attack.duration_s = 45.0
                elif atk_type in ("gnss_spoofing", "replay"):
                    cfg.attack.duration_s = 115.0
                if not keep_pilot:
                    benchmark_site = SiteGeometry()
                    cfg.site.default_start = benchmark_site.default_start
                    cfg.site.default_waypoints = list(benchmark_site.default_waypoints)
                    self.start_location = _format_start_location(*benchmark_site.default_start, cfg)
                    self.start_location_selected = True
                    self.session_started = True
                cfg.dt = 0.04 if keep_pilot else 0.1
                self.engine.reset(cfg, auto_decision=not keep_pilot, pilot_mode=keep_pilot)
                if keep_pilot and self.session_started:
                    self.running = True
            elif action == "set_mode":
                mode = str(body.get("mode", "PILOT"))
                cur_pos = self.engine.backend.get_ground_truth().position
                self.engine.controller.set_mode(mode, current_pos=cur_pos)
                if mode == "PILOT":
                    self.engine.cfg.dt = 0.04
                    self.engine.auto_decision = False
                    self.engine.decision.auto_mode = False
                    self.engine.finished = False
                    self.running = bool(self.session_started)
                elif mode in ("SCRIPTED", "WAYPOINT"):
                    self.engine.cfg.dt = 0.1
                    use_auto = bool(body.get("auto_decision", False))
                    self.engine.auto_decision = use_auto
                    self.engine.decision.auto_mode = use_auto
                    if not self.engine.finished:
                        self.running = bool(self.session_started)
            elif action == "pilot_input":
                if not self.session_started:
                    self._pilot_input_at = None
                    self.engine.controller.pilot_body_vel = Vec3()
                    self.engine.controller.pilot_yaw_rate_dps = 0.0
                    self.running = False
                    return self.get_state()
                fwd = float(body.get("fwd", 0.0))
                right = float(body.get("right", 0.0))
                up = float(body.get("up", 0.0))
                yaw_rate = float(body.get("yaw_rate", 0.0))
                self.engine.controller.set_pilot_input(fwd, right, up, yaw_rate)
                self._pilot_input_at = time.monotonic()
                if not self.running and (abs(fwd) > 0.01 or abs(right) > 0.01 or abs(up) > 0.01 or abs(yaw_rate) > 0.1):
                    self.engine.finished = False
                    self.running = True
            elif action == "takeoff":
                if not self.session_started:
                    return self.get_state()
                self.engine.controller.takeoff()
                self._pilot_input_at = time.monotonic()
                self.engine.finished = False
                self.running = True
            elif action in ("descend", "land"):
                if not self.session_started:
                    return self.get_state()
                self.engine.controller.descend()
                self._pilot_input_at = time.monotonic()
                self.running = True
            elif action == "hold":
                self.engine.controller.hold()
            elif action == "abort_mission":
                self.engine.controller.set_mode("ABORTED")
                self.engine._finalize(self.engine.backend.get_ground_truth().time_s, reason="MANUAL_ABORT")
                self._record_finished_run_locked()
                self.running = False
            elif action == "manual_input":
                vx = float(body.get("vx", 0.0))
                vy = float(body.get("vy", 0.0))
                vz = float(body.get("vz", 0.0))
                yaw_rate = float(body.get("yaw_rate", 0.0))
                self.engine.controller.set_mode("MANUAL")
                self.engine.controller.set_manual_input(vx, vy, vz, yaw_rate)
            elif action in ("set_waypoints", "reset_waypoints"):
                cfg = self.engine.cfg
                if action == "reset_waypoints":
                    parsed = list(SiteGeometry().default_waypoints)
                else:
                    points = body.get("waypoints")
                    if not points:
                        raise ValueError("Supply at least one waypoint")
                    if body.get("surface_pick_last") is True:
                        x, y, z = points[-1]
                        points = [*points[:-1], dict(x=x, y=y, z=z, surface_pick=True)]
                    parsed = [_parse_and_validate_start_location(p, cfg) for p in points]
                    if any(max(abs(x), abs(y)) > cfg.site.outer_half_size for x, y, _ in parsed):
                        raise ValueError("Waypoint is outside the flight envelope")
                cfg.site.default_waypoints = parsed
                self.engine.controller.set_waypoints(parsed, preserve_progress=(action == "set_waypoints"))
                self.engine.safety.update_route(cfg)
            self.logger.log_action(
                source,
                f"control:{action}",
                body,
                sim_time_s=self.engine.backend.get_ground_truth().time_s,
                ok=True,
                detail=f"mode={self.engine.controller.flight_mode} running={self.running}",
            )
            return self.get_state()

    def handle_attack(self, body: Dict[str, Any], source: str = "host") -> Dict[str, Any]:
        """Configure, arm, launch, or stop cyberattacks LIVE in mid-flight without resetting!"""
        _validate_attack(body)
        action = str(body.get("action", "configure"))
        with self.lock:
            t_now = self.engine.backend.get_ground_truth().time_s
            try:
                res = self._handle_attack_locked(action, body, t_now)
            except Exception as exc:
                self.logger.log_action(source, f"attack:{action}", body, sim_time_s=t_now, ok=False, detail=str(exc))
                raise
            self.logger.log_action(
                source,
                f"attack:{action}",
                body,
                sim_time_s=t_now,
                ok=bool(res.get("ok", True)),
                detail=str(res.get("reason") or f"gate={self.engine.decision.gate_state}"),
            )
            return res

    def _handle_attack_locked(self, action: str, body: Dict[str, Any], t_now: float) -> Dict[str, Any]:
            truth_pos = self.engine.backend.get_ground_truth().position
            # Ensure expired effects clear active state before gating checks
            self.engine.attack_sim.is_effect_window(t_now)

            if action in ("launch", "authorize_arm") and self.engine.finished:
                return {"ok": False, "reason": "Start a new flight before testing another effect.", "state": self.get_state()}
            if action == "launch" and not self.session_started:
                return {"ok": False, "reason": "Start the flight before applying an effect.", "state": self.get_state()}

            if action == "stop":
                self.engine.attack_sim.stop(t_now)
                self.engine.attack_sim.armed = False
                self.engine.decision.authorized = False
                self.engine.decision.gate_state = "IDLE"
                self._armed_attack_snapshot = None
                truth_state = self.engine.backend.get_ground_truth()
                self.engine.estimator.sync_state(truth_state.position, truth_state.velocity, truth_state.attitude)
                self.engine.controller.clear_attack_latches_for_pilot(truth_pos, time_s=t_now)
                self.engine.bus.record_event(
                    t_now,
                    "POST_INTERVENTION",
                    "CounterUAVDecisionModule",
                    "EFFECT_STOPPED_LIVE",
                    "Stopped cyber effect; live C2 & GNSS restored",
                )
                return {"ok": True, "state": self.get_state()}

            if action in {"configure", "authorize_arm"} and self.engine.attack_sim.active:
                raise ValueError("Stop the active effect before changing experiment or parameters.")

            atk = self.engine.cfg.attack

            if action == "launch":
                if (
                    self.engine.decision.gate_state != "AUTHORIZED"
                    or not self.engine.attack_sim.armed
                    or self._armed_attack_snapshot is None
                ):
                    return {
                        "ok": False,
                        "reason": "Authorize and arm the experiment before applying it.",
                        "state": self.get_state(),
                    }
                candidate = _apply_body_to_attack_snapshot(self._armed_attack_snapshot, body)
                if candidate != self._armed_attack_snapshot or _attack_snapshot(atk) != self._armed_attack_snapshot:
                    self.engine.attack_sim.armed = False
                    self.engine.decision.authorized = False
                    self.engine.decision.gate_state = "IDLE"
                    self._armed_attack_snapshot = None
                    return {
                        "ok": False,
                        "reason": "Parameters changed since arming. Authorize and arm again.",
                        "state": self.get_state(),
                    }
                gate_breach = (
                    self.engine.safety.active_safety_breach
                    if self.engine.controller.pilot_session
                    else self.engine.safety.safety_breach
                )
                gate_reasons = (
                    self.engine.safety.active_safety_reasons
                    if self.engine.controller.pilot_session
                    else self.engine.safety.safety_reasons
                )
                safe, reason = self.engine.decision.check_authorization_and_safety(
                    truth_pos, gate_breach, gate_reasons
                )
                if not safe:
                    self.engine.attack_sim.armed = False
                    self.engine.decision.authorized = False
                    self.engine.decision.gate_state = "BLOCKED"
                    self._armed_attack_snapshot = None
                    return {
                        "ok": False,
                        "reason": reason,
                        "state": self.get_state(),
                    }
                if atk.attack_type in ("none", "benign_noisy"):
                    self.engine.attack_sim.armed = False
                    self.engine.decision.authorized = False
                    self.engine.decision.gate_state = "IDLE"
                    self._armed_attack_snapshot = None
                    return {
                        "ok": False,
                        "reason": "Select an active experiment before applying it.",
                        "state": self.get_state(),
                    }
                self.engine.decision.authorized = True
                if self.engine.decision.timeline.threat_identified_s is None:
                    self.engine.decision.timeline.threat_identified_s = t_now
                if self.engine.decision.timeline.auth_checked_s is None:
                    self.engine.decision.timeline.auth_checked_s = t_now
                self.engine.decision.timeline.attack_start_s = t_now
                self.engine.decision.timeline.effect_observed_s = None
                self.engine.decision.gate_state = "ACTIVE"
                self._armed_attack_snapshot = None
                self.engine.controller.last_command_response = None
                self.engine.attack_sim.launch(t_now)
                if not self.running and self.session_started:
                    self.running = True
                self.engine.bus.record_event(
                    t_now,
                    "POST_INTERVENTION",
                    "CounterUAVDecisionModule",
                    "EFFECT_LAUNCHED_LIVE",
                    f"Live {atk.attack_type} injected at t={t_now:.1f}s against moving UAV ({truth_pos.x:.0f},{truth_pos.y:.0f},{truth_pos.z:.0f})",
                )
                return {"ok": True, "state": self.get_state()}

            # Live experiment configuration is an operator workflow. Selecting
            # an effect must not inherit a scripted benchmark's timed auto-fire.
            # Explicit local advanced callers may still request automatic mode.
            if action in {"configure", "authorize_arm"} and "auto_decision" not in body:
                self.engine.auto_decision = False
                self.engine.decision.auto_mode = False

            previous_snapshot = _attack_snapshot(atk)
            previous_start_time = float(atk.start_time_s)

            if "attack_type" in body:
                atk.attack_type = str(body["attack_type"])
                self.engine.scenario_label = "baseline" if atk.attack_type == "none" else atk.attack_type
            if "start_time_s" in body:
                atk.start_time_s = float(body["start_time_s"])
            if "duration_s" in body:
                atk.duration_s = float(body["duration_s"])
            if any(key in body for key in ("spoof_bias_x", "spoof_bias_y", "spoof_bias_z")):
                bx = float(body.get("spoof_bias_x", atk.spoof_bias_xyz[0]))
                by = float(body.get("spoof_bias_y", atk.spoof_bias_xyz[1]))
                bz = float(body.get("spoof_bias_z", atk.spoof_bias_xyz[2]))
                atk.spoof_bias_xyz = (bx, by, bz)
            if "spoof_mode" in body:
                atk.spoof_mode = str(body["spoof_mode"])
            if "spoof_ramp_s" in body:
                atk.spoof_ramp_s = max(0.5, min(30.0, float(body["spoof_ramp_s"])))
            if "dos_drop_rate" in body:
                atk.dos_drop_rate = max(0.0, min(1.0, float(body["dos_drop_rate"])))
            if "dos_latency_s" in body:
                atk.dos_latency_s = max(0.0, float(body["dos_latency_s"]))
            if "dos_blackout" in body:
                atk.dos_blackout = bool(body["dos_blackout"])
            if "replay_window_s" in body:
                atk.replay_window_s = max(1.0, float(body["replay_window_s"]))
            if "unauth_command" in body:
                atk.unauth_command = str(body["unauth_command"])
            if "target_requires_auth" in body:
                atk.target_requires_auth = bool(body["target_requires_auth"])
            if "auto_safety_abort" in body:
                atk.auto_safety_abort = bool(body["auto_safety_abort"])
            if "auto_decision" in body:
                self.engine.auto_decision = bool(body["auto_decision"])
                self.engine.decision.auto_mode = self.engine.auto_decision
            self.engine.attack_sim.atk = atk

            if action == "configure":
                current_snapshot = _attack_snapshot(atk)
                changed = (
                    current_snapshot != previous_snapshot
                    or float(atk.start_time_s) != previous_start_time
                    or atk.attack_type in ("none", "benign_noisy")
                )
                if changed:
                    self.engine.attack_sim.armed = False
                    self.engine.decision.authorized = False
                    self.engine.decision.gate_state = "IDLE"
                    self._armed_attack_snapshot = None
                return {"ok": True, "state": self.get_state()}

            if action == "authorize_arm":
                if atk.attack_type in ("none", "benign_noisy"):
                    self.engine.attack_sim.armed = False
                    self.engine.decision.authorized = False
                    self.engine.decision.gate_state = "BLOCKED"
                    self._armed_attack_snapshot = None
                    return {
                        "ok": False,
                        "reason": "Select an active experiment before authorizing and arming.",
                        "state": self.get_state(),
                    }
                gate_breach = (
                    self.engine.safety.active_safety_breach
                    if self.engine.controller.pilot_session
                    else self.engine.safety.safety_breach
                )
                gate_reasons = (
                    self.engine.safety.active_safety_reasons
                    if self.engine.controller.pilot_session
                    else self.engine.safety.safety_reasons
                )
                ok, reason = self.engine.decision.check_authorization_and_safety(
                    truth_pos, gate_breach, gate_reasons
                )
                if self.engine.decision.timeline.threat_identified_s is None:
                    self.engine.decision.timeline.threat_identified_s = t_now
                self.engine.decision.timeline.auth_checked_s = t_now
                self.engine.decision.authorized = ok
                self.engine.decision.gate_state = "AUTHORIZED" if ok else "BLOCKED"
                if ok:
                    self.engine.attack_sim.arm()
                    self._armed_attack_snapshot = _attack_snapshot(atk)
                    self.engine.bus.record_event(
                        t_now, "PRE_INTERVENTION", "CounterUAVDecisionModule", "AUTH_SAFETY_PASSED", reason
                    )
                else:
                    self.engine.attack_sim.armed = False
                    self._armed_attack_snapshot = None
                    self.engine.bus.record_event(
                        t_now, "PRE_INTERVENTION", "CounterUAVDecisionModule", "AUTH_SAFETY_BLOCKED", reason
                    )
                return {"ok": ok, "reason": reason, "state": self.get_state()}

            return {"ok": True, "state": self.get_state()}

    def handle_evaluate(self, body: Dict[str, Any]) -> Dict[str, Any]:
        _number(body, "trials_per_condition", 2, 100)
        _number(body, "base_seed", 0, 2147483647)
        for key in ("trials_per_condition", "base_seed"):
            if key in body and int(body[key]) != body[key]:
                raise ValueError(f"{key} must be an integer")
        trials = max(2, min(100, int(body.get("trials_per_condition", 20))))
        base_seed = int(body.get("base_seed", 1000))
        with self.evaluation_lock:
            res = run_monte_carlo_suite(
                trials_per_condition=trials,
                base_seed=base_seed,
                output_dir=self.results_dir,
            )
        with self.lock:
            self.last_eval = res
        return res

    def export_csv(self) -> str:
        with self.lock:
            rows = [t.to_dict() for t in self.engine.bus.telemetry_history]
        buf = io.StringIO()
        writer = csv.writer(buf)
        writer.writerow([
            "time_s", "ref_x", "ref_y", "ref_z", "rep_x", "rep_y", "rep_z",
            "e_k", "path_deviation", "flight_mode", "nav_status", "link_status",
            "link_health", "security_status", "attack_active", "protected_zone_intrusion", "safety_breach"
        ])
        for r in rows:
            writer.writerow([
                r["time_s"],
                r["p_reference"]["x"], r["p_reference"]["y"], r["p_reference"]["z"],
                r["p_reported"]["x"], r["p_reported"]["y"], r["p_reported"]["z"],
                r["e_k"], r["path_deviation"], r["flight_mode"], r["nav_status"],
                r["link_status"], r["link_health"], r["security_status"],
                r["attack_active"], r["protected_zone_intrusion"], r["safety_breach"],
            ])
        return buf.getvalue()


def _make_handler(ctrl: SimulationControllerState, lab: LabAccess | None = None):
    lab = lab or LabAccess()

    class Handler(BaseHTTPRequestHandler):
        def handle(self) -> None:
            # A browser closing its tab is a normal end of a polling connection.
            try:
                super().handle()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, TimeoutError):
                self.close_connection = True

        def setup(self) -> None:
            super().setup()
            self.connection.settimeout(5)

        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def _local(self) -> bool:
            try:
                return ipaddress.ip_address(self.client_address[0]).is_loopback
            except ValueError:
                return False

        def _send_json(self, payload: Any, status: int = HTTPStatus.OK) -> None:
            data = json.dumps(payload, allow_nan=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Referrer-Policy", "no-referrer")
            self.end_headers()
            self.wfile.write(data)

        def _drain_request_body(self) -> None:
            """Drain a bounded incoming body before early rejection on Windows sockets."""
            if self.headers.get("Transfer-Encoding"):
                self.close_connection = True
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                self.close_connection = True
                return
            if length <= 0:
                return
            cap = MAX_REQUEST_BYTES * 2
            remaining = min(length, cap)
            if length > cap:
                self.close_connection = True
            try:
                while remaining > 0:
                    chunk = self.rfile.read(min(8192, remaining))
                    if not chunk:
                        break
                    remaining -= len(chunk)
            except OSError:
                self.close_connection = True

        def _guard(self, mutation: bool = False) -> bool:
            # Trust neither forwarded IP headers nor arbitrary DNS hostnames.
            raw_host = self.headers.get("Host", "")
            try:
                host = urlparse("//" + raw_host)
                server_port = self.server.server_port if isinstance(self.server, ThreadingHTTPServer) else lab.port
                valid = host.hostname is not None and host.hostname in lab.hosts and host.port == server_port
            except ValueError:
                valid = False
            if not valid:
                if mutation:
                    self._drain_request_body()
                self._send_json({"error": "Use the local simulator address"}, HTTPStatus.FORBIDDEN)
                return False
            origin = self.headers.get("Origin")
            if mutation and origin:
                parsed = urlparse(origin)
                if parsed.scheme != "http" or parsed.netloc.lower() != raw_host.lower():
                    self._drain_request_body()
                    self._send_json({"error": "Cross-origin simulator requests are not allowed"}, HTTPStatus.FORBIDDEN)
                    return False
            return True

        def _lab_authorized(self, mutation: bool = False) -> bool:
            token = self.headers.get("X-Aeris-Lab-Token", "")
            auth = self.headers.get("Authorization", "")
            if not token and auth.startswith("Bearer "):
                token = auth[7:]
            status = lab.authorize(token, self.client_address[0], mutation)
            if status != HTTPStatus.OK:
                if mutation:
                    self._drain_request_body()
                reason = "Too many lab requests; retry shortly" if status == HTTPStatus.TOO_MANY_REQUESTS else "Pairing required or expired"
                self._send_json({"error": reason}, status)
                return False
            return True

        def _read_json(self) -> Dict[str, Any]:
            if self.headers.get("Transfer-Encoding"):
                raise ValueError("Chunked request bodies are not supported")
            length = int(self.headers.get("Content-Length", "0"))
            if length < 0:
                raise ValueError("Content-Length must not be negative")
            if length > MAX_REQUEST_BYTES:
                # Closing a Windows socket with unread incoming data can reset it
                # before the client receives our error. Drain a bounded, modest
                # excess without ever parsing it or allocating an oversized body.
                # Large/slow senders remain capped by this allowance and the
                # connection's five-second timeout.
                self._drain_request_body()
                raise RequestBodyTooLarge("Request body exceeds the 64 KiB limit")
            raw = self.rfile.read(length) if length else b"{}"
            def reject_constant(value: str) -> None:
                raise ValueError("JSON numbers must be finite")
            try:
                body = json.loads(raw.decode("utf-8"), parse_constant=reject_constant)
            except RecursionError as exc:
                raise ValueError("JSON nesting is too deep") from exc
            if not isinstance(body, dict):
                raise ValueError("JSON body must be an object")
            # Python's JSON decoder can overflow a normal exponent (1e999) to inf.
            def check_finite(value: Any, depth: int = 0) -> None:
                if depth > 20:
                    raise ValueError("JSON nesting is too deep")
                if isinstance(value, float) and not math.isfinite(value):
                    raise ValueError("JSON numbers must be finite")
                if isinstance(value, dict):
                    for item in value.values():
                        check_finite(item, depth + 1)
                elif isinstance(value, list):
                    for item in value:
                        check_finite(item, depth + 1)
            check_finite(body)
            return body

        def do_GET(self) -> None:  # noqa: N802
            if not self._guard():
                return
            path = urlparse(self.path).path
            if path == "/api/lab/state":
                with lab.lock:
                    if self._lab_authorized():
                        self._send_json(ctrl.get_state())
                return
            if path == "/api/lab/status":
                if self._local():
                    self._send_json(lab.status())
                else:
                    self._send_json({"error": "Host-only endpoint"}, HTTPStatus.FORBIDDEN)
                return
            if path.startswith("/api/") and not self._local():
                self._send_json({"error": "Use the paired lab endpoints"}, HTTPStatus.FORBIDDEN)
                return
            if path in ("/api/state", "/api/export/json"):
                self._send_json(ctrl.get_state())
                return
            if path == "/api/export/csv":
                raw = ctrl.export_csv().encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/csv; charset=utf-8")
                self.send_header("Content-Disposition", 'attachment; filename="telemetry_log.csv"')
                self.send_header("Content-Length", str(len(raw)))
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                self.wfile.write(raw)
                return
            if path in ("/api/export/log", "/api/export/blackbox.jsonl"):
                is_jsonl = path.endswith(".jsonl")
                raw = (ctrl.logger.read_jsonl_log() if is_jsonl else ctrl.logger.read_text_log()).encode("utf-8")
                fname = "session_blackbox.jsonl" if is_jsonl else "session_flight.log"
                mime = "application/x-ndjson; charset=utf-8" if is_jsonl else "text/plain; charset=utf-8"
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", mime)
                self.send_header("Content-Disposition", f'attachment; filename="{fname}"')
                self.send_header("Content-Length", str(len(raw)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                self.wfile.write(raw)
                return
            if path in ("/api/export/trials.csv", "/api/export/summary.json"):
                fname = "trials.csv" if path.endswith("trials.csv") else "summary.json"
                mime = "text/csv; charset=utf-8" if fname.endswith(".csv") else "application/json; charset=utf-8"
                export_file = ctrl.results_dir / fname
                if not export_file.is_file():
                    self._send_json({"error": f"Benchmark {fname} not generated yet"}, HTTPStatus.NOT_FOUND)
                    return
                raw = export_file.read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", mime)
                self.send_header("Content-Disposition", f'attachment; filename="{fname}"')
                self.send_header("Content-Length", str(len(raw)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                self.wfile.write(raw)
                return
            if path == "/api/photos":
                files = sorted((p for p in ctrl.photos_dir.glob("mission-*.png") if ctrl.photo_name.fullmatch(p.name)),
                               key=lambda p: p.stat().st_mtime_ns, reverse=True)
                self._send_json([p.name for p in files])
                return
            if path.startswith("/api/photos/"):
                name = path.removeprefix("/api/photos/")
                if not ctrl.photo_name.fullmatch(name) or not (ctrl.photos_dir / name).is_file():
                    self._send_json({"error": "Photograph not found"}, HTTPStatus.NOT_FOUND)
                    return
                target = ctrl.photos_dir / name
            elif path.startswith("/api/charts/"):
                target = (ctrl.results_dir / "charts" / Path(path).name).resolve()
                root = (ctrl.results_dir / "charts").resolve()
                if root not in target.parents or not target.is_file():
                    self._send_json({"error": "Chart not generated yet"}, HTTPStatus.NOT_FOUND)
                    return
            else:
                relative = "index.html" if path in ("/", "") else path.lstrip("/")
                target = (STATIC_DIR / relative).resolve()
                if STATIC_DIR.resolve() not in target.parents:
                    self._send_json({"error": "Forbidden"}, HTTPStatus.FORBIDDEN)
                    return
                if not target.is_file():
                    self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND)
                    return
            mime, _ = mimetypes.guess_type(str(target))
            raw = target.read_bytes()
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", mime or "application/octet-stream")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("X-Content-Type-Options", "nosniff")
            # Optional OSM street tiles require a normal browser Referer. Only
            # the simulator origin is sent cross-origin, never paths or tokens.
            self.send_header("Referrer-Policy", "strict-origin-when-cross-origin")
            self.end_headers()
            self.wfile.write(raw)

        def _lab_attack(self, body: Dict[str, Any]) -> Dict[str, Any]:
            permitted = {"action", "attack_type", "duration_s", "spoof_bias_x", "spoof_bias_y", "spoof_bias_z",
                         "spoof_mode", "spoof_ramp_s", "dos_drop_rate", "dos_latency_s", "dos_blackout",
                         "replay_window_s", "auto_safety_abort"}
            if set(body) - permitted:
                raise ValueError("Unsupported lab parameter")
            _validate_attack(body, core_only=True)
            if body.get("auto_safety_abort") is False:
                raise ValueError("The paired lab always keeps the safety stop enabled")
            body = {**body, "auto_safety_abort": True}
            action = body.get("action", "configure")
            with ctrl.lock:
                if action in {"configure", "authorize_arm"}:
                    # Paired devices never receive the advanced auto-fire switch.
                    ctrl.engine.auto_decision = False
                    ctrl.engine.decision.auto_mode = False
                selected = body.get("attack_type", ctrl.engine.cfg.attack.attack_type)
                if action != "stop" and selected not in CORE_ATTACKS:
                    raise ValueError("Select one of the three core effects first")
                result = ctrl.handle_attack(body, source="paired_lab")
                if action in {"configure", "stop"}:
                    ctrl.engine.attack_sim.armed = False
                    ctrl.engine.decision.authorized = False
                    ctrl.engine.decision.gate_state = "IDLE"
                    ctrl._armed_attack_snapshot = None
                    result["state"] = ctrl.get_state()
                return result

        def do_POST(self) -> None:  # noqa: N802
            if not self._guard(mutation=True):
                return
            path = urlparse(self.path).path
            if path == "/api/lab/attack":
                with lab.lock:
                    if not self._lab_authorized(mutation=True):
                        return
                    try:
                        self._send_json(self._lab_attack(self._read_json()))
                    except RequestBodyTooLarge as exc:
                        self.close_connection = True
                        self._send_json({"error": str(exc)}, HTTPStatus.REQUEST_ENTITY_TOO_LARGE)
                    except (ValueError, TypeError, KeyError, UnicodeError) as exc:
                        self.close_connection = True
                        self._send_json({"error": str(exc)}, HTTPStatus.BAD_REQUEST)
                return
            if not self._local():
                self._drain_request_body()
                self._send_json({"error": "Host-only endpoint; use the paired lab"}, HTTPStatus.FORBIDDEN)
                return
            try:
                if path.startswith("/api/photos/"):
                    length = int(self.headers.get("Content-Length", "0"))
                    if self.headers.get("Transfer-Encoding") or not 0 < length <= 5*1024*1024:
                        self._drain_request_body()
                        raise RequestBodyTooLarge("Invalid photograph size")
                    if self.headers.get_content_type() != "image/png":
                        self._drain_request_body()
                        raise ValueError("Expected image/png")
                    ctrl.save_photo(path.removeprefix("/api/photos/"), self.rfile.read(length))
                    self._send_json({"saved": True})
                    return
                body = self._read_json()
                if path == "/api/lab/pair":
                    paired = lab.pair()
                    ctrl.logger.log_action("host", "lab:pair", {}, ok=True, detail="temporary pairing key issued")
                    self._send_json(paired)
                elif path == "/api/lab/disable":
                    with lab.lock:
                        lab.disable()
                        ctrl.handle_attack({"action": "stop"})
                    ctrl.logger.log_action("host", "lab:disable", {}, ok=True, detail="paired lab disabled")
                    self._send_json({"ok": True, **lab.status()})
                elif path == "/api/control":
                    self._send_json(ctrl.handle_control(body))
                elif path == "/api/attack":
                    self._send_json(ctrl.handle_attack(body))
                elif path == "/api/evaluate":
                    self._send_json(ctrl.handle_evaluate(body))
                elif path == "/api/phone":
                    self._send_json(ctrl.handle_phone(body))
                else:
                    self._send_json({"error": "Unknown endpoint"}, HTTPStatus.NOT_FOUND)
            except RequestBodyTooLarge as exc:
                self.close_connection = True
                self._send_json({"error": str(exc)}, HTTPStatus.REQUEST_ENTITY_TOO_LARGE)
            except (ValueError, TypeError, KeyError, UnicodeError, OverflowError) as exc:
                self.close_connection = True
                self._send_json({"error": str(exc)}, HTTPStatus.BAD_REQUEST)

    return Handler


class AerisHTTPServer(ThreadingHTTPServer):
    """ThreadingHTTPServer carrying paired-lab access state."""

    lab_access: LabAccess


def create_server(
    host: str = "127.0.0.1",
    port: int = 8765,
    results_dir: Path | None = None,
    start_live_pilot: bool = False,
    lan_enabled: bool = False,
    default_world: str = "ny_i95",
    clear_photos_on_start: bool = False,
    phone_bridge: Any = None,
) -> Tuple[AerisHTTPServer, SimulationControllerState]:
    ctrl = SimulationControllerState(
        results_dir=results_dir,
        start_live_pilot=start_live_pilot,
        default_world=default_world,
        clear_photos_on_start=clear_photos_on_start,
        phone_bridge=phone_bridge,
    )
    lab = LabAccess(enabled=lan_enabled)
    try:
        server = AerisHTTPServer((host, port), _make_handler(ctrl, lab))
    except Exception:
        ctrl.shutdown()
        raise
    server.daemon_threads = True
    lab.port = server.server_port
    if host not in ("", "0.0.0.0", "::"):
        lab.hosts.add(host)
    server.lab_access = lab
    return server, ctrl


def run_server(host: str = "127.0.0.1", port: int = 8765) -> None:
    server, ctrl = create_server(
        host=host,
        port=port,
        start_live_pilot=True,
        clear_photos_on_start=True,
    )
    print(f"CCY4301 Anti-Drone 3D Game & Console running at http://{host}:{port} [SIMULATION ONLY]")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        ctrl.shutdown()
        server.server_close()
