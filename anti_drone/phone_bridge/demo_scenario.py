"""Stage-sized phone-demo scenario derived from NY I-95 without modifying core defaults.

IMPORTANT:
- This scenario is strictly for the live hardware-in-the-loop phone showcase.
- It does NOT edit `SiteGeometry` defaults, `experiments.py`, or any committed
  quantitative benchmark results (`results/summary.json`, `results/trials.csv`).
- All physics, safety limits, monitoring thresholds, and refinery zones remain identical.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..config import AttackConfig, ScenarioConfig, apply_world_profile

VALID_ACTS = ("replay", "unauth_off", "unauth_on")

# Stage-friendly SW approach to the refinery target (-245, -625, 92.0):
# ~254 m horizontal distance, 33 m clearance at start, >= 9.1 m clearance along entire corridor.
DEMO_START_XYZ = (-450.0, -775.0, 92.5)
DEMO_TARGET_XYZ = (-245.0, -625.0, 92.0)
DEMO_SAFE_DIVERT_XYZ = (-520.0, -520.0, 98.0)
DEMO_THREAT_RADIUS_M = 210.0

# Initial heading (ENU deg, 0=East, 90=North) pointing directly from start to target.
DEMO_INITIAL_YAW_DEG = (
    math.degrees(
        math.atan2(
            DEMO_TARGET_XYZ[1] - DEMO_START_XYZ[1],
            DEMO_TARGET_XYZ[0] - DEMO_START_XYZ[0],
        )
    )
    % 360.0
)


@dataclass(frozen=True)
class PhoneDemoSpec:
    """Bundled configuration for one stage showcase act."""

    act: str
    config: ScenarioConfig
    initial_yaw_deg: float = DEMO_INITIAL_YAW_DEG
    replay_record_start_s: float = 2.5
    replay_record_end_s: float = 9.5
    replay_bank_target_s: float = 3.5
    max_duration_s: float = 75.0


def build_phone_demo_spec(
    act: str,
    *,
    seed: int = 1000,
    dt: float = 0.04,
    live_session: bool = False,
) -> PhoneDemoSpec:
    """Build a stage-sized ScenarioConfig for `replay`, `unauth_off`, or `unauth_on`.

    In live BLE/WS sessions (`live_session=True`), the flight deadline is extended to
    300 s post-ARM and attacks are triggered purely by actual flight proximity / user actions
    rather than a short wall-clock timer.
    """
    if act not in VALID_ACTS:
        raise ValueError(f"Unknown act {act!r}; choose from {VALID_ACTS}")

    deadline_s = 300.0 if live_session else 75.0

    if act == "replay":
        attack = AttackConfig(
            attack_type="replay",
            start_time_s=9999.0,  # Armed dynamically by PhoneLiveRunner on THREAT_ID + recorded maneuver
            duration_s=60.0 if live_session else 50.0,
            replay_window_s=7.0,
            replay_channel="phone_sensors",
            auto_safety_abort=True,
        )
    elif act == "unauth_off":
        attack = AttackConfig(
            attack_type="unauthorized_cmd",
            start_time_s=9999.0,  # Armed dynamically by PhoneLiveRunner on THREAT_ID
            duration_s=60.0 if live_session else 45.0,
            unauth_command="DIVERT",
            unauth_divert_target=DEMO_SAFE_DIVERT_XYZ,
            target_requires_auth=False,
            auto_safety_abort=True,
        )
    else:  # unauth_on
        attack = AttackConfig(
            attack_type="unauthorized_cmd",
            start_time_s=9999.0,  # Armed dynamically by PhoneLiveRunner on THREAT_ID
            duration_s=60.0 if live_session else 45.0,
            unauth_command="DIVERT",
            unauth_divert_target=DEMO_SAFE_DIVERT_XYZ,
            target_requires_auth=True,
            auto_safety_abort=True,
        )

    cfg = ScenarioConfig(dt=dt, seed=int(seed), authorized_uav=False, attack=attack)
    apply_world_profile(cfg, "ny_i95")
    cfg.site.default_start = DEMO_START_XYZ
    cfg.site.default_waypoints = [
        (-390.0, -730.0, 92.5),
        (-320.0, -680.0, 92.5),
        DEMO_TARGET_XYZ,
    ]
    cfg.site.threat_detection_radius = DEMO_THREAT_RADIUS_M
    cfg.safety.mission_deadline_s = deadline_s
    return PhoneDemoSpec(
        act=act,
        config=cfg,
        initial_yaw_deg=DEMO_INITIAL_YAW_DEG,
        replay_record_start_s=2.5,
        replay_record_end_s=9.5,
        replay_bank_target_s=3.5,
        max_duration_s=deadline_s,
    )
