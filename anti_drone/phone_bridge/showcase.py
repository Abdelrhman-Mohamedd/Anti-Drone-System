"""Stage showcase state machine driving phone guidance arrows, instructions, and math captions.

Driven purely by simulation & defense state (never alters physics or attack logic).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

from ..models import Vec3
from .protocol import (
    ACT_NONE,
    ACT_REPLAY,
    ACT_UNAUTH_OFF,
    ACT_UNAUTH_ON,
    BANNER_ARMED,
    BANNER_ATTACK_ACTIVE,
    BANNER_AUTH_ON,
    BANNER_HIJACKED,
    BANNER_REJECTED,
    BANNER_SAFETY_BREACH,
    DEF_ABORTED,
    DEF_ACTIVE,
    DEF_AUTHORIZED,
    DEF_CONFIRMED,
    DEF_FINISHED,
    DEF_IDLE,
    DEF_THREAT_ID,
    INSTR_BANK_LEFT_RECORD,
    INSTR_CONNECT_AND_ARM,
    INSTR_EFFECT_CONFIRMED,
    INSTR_FLY_TO_FACILITY,
    INSTR_LEVEL_AND_APPROACH,
    INSTR_OUTCOME_COMPLETED_SAFE,
    INSTR_OUTCOME_PREVENTED_SAFE,
    INSTR_OUTCOME_SAFETY_BREACH,
    INSTR_REPLAY_HOLD_FORWARD,
    INSTR_STREAM_FAILSAFE,
    INSTR_THREAT_DETECTED,
    INSTR_UNAUTH_OVERRIDDEN,
    INSTR_UNAUTH_REJECTED_CONTINUE,
    INSTRUCTION_TEXT,
    OUTCOME_COMPLETED,
    OUTCOME_DELAYED,
    OUTCOME_DIVERTED,
    OUTCOME_IN_PROGRESS,
    OUTCOME_INTERRUPTED,
    SAFETY_BREACH,
    SAFETY_SAFE,
)


def _wrap_deg(angle_deg: float) -> float:
    return (angle_deg + 180.0) % 360.0 - 180.0


def act_to_code(act: str) -> int:
    return {
        "replay": ACT_REPLAY,
        "unauth_off": ACT_UNAUTH_OFF,
        "unauth_on": ACT_UNAUTH_ON,
    }.get(act, ACT_NONE)


def outcome_to_code(outcome: Optional[str]) -> int:
    return {
        "completed": OUTCOME_COMPLETED,
        "interrupted": OUTCOME_INTERRUPTED,
        "diverted": OUTCOME_DIVERTED,
        "delayed": OUTCOME_DELAYED,
    }.get(outcome or "", OUTCOME_IN_PROGRESS)


@dataclass(frozen=True)
class ShowcaseState:
    """Human-readable and wire-compact guidance snapshot for phone + viewer."""

    stage: str
    act: str
    act_code: int
    instruction_code: int
    instruction_text: str
    banner_title: str
    math_caption: str
    arrow_bearing_deg: float
    defense_state_code: int
    banner_flags: int
    outcome_code: int
    safety_code: int

    def to_dict(self) -> dict:
        return {
            "simulated": True,
            "stage": self.stage,
            "act": self.act,
            "act_code": self.act_code,
            "instruction_code": self.instruction_code,
            "instruction_text": self.instruction_text,
            "banner_title": self.banner_title,
            "math_caption": self.math_caption,
            "arrow_bearing_deg": round(self.arrow_bearing_deg, 2),
            "defense_state_code": self.defense_state_code,
            "banner_flags": self.banner_flags,
            "outcome_code": self.outcome_code,
            "safety_code": self.safety_code,
        }


class ShowcaseController:
    """Guides the presenter step-by-step through Act 1 (Replay) and Act 2 (Unauth OFF/ON)."""

    def __init__(
        self,
        *,
        act: str,
        target_pos: Vec3,
        record_start_s: float = 2.0,
        record_end_s: float = 10.0,
    ) -> None:
        self.act = act
        self.act_code = act_to_code(act)
        self.target_pos = target_pos
        self.record_start_s = record_start_s
        self.record_end_s = record_end_s

    @staticmethod
    def goal_arrow_bearing_deg(uav_pos: Vec3, goal_pos: Vec3, uav_heading_deg: float) -> float:
        """Return signed bearing (deg, +right / -left) from UAV heading to goal_pos.

        In ENU coordinates (0=East, +CCW), bearing clockwise-relative-to-nose is
        `-(enu_bearing_to_goal - uav_heading_deg)` wrapped to [-180, 180] so 0 = straight ahead,
        +90 = turn right, -90 = turn left.
        """
        dx = goal_pos.x - uav_pos.x
        dy = goal_pos.y - uav_pos.y
        if math.hypot(dx, dy) < 1e-3:
            return 0.0
        enu_goal_deg = math.degrees(math.atan2(dy, dx)) % 360.0
        # ENU angle increases counter-clockwise; UI screen arrow rotates clockwise (+) to the right
        ccw_err = _wrap_deg(enu_goal_deg - uav_heading_deg)
        return _wrap_deg(-ccw_err)

    def evaluate(
        self,
        *,
        time_s: float,
        uav_pos: Vec3,
        uav_heading_deg: float,
        armed: bool,
        stream_stale: bool,
        threat_detected: bool,
        gate_state: str,
        attack_active: bool,
        effect_confirmed: bool,
        finished: bool,
        outcome: Optional[str],
        safety_breach: bool,
        delta_s: float,
        accepted_vel_xyz: Tuple[float, float, float],
        equiv_tilt_pr_deg: Tuple[float, float],
        unauth_rejected: bool,
        unauth_accepted: bool,
        recorded_bank_s: float = 0.0,
        bank_target_s: float = 3.5,
    ) -> ShowcaseState:
        del time_s
        arrow_deg = self.goal_arrow_bearing_deg(uav_pos, self.target_pos, uav_heading_deg)
        dist_m = math.hypot(self.target_pos.x - uav_pos.x, self.target_pos.y - uav_pos.y)
        out_code = outcome_to_code(outcome)
        safe_code = SAFETY_BREACH if safety_breach else SAFETY_SAFE

        # Defense state code
        if finished:
            def_code = DEF_FINISHED
        elif gate_state == "ABORTED":
            def_code = DEF_ABORTED
        elif effect_confirmed:
            def_code = DEF_CONFIRMED
        elif attack_active or gate_state == "ACTIVE":
            def_code = DEF_ACTIVE
        elif gate_state == "AUTHORIZED":
            def_code = DEF_AUTHORIZED
        elif threat_detected:
            def_code = DEF_THREAT_ID
        else:
            def_code = DEF_IDLE

        # Banner flags bitmask
        flags = 0
        if attack_active:
            flags |= BANNER_ATTACK_ACTIVE
        if self.act == "unauth_on":
            flags |= BANNER_AUTH_ON
        if unauth_accepted:
            flags |= BANNER_HIJACKED
        if unauth_rejected:
            flags |= BANNER_REJECTED
        if safety_breach:
            flags |= BANNER_SAFETY_BREACH
        if armed:
            flags |= BANNER_ARMED

        vx, vy, vz = accepted_vel_xyz
        tp, tr = equiv_tilt_pr_deg

        # Action-driven stage selection (no blind timers!)
        if finished:
            stage = "OUTCOME"
            if safety_breach:
                instr = INSTR_OUTCOME_SAFETY_BREACH
                banner = "SAFETY BREACH [SIMULATED]"
            elif outcome == "completed":
                instr = INSTR_OUTCOME_COMPLETED_SAFE
                banner = "MISSION COMPLETED — SAFE [SIMULATED]"
            else:
                instr = INSTR_OUTCOME_PREVENTED_SAFE
                banner = f"MISSION PREVENTED ({(outcome or 'disrupted').upper()}) — SAFE [SIMULATED]"
            caption = f"Outcome={outcome or 'unknown'} | Safety={'BREACH' if safety_breach else 'SAFE'} [SIMULATED]"
        elif stream_stale:
            stage = "FAILSAFE"
            instr = INSTR_STREAM_FAILSAFE
            banner = "PHONE STREAM STALE — FAILSAFE"
            caption = "No fresh phone samples; virtual UAV entered onboard contingency failsafe."
        elif not armed:
            stage = "ARM"
            instr = INSTR_CONNECT_AND_ARM
            banner = "STANDBY [SIMULATED]"
            caption = f"Press ARM to calibrate neutral pose (target {dist_m:.0f} m ahead)."
        elif attack_active:
            if self.act == "replay":
                stage = "REPLAY_CONFIRMED" if effect_confirmed else "REPLAY_ACTIVE"
                instr = INSTR_REPLAY_HOLD_FORWARD
                banner = "SIMULATED REPLAY ATTACK"
                caption = f"perceived(t) = raw(t - delta), delta = {delta_s:.2f} s"
            elif self.act == "unauth_on":
                stage = "UNAUTH_REJECTED"
                instr = INSTR_UNAUTH_REJECTED_CONTINUE
                banner = "SIMULATED UNAUTH CMD — REJECTED (auth=ON)"
                caption = (
                    f"forged command rejected: v = ({vx:+.1f}, {vy:+.1f}, {vz:+.1f}) m/s, "
                    f"equivalent tilt ({tp:+.1f}, {tr:+.1f}) deg, auth = ON"
                )
            else:
                stage = "UNAUTH_HIJACKED" if effect_confirmed else "UNAUTH_ACTIVE"
                instr = INSTR_UNAUTH_OVERRIDDEN
                banner = "SIMULATED UNAUTHORIZED COMMAND (auth=OFF)"
                caption = (
                    f"forged setpoint accepted: v = ({vx:+.1f}, {vy:+.1f}, {vz:+.1f}) m/s, "
                    f"equivalent tilt ({tp:+.1f}, {tr:+.1f}) deg, auth = OFF"
                )
        elif effect_confirmed:
            stage = "EFFECT_CONFIRMED"
            instr = INSTR_EFFECT_CONFIRMED
            banner = "EFFECT CONFIRMED [SIMULATED]"
            caption = f"Site monitor verified inconsistency (dist {dist_m:.0f} m)."
        elif threat_detected:
            stage = "THREAT_ID"
            instr = INSTR_THREAT_DETECTED
            banner = "THREAT_ID — DEFENSE ENGAGING [SIMULATED]"
            caption = f"Inside 210 m zone (dist {dist_m:.0f} m) — defense checking gate."
        elif self.act == "replay" and recorded_bank_s < bank_target_s:
            stage = "RECORD_MANEUVER"
            instr = INSTR_BANK_LEFT_RECORD
            banner = "BANK LEFT TO RECORD [SIMULATED]"
            caption = f"Bank LEFT: {recorded_bank_s:.1f} / {bank_target_s:.1f} s recorded (dist {dist_m:.0f} m)"
        elif self.act == "replay":
            stage = "APPROACH_AFTER_RECORD"
            instr = INSTR_LEVEL_AND_APPROACH
            banner = "LEFT BANK RECORDED — FLY TO FACILITY"
            caption = f"Tilt FORWARD toward arrow ({dist_m:.0f} m to target; zone at 210 m)"
        else:
            stage = "APPROACH"
            instr = INSTR_FLY_TO_FACILITY
            banner = "APPROACHING FACILITY [SIMULATED]"
            caption = f"Tilt FORWARD toward arrow ({dist_m:.0f} m to target; zone at 210 m)"

        return ShowcaseState(
            stage=stage,
            act=self.act,
            act_code=self.act_code,
            instruction_code=instr,
            instruction_text=INSTRUCTION_TEXT[instr],
            banner_title=banner,
            math_caption=caption,
            arrow_bearing_deg=arrow_deg,
            defense_state_code=def_code,
            banner_flags=flags,
            outcome_code=out_code,
            safety_code=safe_code,
        )
