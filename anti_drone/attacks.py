"""Closed-loop cyberattack-effect simulator (software data-path transforms only)."""

from __future__ import annotations

import random
from collections import deque
from typing import Deque, List, Optional, Tuple

from .config import AttackConfig, ScenarioConfig
from .models import CommandPacket, Vec3, clamp


class CyberattackEffectSimulator:
    """Injects abstract synthetic changes to data integrity, availability, or freshness.

    Operates inside the closed guidance/control loop between simulator state/C2
    and the UAV's navigation estimator / guidance controller. No real RF, GNSS,
    or external network interfaces exist.
    """

    def __init__(self, config: ScenarioConfig) -> None:
        self.cfg = config
        self.atk: AttackConfig = config.attack
        self.armed: bool = False
        self.active: bool = False
        self.manually_stopped: bool = False
        self.actual_start_s: Optional[float] = None
        self.actual_stop_s: Optional[float] = None
        self._cmd_history: Deque[CommandPacket] = deque(maxlen=4000)
        self._replay_clip: List[CommandPacket] = []
        self._replay_idx: int = 0
        self._delayed_queue: Deque[Tuple[float, CommandPacket]] = deque()
        self._dos_jam_burst: bool = False
        self._unauth_sent: bool = False
        self._last_unauth_s: float = -1e9
        self._last_spoof_bias: Vec3 = Vec3()

    def reset(self, config: Optional[ScenarioConfig] = None) -> None:
        if config is not None:
            self.cfg = config
            self.atk = config.attack
        self.armed = False
        self.active = False
        self.manually_stopped = False
        self.actual_start_s = None
        self.actual_stop_s = None
        self._cmd_history.clear()
        self._replay_clip.clear()
        self._replay_idx = 0
        self._delayed_queue.clear()
        self._dos_jam_burst = False
        self._unauth_sent = False
        self._last_unauth_s = -1e9
        self._last_spoof_bias = Vec3()

    def arm(self) -> None:
        self.armed = True
        self.manually_stopped = False

    def launch(self, time_s: float) -> None:
        if not self.armed:
            self.armed = True
        self.manually_stopped = False
        self.active = True
        self.actual_start_s = time_s
        self.actual_stop_s = None
        self._unauth_sent = False
        self._last_unauth_s = -1e9
        self._delayed_queue.clear()
        self._dos_jam_burst = False
        if self.atk.attack_type == "replay":
            self._replay_clip.clear()
            if self._cmd_history:
                win_s = max(1.0, self.atk.replay_window_s)
                cutoff = time_s - win_s
                # Exclude the current-step packet if already appended, capture genuine prior flight
                clip = [p for p in self._cmd_history if cutoff <= p.timestamp_s < time_s]
                if not clip:
                    clip = [self._cmd_history[0]]

                # In interactive PILOT mode, if the player paused hovering while clicking Tab 2
                # Arm/Apply so the recent window is all zero-velocity hover, rewind to the most
                # recent genuine recorded motion clip from this flight so Replay visibly replays motion.
                def _is_pilot_motion(pkt: CommandPacket) -> bool:
                    return pkt.command_type == "PILOT_VEL" and (
                        abs(pkt.vel_cmd.x) > 0.08
                        or abs(pkt.vel_cmd.y) > 0.08
                        or abs(pkt.vel_cmd.z) > 0.08
                        or abs(pkt.yaw_rate_dps) > 0.5
                    )

                if all(p.command_type == "PILOT_VEL" for p in clip) and not any(_is_pilot_motion(p) for p in clip):
                    prior_motion = [p for p in self._cmd_history if p.timestamp_s < time_s and _is_pilot_motion(p)]
                    if prior_motion:
                        end_t = prior_motion[-1].timestamp_s
                        start_t = end_t - win_s
                        motion_clip = [
                            p for p in self._cmd_history
                            if start_t <= p.timestamp_s <= end_t and p.command_type == "PILOT_VEL"
                        ]
                        if motion_clip:
                            clip = motion_clip

                self._replay_clip = clip
            self._replay_idx = 0

    def stop(self, time_s: float) -> None:
        self.active = False
        self.manually_stopped = True
        self.actual_stop_s = time_s

    def is_effect_window(self, time_s: float) -> bool:
        """Return True if an attack effect is currently injecting synthetic transforms."""
        if self.atk.attack_type in ("none", "benign_noisy"):
            return False
        if self.manually_stopped:
            return False
        if self.active:
            if self.actual_start_s is not None and time_s <= self.actual_start_s + self.atk.duration_s:
                return True
            self.active = False
            self.actual_stop_s = time_s
            return False
        return False

    def current_spoof_bias(self, time_s: float) -> Vec3:
        if not self.is_effect_window(time_s) or self.atk.attack_type != "gnss_spoofing":
            self._last_spoof_bias = Vec3()
            return self._last_spoof_bias
        start = self.actual_start_s if self.actual_start_s is not None else self.atk.start_time_s
        elapsed = max(0.0, time_s - start)
        if self.atk.spoof_mode == "step":
            frac = 1.0
        else:
            frac = clamp(elapsed / max(0.5, self.atk.spoof_ramp_s), 0.0, 1.0)
        bx, by, bz = self.atk.spoof_bias_xyz
        self._last_spoof_bias = Vec3(bx * frac, by * frac, bz * frac)
        return self._last_spoof_bias

    def transform_gnss(self, p_true: Vec3, time_s: float, rng: random.Random) -> Vec3:
        """Apply nominal/benign sensor noise and optional synthetic GNSS spoofing bias."""
        if self.atk.attack_type == "benign_noisy":
            sigma = self.cfg.benign_gnss_noise_std
        else:
            sigma = self.cfg.gnss_noise_std
        noise = Vec3(
            rng.gauss(0.0, sigma),
            rng.gauss(0.0, sigma),
            rng.gauss(0.0, sigma * 0.5),
        )
        bias = self.current_spoof_bias(time_s)
        # Optional benign transient multipath reflection burst (non-attack industrial interference)
        if (
            self.atk.attack_type == "benign_noisy"
            and self.cfg.benign_multipath_bias_m > 0.0
            and self.cfg.benign_burst_duration_s > 0.0
            and self.cfg.benign_burst_start_s <= time_s <= self.cfg.benign_burst_start_s + self.cfg.benign_burst_duration_s
        ):
            m = self.cfg.benign_multipath_bias_m
            bias = Vec3(bias.x + m * 0.74, bias.y + m * 0.67, bias.z)
        return Vec3(
            p_true.x + noise.x + bias.x,
            p_true.y + noise.y + bias.y,
            max(0.0, p_true.z + noise.z + bias.z),
        )

    def transform_c2_command(
        self,
        packet: CommandPacket,
        time_s: float,
        rng: random.Random,
        safe_divert: bool = False,
        current_pos: Optional[Vec3] = None,
    ) -> Tuple[Optional[CommandPacket], bool]:
        """Filter, delay, drop, or replay a simulated C2 command packet.

        Returns (delivered_packet_or_None, was_dropped_or_corrupted).
        """
        # Record clean packet history before potential replay
        self._cmd_history.append(packet)

        in_window = self.is_effect_window(time_s)

        # Benign natural jitter / occasional drop + optional brief RF fade burst
        if self.atk.attack_type == "benign_noisy":
            drop_p = self.cfg.benign_packet_drop
            if (
                self.cfg.benign_rf_fade_drop > 0.0
                and self.cfg.benign_burst_duration_s > 0.0
                and self.cfg.benign_burst_start_s <= time_s <= self.cfg.benign_burst_start_s + self.cfg.benign_burst_duration_s
            ):
                drop_p = max(drop_p, self.cfg.benign_rf_fade_drop)
            if rng.random() < drop_p:
                return None, True
            return packet, False

        if not in_window:
            return packet, False

        if self.atk.attack_type == "comms_dos":
            if self.atk.dos_blackout or self.atk.dos_drop_rate >= 1.0:
                return None, True

            # Realistic correlated interference channel (2-state Gilbert-Elliott burst model):
            # stationary drop probability equals dos_drop_rate while heavy jamming (>=65%) produces
            # authentic 0.9-2.2 s signal fades instead of invisible 40 ms IID micro-blips.
            p_drop = clamp(self.atk.dos_drop_rate, 0.0, 1.0)
            dropped_in = False
            if p_drop > 0.0:
                dt = max(0.01, self.cfg.dt)
                if p_drop >= 0.65:
                    mean_burst_s = 0.9 + (p_drop - 0.65) * 4.5  # ~1.35 s at 75%, ~2.0 s at 90%
                else:
                    mean_burst_s = 0.25
                p_b2g = clamp(dt / mean_burst_s, 0.01, 0.95)
                p_g2b = clamp(p_b2g * (p_drop / max(0.02, 1.0 - p_drop)), 0.0, 0.98)
                if self._dos_jam_burst:
                    if rng.random() < p_b2g:
                        self._dos_jam_burst = False
                else:
                    if rng.random() < p_g2b:
                        self._dos_jam_burst = True
                dropped_in = self._dos_jam_burst

            if not dropped_in:
                deliver_at = time_s + max(0.0, self.atk.dos_latency_s)
                self._delayed_queue.append((deliver_at, packet))

            # Always drain already-in-flight packets whose propagation delay has elapsed
            ready: Optional[CommandPacket] = None
            while self._delayed_queue and self._delayed_queue[0][0] <= time_s + 1e-9:
                _, ready = self._delayed_queue.popleft()
            return ready, (dropped_in or ready is None)

        if self.atk.attack_type == "replay":
            if self.atk.replay_channel == "phone_sensors":
                # Replay runs upstream on the in-memory phone_sensors channel;
                # pass the resulting C2 packet through without double-replaying.
                return packet, False
            # Replay captured old C2 packets recorded prior to attack launch.
            # Packets ARE delivered (not dropped — loss_rate stays 0%); freshness/sequence anomaly flags STALE_MESSAGE.
            if not self._replay_clip:
                return self._cmd_history[0], False
            replayed = self._replay_clip[self._replay_idx % len(self._replay_clip)]
            self._replay_idx += 1
            return replayed, False

        if self.atk.attack_type == "unauthorized_cmd":
            # Inject a forged unauthenticated C2 frame on launch and re-transmit at 1 Hz during the window.
            # Frame IS delivered on C2 (not dropped -> packet_dropped=False); target auth decides accept vs reject.
            if (not self._unauth_sent) or (time_s - self._last_unauth_s >= 1.0):
                self._unauth_sent = True
                self._last_unauth_s = time_s
                start_pos = self.cfg.site.default_start
                if self.atk.unauth_command == "RTH":
                    tgt = Vec3(start_pos[0], start_pos[1], start_pos[2])
                elif self.atk.unauth_command == "DIVERT":
                    if self.atk.unauth_divert_target is not None:
                        tgt = Vec3(*self.atk.unauth_divert_target)
                    elif self.cfg.site.world_id == "ny_i95":
                        ref_pos = current_pos if current_pos is not None else Vec3(*start_pos)
                        if ref_pos.y < -350.0:
                            tgt = Vec3(-520.0, -520.0, max(96.0, ref_pos.z))
                        else:
                            tgt = Vec3(-110.0, 45.0, max(26.0, ref_pos.z))
                    else:
                        tgt = Vec3(-110.0, 95.0, 25.0)
                else:
                    tgt = packet.target_pos
                forged = CommandPacket(
                    seq=packet.seq + 9000,
                    timestamp_s=time_s,
                    command_type=self.atk.unauth_command,
                    target_pos=tgt,
                    authenticated=False,
                )
                return forged, False
            # Hold the unauthorized state during window if unauth command accepted
            return packet, False

        return packet, False

    def get_recorded_history(self) -> List[CommandPacket]:
        return list(self._cmd_history)
