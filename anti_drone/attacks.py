"""Closed-loop cyberattack-effect simulator (software RF/data-path transforms only)."""

from __future__ import annotations

import random
from collections import deque
from typing import TYPE_CHECKING, Deque, List, Optional, Tuple

from .config import AttackConfig, ScenarioConfig
from .models import CommandPacket, Vec3, clamp

if TYPE_CHECKING:
    from .rf_channel import RfLinkState


class CyberattackEffectSimulator:
    """Injects abstract synthetic changes to GNSS RF and C2 RF channels.

    Operates strictly on the RF channels arriving at the UAV's GNSS receiver
    or C2 radio receiver — never inside the UAV's EKF or flight controller.
    No real RF, GNSS, or external network interfaces exist.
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
        self._gnss_history: Deque[Tuple[float, Vec3, Vec3]] = deque(maxlen=600)
        self._gnss_meacon_clip: List[Tuple[float, Vec3, Vec3]] = []
        self._gnss_meacon_idx: int = 0
        self.last_gnss_meacon_age_s: float = 0.0
        self.last_rf_capture_won: bool = True
        self._delayed_queue: Deque[Tuple[float, CommandPacket]] = deque()
        self._dos_jam_burst: bool = False
        self._unauth_sent: bool = False
        self._last_unauth_s: float = -1e9
        self._last_spoof_bias: Vec3 = Vec3()
        self._last_spoof_vel: Vec3 = Vec3()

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
        self._gnss_history.clear()
        self._gnss_meacon_clip.clear()
        self._gnss_meacon_idx = 0
        self.last_gnss_meacon_age_s = 0.0
        self.last_rf_capture_won = True
        self._delayed_queue.clear()
        self._dos_jam_burst = False
        self._unauth_sent = False
        self._last_unauth_s = -1e9
        self._last_spoof_bias = Vec3()
        self._last_spoof_vel = Vec3()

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
        self.last_gnss_meacon_age_s = 0.0
        self.last_rf_capture_won = True
        self._delayed_queue.clear()
        self._dos_jam_burst = False
        if self.atk.attack_type == "replay":
            win_s = max(1.0, self.atk.replay_window_s)
            cutoff = time_s - win_s
            # Honest C2 replay: strictly capture packets recorded within [time_s - replay_window_s, time_s).
            self._replay_clip.clear()
            if self._cmd_history:
                clip = [p for p in self._cmd_history if cutoff <= p.timestamp_s < time_s]
                if not clip:
                    clip = [self._cmd_history[-1]]
                self._replay_clip = clip
            self._replay_idx = 0

            # Honest GNSS meaconing: capture authentic 5 Hz GNSS RF fixes from the same window.
            self._gnss_meacon_clip.clear()
            if self._gnss_history:
                g_clip = [item for item in self._gnss_history if cutoff <= item[0] < time_s]
                if not g_clip:
                    g_clip = [self._gnss_history[0]]
                self._gnss_meacon_clip = g_clip
            self._gnss_meacon_idx = 0

    def stop(self, time_s: float) -> None:
        self.active = False
        self.manually_stopped = True
        self.actual_stop_s = time_s
        self.last_gnss_meacon_age_s = 0.0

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
            self.last_gnss_meacon_age_s = 0.0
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
            # Smoothstep capture-and-drag profile s(u) = 3u^2 - 2u^3: starts at
            # zero position offset AND zero Doppler velocity offset for smooth
            # receiver code/carrier capture.
            u = clamp(elapsed / max(0.5, self.atk.spoof_ramp_s), 0.0, 1.0)
            frac = u * u * (3.0 - 2.0 * u)
        bx, by, bz = self.atk.spoof_bias_xyz
        self._last_spoof_bias = Vec3(bx * frac, by * frac, bz * frac)
        return self._last_spoof_bias

    def current_spoof_velocity(self, time_s: float) -> Vec3:
        """Counterfeit GNSS Doppler velocity bias db/dt (m/s) arriving at the antenna."""
        if not self.is_effect_window(time_s) or self.atk.attack_type != "gnss_spoofing":
            self._last_spoof_vel = Vec3()
            return self._last_spoof_vel
        if self.atk.spoof_mode == "step":
            self._last_spoof_vel = Vec3()
            return self._last_spoof_vel
        start = self.actual_start_s if self.actual_start_s is not None else self.atk.start_time_s
        ramp_s = max(0.5, self.atk.spoof_ramp_s)
        elapsed = max(0.0, time_s - start)
        if elapsed >= ramp_s:
            self._last_spoof_vel = Vec3()
            return self._last_spoof_vel
        u = clamp(elapsed / ramp_s, 0.0, 1.0)
        dfrac_dt = (6.0 * u * (1.0 - u)) / ramp_s
        bx, by, bz = self.atk.spoof_bias_xyz
        self._last_spoof_vel = Vec3(bx * dfrac_dt, by * dfrac_dt, bz * dfrac_dt)
        return self._last_spoof_vel

    def sample_gnss_rf(
        self,
        p_true: Vec3,
        v_true: Vec3,
        time_s: float,
        rng: random.Random,
        sky_occlusion: float = 0.0,
        rf_state: Optional["RfLinkState"] = None,
    ) -> Tuple[Vec3, Vec3, bool, float, float, int, float, float]:
        """Model the GNSS RF signal arriving at the UAV antenna.

        Supports authentic satellite geometry (with urban-canyon occlusion),
        synthetic GNSS spoofing (position + Doppler velocity), and GNSS RF
        meaconing (recording and rebroadcasting delayed authentic GNSS fixes).
        """
        occ = clamp(sky_occlusion, 0.0, 1.0)
        in_window = self.is_effect_window(time_s)
        # Authentic GNSS arrives at ~-130 dBm, so a ground emitter down to -110 dBm still captures the receiver
        gnss_rf_reachable = rf_state is None or rf_state.def_rssi_dbm > -110.0
        spoof_active = in_window and self.atk.attack_type == "gnss_spoofing" and gnss_rf_reachable
        meacon_active = (
            in_window
            and self.atk.attack_type == "replay"
            and self.atk.replay_mode == "gnss_meaconing"
            and gnss_rf_reachable
            and bool(self._gnss_meacon_clip)
        )

        base_sigma = (
            self.cfg.benign_gnss_noise_std
            if self.atk.attack_type == "benign_noisy"
            else self.cfg.gnss_noise_std
        )

        # Compute authentic (unspoofed) satellite fix first so meaconer records true past RF
        auth_hdop = 0.9 + 3.8 * (occ ** 1.4)
        auth_vdop = 1.45 + 4.8 * (occ ** 1.4)
        auth_sats = max(3, int(round(12 - 8.5 * occ)))
        auth_mult = 1.0 + 2.8 * (occ ** 1.3)
        auth_p_std_xy = max(0.25, base_sigma * auth_mult)
        auth_p_std_z = max(0.45, base_sigma * 1.6 * auth_mult)
        auth_v_std_xy = max(0.06, 0.08 * auth_mult)
        auth_v_std_z = max(0.10, 0.12 * auth_mult)

        p_noise = Vec3(
            rng.gauss(0.0, auth_p_std_xy),
            rng.gauss(0.0, auth_p_std_xy),
            rng.gauss(0.0, auth_p_std_z),
        )
        v_noise = Vec3(
            rng.gauss(0.0, auth_v_std_xy),
            rng.gauss(0.0, auth_v_std_xy),
            rng.gauss(0.0, auth_v_std_z),
        )
        p_auth = Vec3(
            p_true.x + p_noise.x,
            p_true.y + p_noise.y,
            max(0.0, p_true.z + p_noise.z),
        )
        v_auth = Vec3(
            v_true.x + v_noise.x,
            v_true.y + v_noise.y,
            v_true.z + v_noise.z,
        )
        self._gnss_history.append((time_s, p_auth, v_auth))

        # GNSS Meaconing (RF signal record-and-rebroadcast into the GNSS receiver)
        if meacon_active and occ < 0.90:
            t_rec, p_rec, v_rec = self._gnss_meacon_clip[self._gnss_meacon_idx % len(self._gnss_meacon_clip)]
            self._gnss_meacon_idx += 1
            self.last_gnss_meacon_age_s = max(0.0, time_s - t_rec)
            hdop = 0.95 + 0.35 * occ
            vdop = 1.45 + 0.45 * occ
            satellites = max(8, int(round(11 - 3 * occ)))
            pos_std_xy = max(0.25, base_sigma * (1.0 + 0.4 * occ))
            vel_std_xy = max(0.06, 0.08 * (1.0 + 0.4 * occ))
            return p_rec, v_rec, True, hdop, vdop, satellites, pos_std_xy, vel_std_xy

        self.last_gnss_meacon_age_s = 0.0

        if spoof_active and occ < 0.90:
            hdop = 0.85 + 0.35 * occ
            vdop = 1.35 + 0.45 * occ
            satellites = max(8, int(round(12 - 3 * occ)))
            fix_valid = True
            multipath_mult = 1.0 + 0.4 * occ
            pos_std_xy = max(0.25, base_sigma * multipath_mult)
            vel_std_xy = max(0.06, 0.08 * multipath_mult)
        else:
            hdop = auth_hdop
            vdop = auth_vdop
            satellites = auth_sats
            if occ >= 0.78 and rng.random() < clamp((occ - 0.70) * 1.4, 0.0, 0.55):
                fix_valid = False
            else:
                fix_valid = satellites >= 4
            pos_std_xy = auth_p_std_xy
            vel_std_xy = auth_v_std_xy

        bias = self.current_spoof_bias(time_s) if (spoof_active and occ < 0.90) else Vec3()
        v_bias = self.current_spoof_velocity(time_s) if (spoof_active and occ < 0.90) else Vec3()

        # Optional benign transient multipath reflection burst (non-attack industrial interference)
        if (
            self.atk.attack_type == "benign_noisy"
            and self.cfg.benign_multipath_bias_m > 0.0
            and self.cfg.benign_burst_duration_s > 0.0
            and self.cfg.benign_burst_start_s <= time_s <= self.cfg.benign_burst_start_s + self.cfg.benign_burst_duration_s
        ):
            m = self.cfg.benign_multipath_bias_m
            bias = Vec3(bias.x + m * 0.74, bias.y + m * 0.67, bias.z)
            hdop = max(hdop, 2.2)

        p_meas = Vec3(
            p_auth.x + bias.x,
            p_auth.y + bias.y,
            max(0.0, p_auth.z + bias.z),
        )
        v_meas = Vec3(
            v_auth.x + v_bias.x,
            v_auth.y + v_bias.y,
            v_auth.z + v_bias.z,
        )
        return p_meas, v_meas, fix_valid, hdop, vdop, satellites, pos_std_xy, vel_std_xy

    def transform_gnss(self, p_true: Vec3, time_s: float, rng: random.Random) -> Vec3:
        """Backward-compatible helper returning only the noisy/spoofed GNSS position."""
        p_meas, _, _, _, _, _, _, _ = self.sample_gnss_rf(p_true, Vec3(), time_s, rng, sky_occlusion=0.0)
        return p_meas

    def _rf_capture_won(self, rf_state: Optional["RfLinkState"]) -> bool:
        """Check whether the defender's RF emitter captures the UAV's C2 receiver."""
        if rf_state is None or not self.cfg.rf_physics_enabled:
            return True
        if rf_state.def_rssi_dbm <= -92.0:
            return False
        return rf_state.rf_capture_margin_db >= -3.0 or rf_state.c2_snr_db < 6.0

    def transform_c2_command(
        self,
        packet: CommandPacket,
        time_s: float,
        rng: random.Random,
        safe_divert: bool = False,
        current_pos: Optional[Vec3] = None,
        rf_state: Optional["RfLinkState"] = None,
    ) -> Tuple[Optional[CommandPacket], bool]:
        """Filter, delay, drop, replay, or inject a simulated C2 command packet.

        Returns (delivered_packet_or_None, was_dropped_or_corrupted).
        """
        self._cmd_history.append(packet)

        # Natural RF thermal-noise link loss if legitimate GCS falls below receiver sensitivity
        if rf_state is not None and self.cfg.rf_physics_enabled and rf_state.c2_snr_db < 3.0:
            in_window = self.is_effect_window(time_s)
            if not (in_window and self.atk.attack_type == "unauthorized_cmd"):
                return None, True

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
            self.last_rf_capture_won = True
            return packet, False

        if self.atk.attack_type == "comms_dos":
            # Compute physical J/S-modulated effective drop probability
            if rf_state is not None and self.cfg.rf_physics_enabled:
                if self.atk.dos_blackout or self.atk.dos_drop_rate >= 1.0:
                    p_drop = 1.0 if rf_state.js_ratio_db >= 4.0 else rf_state.jam_efficiency
                else:
                    p_drop = clamp(
                        self.atk.dos_drop_rate * clamp(rf_state.jam_efficiency / 0.80, 0.0, 1.0),
                        0.0,
                        1.0,
                    )
            else:
                p_drop = 1.0 if self.atk.dos_blackout else clamp(self.atk.dos_drop_rate, 0.0, 1.0)

            if p_drop >= 0.999:
                return None, True

            # Realistic correlated interference channel (2-state Gilbert-Elliott burst model)
            dropped_in = False
            if p_drop > 0.0:
                dt = max(0.01, self.cfg.dt)
                if p_drop >= 0.65:
                    mean_burst_s = 0.9 + (p_drop - 0.65) * 4.5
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

            ready: Optional[CommandPacket] = None
            while self._delayed_queue and self._delayed_queue[0][0] <= time_s + 1e-9:
                _, ready = self._delayed_queue.popleft()
            return ready, (dropped_in or ready is None)

        if self.atk.attack_type == "replay":
            if self.atk.replay_channel == "phone_sensors":
                # Replay runs upstream on the in-memory phone_sensors channel;
                # pass the resulting C2 packet through without double-replaying.
                return packet, False
            # In GNSS meaconing mode, replay targets the GNSS receiver, leaving C2 untouched.
            if self.atk.replay_mode == "gnss_meaconing":
                return packet, False
            # C2 replay requires RF capture over the concurrent legitimate GCS signal.
            rf_won = self._rf_capture_won(rf_state)
            self.last_rf_capture_won = rf_won
            if not rf_won:
                return packet, False
            if not self._replay_clip:
                return self._cmd_history[0], False
            replayed = self._replay_clip[self._replay_idx % len(self._replay_clip)]
            self._replay_idx += 1
            return replayed, False

        if self.atk.attack_type == "unauthorized_cmd":
            rf_won = self._rf_capture_won(rf_state)
            self.last_rf_capture_won = rf_won
            if not rf_won:
                # Hostile GCS signal dominates at the UAV receiver; rogue injection fails RF capture
                return packet, False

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
            return packet, False

        return packet, False

    def get_recorded_history(self) -> List[CommandPacket]:
        return list(self._cmd_history)
