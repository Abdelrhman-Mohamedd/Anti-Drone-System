# Bonus Hardware-in-the-Loop Demo — Phone-as-UAV over Bluetooth LE (`[SIMULATED]`)

> **Scope & Status:** This bonus feature extends **AERIS (`Anti-Drone-System`, New York I-95)** with an optional hardware-in-the-loop (HIL) stage demo in which a Samsung Android phone streams real IMU/orientation samples to the laptop over Bluetooth Low Energy (BLE) — or USB WebSocket (`adb reverse`) backup, or a deterministic software emulator — to fly the **virtual UAV** in real time. All existing AERIS scenarios, 180-trial benchmarks (`results/summary.json`), and unit tests remain **unchanged**.

---

## 1. Hard Compliance Rules (Non-Negotiable)

1. **Plain data transport only:** Bluetooth LE (and USB WebSocket backup) is used **solely** as a plain data transport between **our own phone** and **our own laptop**. No attack, effect, test, or helper may jam, flood, deauthenticate, disconnect, delay, drop, or tamper with the BLE link or any other radio.
2. **In-memory transforms only:** All cyberattack effects are pure in-memory Python transforms inside the laptop process, applied to data *after* it is received (`phone -> laptop`) or *before* display frames are sent (`laptop -> phone`).
3. **Hardware untouched:** The phone's real hardware sensors are never modified. `RAW` is always the true hardware sensor value; `PERCEIVED` is the computed post-attack value actually consumed by the virtual UAV.
4. **No real GNSS:** GNSS coordinates displayed on the phone are generated strictly by the laptop simulator (`to_geographic(p_reported)`) and explicitly labeled **`[SIMULATED]`**.
5. **Allowlist only:** The laptop bridge connects **only** to an explicitly allowlisted BLE device name/address and requires a matching short shared session token in the initial `HELLO` frame. Arbitrary devices are ignored.
6. **No rooting or system tampering:** Never root the phone, modify Android system components, or interact with third-party apps or devices.
7. **Strict module separation (verified by AST tests):**
   - Core attack and defense modules (`anti_drone/attacks.py`, `anti_drone/decision.py`, `anti_drone/monitoring.py`, `anti_drone/safety.py`) must **never** import `anti_drone.phone_bridge` or `bleak`.
   - The transport package (`anti_drone/phone_bridge/transports/`) must **never** contain any attack, drop, delay, replay, or tamper logic.
8. **Honest labeling:** Every output, log record, and UI banner is labeled **`[SIMULATED]`**. No numbers are invented.

---

## 2. B0 Feasibility Check (Host Machine Audit)

Checked on host Linux (Arch/Omarchy):

| Component | Status | Notes / Action Needed Before B2/B3 |
|---|---|---|
| Python runtime | **Ready** (`Python 3.14.8`) | Core, emulator, and pure-stdlib RFC 6455 USB WebSocket backup require **zero** external packages. |
| Bluetooth adapter | **Present & unblocked** (`hci0`, `rfkill` soft/hard blocked = `no`) | Ensure BlueZ service is running (`bluetoothctl power on`) when testing on-device in B3. |
| `bleak` (Python BLE central) | **Not installed yet** | Needed only for `--transport ble` on host: install inside a project venv (`python3 -m venv .venv-phone && .venv-phone/bin/pip install bleak`). `BleTransport` imports `bleak` lazily so core/emulator/WS tests run cleanly without it. |
| Android toolchain (`java` JDK 17, `adb`, Android SDK cmdline-tools, `gradle`) | **Not installed yet** | Required for **B2** APK compilation & USB install. See Arch/Omarchy install steps below (do **not** run `sudo` without user confirmation). |
| Existing AERIS baseline tests | **Passing** (`92` Python unit tests + `9` JS minimap tests) | Zero regressions allowed. |

### Arch / Omarchy Toolchain Setup (for B2/B3 — Run Only with User Approval)
```bash
# 1. Install JDK 17 and Android platform-tools (adb) via pacman (requires sudo):
sudo pacman -S --needed jdk17-openjdk android-tools bluez bluez-utils

# 2. Ensure BlueZ adapter is powered on:
sudo systemctl enable --now bluetooth
bluetoothctl power on

# 3. Install bleak in an isolated venv for BLE transport:
python3 -m venv .venv-phone
.venv-phone/bin/pip install bleak

# 4. Install Android SDK command-line tools under ~/Android/Sdk (no sudo required):
# Download commandlinetools-linux-*.zip into ~/Android/Sdk/cmdline-tools/latest
# then run:
#   sdkmanager --licenses
#   sdkmanager "platforms;android-34" "build-tools;34.0.0"
```

---

## 3. Architecture & Minimal AERIS Integration

```text
Samsung Android App (BLE GATT server or USB WS client)
   |                                                ^
   |  Plain transport (BLE bleak / USB adb+WS /     |  DISPLAY_FRAME (~10 Hz, 101 B)
   |  Deterministic Emulator) — ZERO attack logic   |  (PERCEIVED sensors/cmd, [SIMULATED] GNSS,
   v                                                |   arrow bearing, instruction, attack banner)
Laptop Bridge (anti_drone/phone_bridge/)
   |-- allowlist.py (allowlisted name/MAC + shared session token)
   |-- protocol.py  (compact binary frames + CRC-16 + MTU chunking)
   |-- channel.py   (channel `phone_sensors` + pure in-memory PhoneSensorReplayHook [Act 1])
   |-- pilot.py     (ARM neutral pose, 5 deg deadzone, g*tan(theta) tilt->vel, stale failsafe)
   |-- showcase.py  (stage state machine: guidance arrow + instruction codes + math captions)
   v
Existing AERIS Closed-Loop Simulator (anti_drone/simulation.py, PILOT mode)
   |-- controller.py (optional source_seq/timestamp passthrough + pilot_link_lost flag)
   |-- attacks.py    (Act 1: replay_channel="phone_sensors" bypasses double C2 replay;
   |                  Act 2: existing unauthorized_cmd DIVERT with target_requires_auth=False/True)
   |-- monitoring.py (unchanged: STALE_MESSAGE, UNAUTH_COMMAND)
   |-- decision.py   (unchanged: THREAT_IDENTIFIED -> AUTH_SAFETY_PASSED -> EFFECT_LAUNCHED ->
   |                  EFFECT_VERIFIED / UNAUTH_ATTEMPT_OBSERVED -> SAFETY_AUTO_ABORT -> FINAL_OUTCOME)
   |-- safety.py     (unchanged: independent physical safety envelope on true state p_reference)
   v
JSONL Run Log (runs/) + Optional Live WebSocket Stream (for 3D WebGL 2 Viewer in B4)
```

### Compact Binary Protocol (`anti_drone/phone_bridge/protocol.py`)
- **Custom 128-bit GATT Service UUID:** `7b9a0001-4a45-5249-5342-4c4550484f4e`
  - `SENSORS` (Notify, phone -> laptop, ~25 Hz): `7b9a0002-4a45-5249-5342-4c4550484f4e`
  - `DISPLAY` (Write-Without-Response, laptop -> phone, ~10 Hz): `7b9a0003-4a45-5249-5342-4c4550484f4e`
- **Frame header (7 B) + CRC-16/CCITT tail (2 B) = 9 B overhead:**
  - `HELLO` (`0x01`, phone -> laptop): allowlist device name + short shared session token (~20–75 B).
  - `SENSOR_SAMPLE` (`0x02`, phone -> laptop, ~25 Hz): `seq (u32)`, `t_ms (u32)`, `accel_xyz (3×f32)`, `gyro_xyz (3×f32)`, `quat_wxyz (4×f32)`, `mag_xyz (3×f32)`, `battery_pct (u8)`, `button_flags (u8)` → **62 B payload, 71 B total**.
  - `DISPLAY_FRAME` (`0x03`, laptop -> phone, ~10 Hz): `seq (u32)`, `sim_t_ms (u32)`, `perceived_accel (3×f32)`, `perceived_gyro (3×f32)`, `perceived_euler_deg (3×f32)`, `perceived_cmd_vel (3×f32)`, `perceived_cmd_tilt_pr_deg (2×f32)`, `sim_gnss_lat_lon_alt (3×f32)`, `arrow_bearing_deg (f32)`, `delta_s (f32)`, 8 status/code bytes (`link_state`, `defense_state`, `act_code`, `banner_flags`, `instruction_code`, `outcome_code`, `safety_code`, `reserved`) → **92 B payload, 101 B total**.
  - `HELLO_ACK` (`0x04`, laptop -> phone): `accepted (u8)`, `reason_code (u8)`, `act_code (u8)` → **3 B payload, 12 B total**.
- **MTU & Chunking:** Negotiates MTU `>= 247` so both `SENSOR_SAMPLE` (71 B) and `DISPLAY_FRAME` (101 B) fit inside a **single** ATT packet. If an adapter negotiates a smaller MTU (e.g., 23 B), a lightweight 4-byte chunk envelope (`0xAE 0xCF msg_id idx_total`) transparently fragments and reassembles frames.

---

## 4. Control Mapping & Physical Rationale

- **Neutral pose calibration (`ARM`):** Captures the comfortable held quaternion `q_neutral` and heading `heading_neutral_deg`. Subsequent tilts are measured relative to `q_neutral`: `q_rel = q_neutral⁻¹ * q_cur`.
- **Tilt-to-velocity rationale:** A quadrotor tilted by angle $\theta$ produces horizontal acceleration $a \approx g \tan(\theta)$. `PhonePilot` applies a first-order mapping from relative pitch (forward/back) and relative roll (left/right) with a **5° dead zone**, saturating smoothly at AERIS's horizontal cruise limit (`±9.5 m/s` at `±30°` tilt, matching `physics.py` `max_horiz_speed = 9.5 m/s` and `safety.max_tilt_deg = 35°`).
- **Inverse mapping (for `PERCEIVED CMD` display in Act 2):** Accepted velocity setpoints `(v_fwd, v_right)` map back to an equivalent tilt angle via the inverse `atan` curve so the phone shows the exact equivalent tilt commanded by a forged setpoint.
- **No IMU position integration:** Double-integrating smartphone accelerometer readings drifts by metres within seconds; UAV position always comes from the simulator, never from walking with the phone.
- **Yaw & altitude:** UAV heading tracks relative phone heading via rate-limited yaw (`±90 deg/s`); altitude holds by default (optional bounded climb/descend button flags).
- **Stale-stream failsafe:** If the phone stream stops (`> 0.6 s` releases sticks; `> 2.0 s` triggers AERIS's native `CONTINGENCY_HOVER`, and `> 5.0 s` triggers `CONTINGENCY_RTH`), preventing runaway motion cleanly.

---

## 5. Two Showcase Acts & Stage Demo Scenario

- **Demo scenario (`anti_drone/phone_bridge/demo_scenario.py`):** Derived from `ny_i95` without altering the baseline `SiteGeometry` or quantitative benchmark results (`results/summary.json`). Starts at `(-450, -775, 96)` (~254 m SW of the refinery objective `(-245, -625, 92)`, `33.1 m` obstacle clearance) with `threat_detection_radius = 210 m` so a complete stage act runs smoothly in ~45–90 s. **Used only for live demos — never mixed into quantitative benchmark tables.**
- **Act 1 — `replay` (`phone_sensors` channel):** Early scripted prompt asks the user to bank LEFT for ~8 s (recorded cleanly into the in-memory `phone_sensors` history buffer) before approaching the facility. Once `THREAT_IDENTIFIED` passes the authorization/safety gate, `PhoneSensorReplayHook` loops the recorded left-bank samples (`perceived(t) = raw(t - delta)`). Even as the user tilts FORWARD, the UAV banks left toward open airspace and AERIS raises `STALE_MESSAGE` → `EFFECT_VERIFIED`.
- **Act 2 — `unauth_off` & `unauth_on` (`cmd_uplink` channel):** Reuses AERIS's `unauthorized_cmd` (`DIVERT` toward safe open corridor `(-520, -520, 98)`, `45.3 m` clearance, `authenticated=False`).
  - `unauth_off` (`target_requires_auth=False`): Forged command accepted (`UNAUTH_CMD_ACCEPTED`), UAV diverts safely, phone displays forged velocity & equivalent tilt (`Your controls are being overridden`).
  - `unauth_on` (`target_requires_auth=True`): Forged command rejected (`UNAUTH_CMD_REJECTED`, `UNAUTH_ATTEMPT_OBSERVED`), phone's `PERCEIVED` command matches genuine tilt, and UAV continues obeying the user.

---

## 6. Milestone Roadmap

- **B0 (Done):** Feasibility audit, protocol sizing, non-invasive AERIS design, `docs/bonus_phone.md` skeleton.
- **B1 (Next — Checkpoint 1):** Headless core (`protocol`, `allowlist`, `transports/{base,ws_rfc6455,ws_transport,ble_transport,emulator}`, `channel`, `pilot`, `demo_scenario`, `showcase`, `runner`, `run_phone_live.py`) + unit, AST separation, determinism, and end-to-end emulator tests.
- **B2 (Checkpoint 2):** Native Kotlin Android app + Gradle CLI build + APK + on-device checklist.
- **B3:** On-device BLE + USB (`adb reverse` + WS) integration fixes.
- **B4:** WebGL 2 live phone panel & live viewer sync.
- **B5:** Final documentation, Mermaid flowcharts, and report limitations paragraph.
