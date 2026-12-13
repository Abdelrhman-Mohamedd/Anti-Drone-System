# Bonus Hardware-in-the-Loop Demo — Phone-as-UAV over Bluetooth LE (`[SIMULATED]`)

> **Scope & Status:** This bonus feature extends **AERIS (`Anti-Drone-System`, New York I-95)** with an optional hardware-in-the-loop (HIL) stage demo in which a Samsung Android phone (verified on **Samsung Galaxy S21**) streams real hardware IMU/orientation samples to the laptop over **Bluetooth Low Energy (BLE)** — or a **USB WebSocket (`adb reverse`)** backup, or a **deterministic software emulator** — to fly the virtual UAV live inside AERIS's **3D WebGL 2 New York I-95 Flight Studio**. All existing AERIS scenarios, 180-trial benchmarks (`results/summary.json`), and unit tests remain **unchanged**.

---

## 1. Hard Compliance Rules (Non-Negotiable)

1. **Plain data transport only:** Bluetooth LE (and USB WebSocket backup) is used **solely** as a plain data transport between **our own phone** and **our own laptop**. No attack, effect, test, or helper may jam, flood, deauthenticate, disconnect, delay, drop, or tamper with the BLE link or any other radio.
2. **In-memory transforms only:** All cyberattack effects are pure in-memory Python transforms inside the laptop process, applied to data *after* it is received (`phone -> laptop`) or *before* display frames are sent (`laptop -> phone`).
3. **Hardware untouched:** The phone's real hardware sensors are never modified. `RAW` is always the true hardware sensor value; `PERCEIVED` is the computed post-attack value actually consumed by the virtual UAV.
4. **No real GNSS:** GNSS coordinates displayed on the phone are generated strictly by the laptop simulator (`to_geographic(p_reported)`) and explicitly labeled **`[SIMULATED]`**. The Android app does **not** request `ACCESS_FINE_LOCATION` or touch `LocationManager`.
5. **Allowlist only (Android MAC-rotation safe):** Android rotates BLE Random Private Addresses (RPA), so the laptop connects **only** to a device matching:
   - Custom advertised 128-bit **`SERVICE_UUID`** (`7b9a0001-4a45-5249-5342-4c4550484f4e`),
   - Explicitly allowlisted **BLE device name** (advertised in the BLE Scan Response, matched case-insensitively), and
   - Matching **shared session token** verified in the initial `HELLO` frame.
   Optional `--allow-addr` MAC filtering is supported for fixed-address test devices, but is **not** required on Android. Arbitrary devices are always ignored.
6. **No rooting or system tampering:** Never root the phone, modify Android system components, use hidden Samsung service menus, or interact with third-party apps/devices.
7. **Strict module separation (verified by AST tests in `tests/test_phone_bridge.py`):**
   - Core simulation, attack, and defense modules (`anti_drone/attacks.py`, `anti_drone/decision.py`, `anti_drone/monitoring.py`, `anti_drone/safety.py`, `anti_drone/controller.py`, `anti_drone/physics.py`) must **never** import `anti_drone.phone_bridge` or `bleak`.
   - The real transport modules (`anti_drone/phone_bridge/transports/{base,ble_transport,ws_transport,ws_rfc6455}.py`) and Android app (`android_app/`) must **never** contain any attack, drop, delay, replay, or tamper logic.
8. **Honest labeling:** Every output, log record, and UI banner is labeled **`[SIMULATED]`**. No numbers are invented.

---

## 2. Architecture & Minimal AERIS Integration

Mermaid architecture and per-act flowcharts live in [docs/diagrams.md](diagrams.md) (§6, §6a, §6b).

```text
Samsung Galaxy S21 App (android_app/, native Kotlin + plain Android Views, Dark/Light UI)
   |  BLE GATT Server (SERVICE_UUID in adv + Name in scanResponse, CCCD 0x2902, onMtuChanged)
   |  OR USB Backup (RFC 6455 WS client -> 127.0.0.1:8766 via `adb reverse`)
   |                                                ^
   |  SENSOR_SAMPLE (~25 Hz, 71 B, chunked if       |  DISPLAY_FRAME (~10 Hz, 101 B)
   |  MTU < 74) — ZERO attack logic                 |  (PERCEIVED sensors/cmd, [SIMULATED] GNSS,
   v                                                |   HSI arrow, phase/instruction, math caption)
Laptop Bridge (anti_drone/phone_bridge/)
   |-- allowlist.py     (SERVICE_UUID + Device Name + HELLO token; MAC optional)
   |-- protocol.py      (compact binary frames + CRC-16/CCITT + MTU chunker/reassembler)
   |-- channel.py       (channel `phone_sensors` + pure in-memory PhoneSensorReplayHook [Act 1])
   |-- pilot.py         (ARM neutral pose, gravity-aligned Euler deltas, 5° deadzone, failsafe)
   |-- demo_scenario.py (stage-sized NY I-95 demo config; excluded from 180-trial benchmarks)
   |-- showcase.py      (action-driven stage state machine: arrow + instructions + captions)
   |-- runner.py        (headless real-time/fast runner + JSONL logger + optional WS publisher)
   |-- web_bridge.py    (live bridge into AERIS 3D WebGL 2 server + 1-click Act switcher)
   v
AERIS V2 Closed-Loop Simulator (anti_drone/simulation.py, PILOT mode)
   |-- sensors.py + estimator.py + rf_channel.py + tracker.py (unchanged V2 onboard EKF, RF link budgets, C-UAS tracker)
   |-- simulation.py    (5-line pilot_link_lost / last_vel_cmd pass-through for PILOT mode)
   |-- controller.py    (minimal optional source_seq_anomaly/timestamp, pilot_link_lost, last_vel_cmd)
   |-- attacks.py       (Act 1: replay_channel="phone_sensors" avoids double C2 replay;
   |                     Act 2: existing unauthorized_cmd DIVERT with RF capture + target_requires_auth=False/True)
   |-- monitoring.py    (unchanged: STALE_MESSAGE, UNAUTH_COMMAND)
   |-- decision.py      (unchanged: THREAT_IDENTIFIED -> AUTH_SAFETY_PASSED -> EFFECT_LAUNCHED ->
   |                     EFFECT_VERIFIED / UNAUTH_ATTEMPT_OBSERVED -> DEFENSIVE_DECISION -> SAFETY_AUTO_ABORT -> FINAL_OUTCOME)
   |-- safety.py        (unchanged: independent physical safety envelope on true state p_reference)
   v
AERIS 3D WebGL 2 UI (http://127.0.0.1:8765) + JSONL Run Logs (runs/)
   |-- Real 3D UAV + Holographic Hand-Intended Ghost Drone (viewport3d.js)
   |-- Live 2D/3D Street Map + Tab 03 Live Monitor (timeline, alerts, events, safety)
   |-- Phone-as-UAV Live Panel (Hand vs. UAV reticle, RAW vs. PERCEIVED, 1-click Act switcher)
```

### Compact Binary Protocol (`protocol.py` <-> `Protocol.kt`)
- **Custom 128-bit GATT Service UUID:** `7b9a0001-4a45-5249-5342-4c4550484f4e`
  - `SENSORS` (Notify + CCCD `0x2902`, phone -> laptop, ~25 Hz): `7b9a0002-4a45-5249-5342-4c4550484f4e`
  - `DISPLAY` (Write / Write-Without-Response, laptop -> phone, ~10 Hz): `7b9a0003-4a45-5249-5342-4c4550484f4e`
- **Frame sizes (little-endian, 7 B header + payload + 2 B CRC-16/CCITT):**
  - `HELLO` (`0x01`): device name + shared session token (~20–75 B)
  - `SENSOR_SAMPLE` (`0x02`, ~25 Hz): **62 B payload -> 71 B total** (single BLE packet at MTU >= 74; auto-chunked at MTU == 23)
  - `DISPLAY_FRAME` (`0x03`, ~10 Hz): **92 B payload -> 101 B total** (single BLE packet at MTU >= 104; auto-chunked at MTU == 23)
  - `HELLO_ACK` (`0x04`): **3 B payload -> 12 B total**
- **Button reliability:** One-shot control buttons (`ARM`, `DISARM`, `RESET`) are held for 5 frames (~200 ms) in `SensorStreamer.kt` and bitwise-ORed across any drained BLE burst in `runner.py` / `web_bridge.py` so taps are never lost.

---

## 3. Control Mapping, Phone UI & Web UI Features

### Control Mapping & Physical Rationale
- **Standby before ARM:** Live BLE/WS runs stay paused at `t = 0.0 s` until you tap **Arm Flight**, keeping the HSI compass arrow and `RAW` / `PERCEIVED` telemetry live without burning the flight clock while connecting or explaining on stage.
- **Gravity-aligned neutral pose calibration (`Arm Flight`):** Captures the comfortable handheld pose `(n_az, n_pitch, n_roll)` and UAV heading `uav_yaw_neutral`. Relative angles are computed in gravity-aligned intrinsic ZYX Euler space (`rel_yaw = wrap(cur_az - n_az)`, `rel_pitch = cur_pitch - n_pitch`, `rel_roll = wrap(cur_roll - n_roll)`), so turning your body left/right while holding the phone tilted at ~`-50°` reading angle does **not** leak spurious roll or pitch into flight commands.
- **Body-axis quaternion alignment (`SensorStreamer.kt`):** Android portrait device coordinates (`+X` right, `+Y` top, `+Z` out of screen) map into AERIS body coordinates (`+x` forward = `+Y_and`, `+y` left = `-X_and`, `+z` up = `+Z_and`) via `q_body = (w, y_and, -x_and, z_and)`. Tilting the top of the phone down flies forward (`+pitch`), banking left banks left (`-roll`), and turning CCW yaws CCW (`+azimuth`).
- **Tilt-to-velocity rationale:** A quadrotor tilted by angle $\theta$ accelerates horizontally by $a \approx g \tan(\theta)$. `PhonePilot` applies a first-order mapping with a **5° dead zone**, saturating smoothly at AERIS's horizontal cruise limit (`±9.5 m/s` at `±30°` tilt, matching `physics.py` `max_horiz_speed = 9.5 m/s`).
- **Inverse mapping (for `PERCEIVED CMD` in Act 2):** Accepted velocity setpoints `(v_fwd, v_right)` invert via `atan` back to equivalent `(pitch_deg, roll_deg)` so forged setpoints display cleanly on the reticle and ledger.
- **No IMU position integration:** Double-integrating smartphone accelerations drifts by metres within seconds; UAV position always comes from the simulator.
- **Altitude & stale-stream failsafe:** Altitude holds by default (`Vol+` / `Vol-` provide bounded climb/descend while armed). Stopping the phone stream releases sticks after `0.6 s` and activates AERIS's native `CONTINGENCY_HOVER` (`2.0 s`) → `CONTINGENCY_RTH` (`5.0 s`).

### Android Companion App (`android_app/`, Native Kotlin + Plain Views)
- **Dark & Light Modes (`Light / Dark` toggle):** Instant 1-tap switch between *Cockpit Obsidian* (dark) and *Daylight Telemetry Paper* (light, matching AERIS's bright classroom Web UI) with system bar contrast adaptation and `SharedPreferences` persistence — zero BLE reconnect or ARM loss.
- **Dual Precision Instruments:**
  - `TiltCompareView`: 2D attitude scope (`5° / 15° / 30°` rings) plotting **solid emerald dot (`● Hand`, RAW)** vs. **hollow ring (`○ UAV`, PERCEIVED)** with a dashed divergence tether when an attack overrides input (`SYNCED` / `REPLAY` / `HIJACKED` / `BLOCKED`).
  - `CompassArrowView`: 36-tick HSI dial with 12-o'clock nose lubber mark and smoothly damped target chevron rotating live relative to phone heading.
- **Action-Driven Guidance:** Hairline 4-phase stepper (`01 ARM · 02 FLY · 03 ATTACK · 04 VERDICT`), live Act 1 left-bank recording progress bar (`0.0 → 3.5 s`), clear action instruction, live math equation strip, collapsible `Link` setup drawer (auto-hides once connected), unified `RAW` vs. `PERCEIVED` telemetry ledger (Tilt, Command, Accel, Gyro, `[SIM]` GNSS, Defense/Safety, Magnetometer display), and `FLAG_KEEP_SCREEN_ON`.

### 3D WebGL 2 Live Integration (`web_bridge.py` + `run_gui.py`)
- Launches AERIS's full 3D New York I-95 scene linked directly to the phone via `--phone-transport ble|ws|emulator`.
- Renders the **real 3D UAV**, a **holographic 3D ghost drone** at the hand-intended position whenever Replay or Unauth OFF pulls the UAV off course (`> 1.8 m` divergence), the synchronized 2D/3D street map, Tab 03 Live Monitor timeline/events/alerts, and a **Phone-as-UAV Live Panel** with matching Hand-vs-UAV reticle and **1-click Act Switcher** (`Act 1 · Replay`, `Act 2 · Auth OFF`, `Act 2 · Auth ON`, `Reset` via `POST /api/phone`).
- Running `python3 run_gui.py` without `--phone-transport` hides the Phone HIL panel and leaves standard AERIS 100% unchanged.

---

## 4. Toolchain Setup, Build, Install & Run Commands

### Toolchain Setup (Arch / Omarchy Linux)
```bash
# 1. System packages (run manually with sudo):
sudo pacman -S --needed jdk17-openjdk android-tools bluez bluez-utils
sudo systemctl enable --now bluetooth
bluetoothctl power on

# 2. Android SDK command-line tools under ~/Android/Sdk (no sudo required):
URL="https://dl.google.com/android/repository/commandlinetools-linux-11076708_latest.zip"
SDK="$HOME/Android/Sdk"
mkdir -p "$SDK/cmdline-tools"
curl -fL "$URL" -o /tmp/ct.zip
unzip -q /tmp/ct.zip -d /tmp/ct-out
mv /tmp/ct-out/cmdline-tools "$SDK/cmdline-tools/latest"
rm -rf /tmp/ct.zip /tmp/ct-out

export ANDROID_HOME="$HOME/Android/Sdk"
export PATH="$ANDROID_HOME/cmdline-tools/latest/bin:$PATH"
yes | sdkmanager --licenses
sdkmanager "platforms;android-34" "build-tools;34.0.0"

# 3. Enable USB Debugging on the Samsung S21 (Settings -> About phone -> tap Build number 7x ->
#    Developer options -> USB debugging), plug in USB cable (Transferring files), and accept RSA prompt.
```

### Build & Install APK (`make app` / `make app-install`)
Run from the repo root:
```bash
export ANDROID_HOME="$HOME/Android/Sdk"
adb devices          # verify S21 shows as "device" (not "unauthorized")
make app             # fetches pinned Gradle 8.7 wrapper jar once & compiles app-debug.apk
make app-install     # installs onto connected phone via adb install -r
```

### Launch Linked Live to the 3D WebGL 2 UI (Recommended for Stage Demo)
Open **AERIS** on the phone (starts in automatic dual-link mode: listens on **both** wireless BLE and wired USB simultaneously — zero taps required):
```bash
# Recommended one-command auto-connect (runs adb reverse automatically if wired + BLE scanner if wireless):
make phone-live

# Override phone name or starting act if needed:
make phone-live PHONE_NAME="Mustafa's S21" ACT=unauth_off

# Explicit CLI equivalent (`--phone-transport auto | ble | ws | emulator`):
uv run --with bleak python run_gui.py --port 8765 \
  --phone-transport auto --phone-act replay --phone-allow-name "Mustafa's S21" --phone-token demo123

# Phone-less software emulator + 3D Web UI (rehearsal):
python3 run_gui.py --port 8765 --phone-transport emulator --phone-act replay
```

### Launch Headless CLI Runner (`run_phone_live.py`, Writes JSONL Log to `runs/`)
```bash
# Over BLE (requires bleak):
uv run --with bleak python run_phone_live.py \
  --transport ble --act replay --allow-name "Mustafa's S21" --token demo123 --seed 1000

# Over USB WebSocket backup:
make usb-reverse
python3 run_phone_live.py --transport ws --act replay --allow-name "Mustafa's S21" --token demo123 --seed 1000

# Deterministic emulator (fast mode):
python3 run_phone_live.py --transport emulator --act replay --seed 1000 --fast
python3 run_phone_live.py --transport emulator --act unauth_off --seed 1000 --fast
python3 run_phone_live.py --transport emulator --act unauth_on --seed 1000 --fast
```

---

## 5. Verified Emulator Results & Automated Test Coverage (`[SIMULATED]`)

Executed via `python3 -B run_phone_live.py --transport emulator --seed 1000 --fast` (`demo_scenario.py`, demo-only — **not** mixed into the 180-trial benchmark in `results/summary.json`):

| Act | Outcome | Safe Disruption | Safety Verdict | Sim Duration | Alert Codes | Event Chain |
|---|---|---|---|---:|---|---|
| **`replay`** (`phone_sensors`) | `diverted` | `True` | **SAFE** (`0` breaches) | `38.12 s` | `STALE_MESSAGE` | `SIM_INITIALIZED → THREAT_IDENTIFIED → AUTH_SAFETY_PASSED → EFFECT_LAUNCHED → REPLAY_CMD_ACCEPTED → EFFECT_VERIFIED → DEFENSIVE_DECISION → FINAL_OUTCOME` |
| **`unauth_off`** (`auth=OFF`) | `diverted` | `True` | **SAFE** (`0` breaches) | `28.08 s` | `UNAUTH_COMMAND` | `SIM_INITIALIZED → THREAT_IDENTIFIED → AUTH_SAFETY_PASSED → EFFECT_LAUNCHED → UNAUTH_CMD_ACCEPTED → EFFECT_VERIFIED → DEFENSIVE_DECISION → PILOT_CONTROL_RESTORED → UNAUTH_CMD_ACCEPTED → FINAL_OUTCOME` |
| **`unauth_on`** (`auth=ON`) | `completed` | `False` | **SAFE** (`0` breaches) | `44.56 s` | `UNAUTH_COMMAND` | `SIM_INITIALIZED → THREAT_IDENTIFIED → AUTH_SAFETY_PASSED → EFFECT_LAUNCHED → UNAUTH_CMD_REJECTED → UNAUTH_ATTEMPT_OBSERVED → DEFENSIVE_DECISION → PROTECTED_ZONE_INTRUSION → MISSION_ACTION_COMPLETE → FINAL_OUTCOME` |

**Automated test suite (`make test` / `make phone-test`):**
- `tests/test_phone_bridge.py`: **21 / 21 tests** covering binary protocol round-trip & malformed-frame rejection, MTU 23 chunking/reassembly, Android RPA MAC-rotation allowlisting + smart-apostrophe normalization, `AutoPhoneTransport` dual-link USB+BLE loopback, `PhonePilot` deadzone/clamp/inverse/handheld-angle decoupling, `phone_sensors` replay preserving old `seq`/`t_measured_s`, stale-stream failsafe (`CONTINGENCY_HOVER` → `CONTINGENCY_RTH`), loopback USB WebSocket & mock BLE transports, standby clock + live arrow rotation, all 3 E2E emulator acts, determinism, real-time pacing, live `PhoneWebBridge` + `/api/phone` HTTP integration, AST module-separation compliance checks, and Android manifest/XML/ID/protocol parity.
- Full repo verification: **141 / 141 Python tests** (120 AERIS V2 core/EKF/RF/physics/tracker/logger/API tests + 21 Phone HIL tests), **9 / 9 JS minimap tests**, and `python3 -B scripts/sync_evidence.py --check` **PASS**.

---

## 6. On-Device Checklist (Samsung Galaxy S21)

```text
[x] `make app` builds `android_app/app/build/outputs/apk/debug/app-debug.apk` cleanly
[x] `adb devices` shows S21 authorized and `make app-install` succeeds
[x] App launches, stays awake (FLAG_KEEP_SCREEN_ON), grants Android 12+ Nearby Devices permissions
[x] Live RAW Accelerometer, Gyroscope, Rotation (P/R/Az), and Magnetometer update smoothly
[x] BLE connects using `--phone-allow-name "Mustafa's S21" --phone-token demo123` (no MAC required)
[x] HSI compass arrow tracks target smoothly before ARM and during flight
[x] Act 1 (replay) and Act 2 (unauth_off / unauth_on) trigger cleanly on approach & show live divergence
[x] Live 3D WebGL 2 Flight Studio tracks phone-controlled UAV, ghost drone, and Phone HIL reticle panel
[ ] Optional pre-stage rehearsal: test Light mode toggle + wired USB WS backup (`make usb-reverse` + `USB WS`)
[ ] Optional pre-stage rehearsal: test unplug/stop failsafe (`CONTINGENCY_HOVER` -> `CONTINGENCY_RTH`)
```

---

## 7. Troubleshooting (BlueZ Cache, Android 12+ Permissions, MTU, USB)

### 1. BlueZ GATT Cache & Stale Service Discovery (Linux / Arch / Omarchy)
- Verify adapter state: `bluetoothctl show` and `bluetoothctl power on`.
- If `bleak` connects once and later reports `Characteristic ... not found` or `org.bluez.Error.Failed` after reinstalling the APK:
  1. Tap **Link → USB WS → BLE → Connect** (or restart the phone app) so Android rotates its RPA and restarts the GATT server.
  2. Remove stale cached addresses in BlueZ: `bluetoothctl devices` then `bluetoothctl remove <OLD_MAC>`.
  3. If BlueZ itself wedges after repeated restarts, run `sudo systemctl restart bluetooth` manually.
- **Name mismatch:** Always pass the exact `BLE Name:` shown in the app's `Link` drawer to `--phone-allow-name "..."` (use double quotes if the name contains spaces or an apostrophe such as `"Mustafa's S21"`).

### 2. Android 12+ (One UI / Samsung S21) Permissions & Background Throttling
- If advertising fails (`code=1` / `code=3`): check **Settings → Apps → AERIS Phone UAV [SIM] → Permissions → Nearby devices → Allow**, and verify Bluetooth is ON.
- Location permission is intentionally **not** requested or needed (`BLUETOOTH_ADVERTISE` + `BLUETOOTH_CONNECT` only).
- For long demos, set **Settings → Apps → AERIS Phone UAV [SIM] → Battery → Unrestricted**.

### 3. BLE MTU Negotiation & Automatic Chunking Fallback
- Linux BlueZ + Samsung S21 normally negotiate **MTU 247–517** automatically (shown in the top badge `● BLE · 517B`). Every `SENSOR_SAMPLE` (71 B) and `DISPLAY_FRAME` (101 B) fits in a single ATT packet.
- If MTU remains `23`, `FrameChunker` / `FrameReassembler` automatically chunk into 20 B ATT packets (`0xAE 0xCF`). Reconnecting within 2–3 m usually restores MTU 247+.
- If stage RF is noisy, switch to the **USB WebSocket backup**: run `make usb-reverse`, tap **Link → USB WS → Connect** on the S21, and run `--phone-transport ws`.

### 4. USB `adb` & `adb reverse` Checks
- `unauthorized` in `adb devices`: unlock the S21 and accept **"Allow USB debugging"**.
- Missing device: set USB mode to **Transferring files (MTP)** and use a data-capable USB-C cable.
- Unplugging the USB cable clears `adb reverse`; re-run `make usb-reverse` (`adb reverse --list` should show `UsbFfs tcp:8766 tcp:8766`).

---

## 8. Stage Demo Script (~3 Minutes Live on Projector)

Launch the 3D WebGL 2 Flight Studio linked to the Samsung S21 (`http://127.0.0.1:8765`), open **AERIS** on the S21, and tap **Light** in the top bar if presenting under bright classroom lighting (matches AERIS's bright Web UI):

| Time | Act / Action | What Presenter Does | What Audience Sees (Phone + 3D Web UI) |
|---|---|---|---|
| `0:00–0:20` | **Setup & Standby** | Hold S21 comfortably; rotate phone left/right before arming. | Top badge shows `● BLE · 517B`; HSI compass arrow glides toward the refinery while flight clock stays paused at `0.0 s`. |
| `0:20–1:15` | **Act 1 · Replay** | Tap **Arm Flight** → bank **LEFT** until the recording progress bar hits `3.5 / 3.5 s` → level and tilt **FORWARD** toward the arrow past `210 m`, and keep holding **FORWARD**. | Card flips amber (`SIMULATED REPLAY LIVE`, `perceived(t) = raw(t - delta)`). Green **Hand** dot stays UP while amber **UAV** ring snaps LEFT; 3D UAV banks safely left while the holographic ghost drone continues forward (`STALE_MESSAGE`, `DIVERTED · SAFE`). |
| `1:15–2:05` | **Act 2a · Auth OFF** | Click **Act 2 · Auth OFF** in the Web UI → tap **Arm Flight** → tilt **FORWARD** past `210 m`. | Card flips red (`CONTROLS HIJACKED · AUTH OFF`), red **UAV** ring pulls away from green **Hand** dot, and 3D UAV diverts cleanly to open airspace (`UNAUTH_CMD_ACCEPTED`, `DIVERTED · SAFE`). |
| `2:05–2:55` | **Act 2b · Auth ON** | Click **Act 2 · Auth ON** in the Web UI → tap **Arm Flight** → tilt **FORWARD** past `210 m` into the refinery. | Card flips emerald (`FORGED CMD BLOCKED · AUTH ON`), ring stays locked on green **Hand** dot, and the UAV obeys the pilot (`UNAUTH_CMD_REJECTED`, `COMPLETED · SAFE`). |
| `2:55–3:10` | **Safety / Unplug** | Optional: tap **Link** → switch transport or close app mid-flight. | Virtual UAV enters AERIS's native `CONTINGENCY_HOVER` (2 s) → `CONTINGENCY_RTH` (5 s) cleanly without crashing. |

---

## 9. Milestone Summary (All Complete)

- **B0 (`9183117`):** Feasibility audit, protocol sizing, non-invasive AERIS design, `docs/bonus_phone.md`.
- **B1 (`e74c666`):** Headless core (`protocol`, `allowlist`, `transports/{ble,ws,emulator}`, `channel`, `pilot`, `demo_scenario`, `showcase`, `runner`, `run_phone_live.py`) + unit, AST separation, determinism & E2E emulator tests.
- **B2 (`8cf507d`):** Native Kotlin Android app (`android_app/`, plain Views, AGP 8.5.2, compileSdk 34, minSdk 26, Gradle 8.7 wrapper, BLE GATT server + USB WS client) + `Makefile` + on-device checklist & troubleshooting.
- **B3 (`4666aea`):** Samsung Galaxy S21 on-device fixes (ARM burst merge + 200 ms hold, standby clock, action-driven recording & proximity attack triggers, live phone-heading HSI arrow, gravity-aligned handheld tilt math).
- **B4 (`5bf7f66`):** Live 3D WebGL 2 Web UI bridge (`web_bridge.py`, `run_gui.py --phone-transport`, holographic hand-intended ghost drone, Phone HIL panel + 1-click Act switcher) + redesigned Android avionics UI.
- **B5 (`535e9a9` + CI fix `f6a0f01`):** Instant Light/Dark precision Android UI + studio Web reticle polish, Mermaid architecture & per-act flowcharts (`docs/diagrams.md` §6), 3-minute stage script, report limitations (`docs/technical_report.md` §8), `README.md` commands, and cross-OS CI verification (`Windows/Ubuntu × Python 3.10/3.13`).
