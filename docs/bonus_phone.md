# Bonus Hardware-in-the-Loop Demo — Phone-as-UAV over Bluetooth LE (`[SIMULATED]`)

> **Scope & Status:** This bonus feature extends **AERIS (`Anti-Drone-System`, New York I-95)** with an optional hardware-in-the-loop (HIL) stage demo in which a Samsung Android phone (tested target: **Samsung Galaxy S21**) streams real IMU/orientation samples to the laptop over Bluetooth Low Energy (BLE) — or USB WebSocket (`adb reverse`) backup, or a deterministic software emulator — to fly the **virtual UAV** in real time. All existing AERIS scenarios, 180-trial benchmarks (`results/summary.json`), and unit tests remain **unchanged**.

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
7. **Strict module separation (verified by AST tests):**
   - Core attack and defense modules (`anti_drone/attacks.py`, `anti_drone/decision.py`, `anti_drone/monitoring.py`, `anti_drone/safety.py`, `anti_drone/controller.py`, `anti_drone/physics.py`) must **never** import `anti_drone.phone_bridge` or `bleak`.
   - The transport package (`anti_drone/phone_bridge/transports/`) and Android app (`android_app/`) must **never** contain any attack, drop, delay, replay, or tamper logic.
8. **Honest labeling:** Every output, log record, and UI banner is labeled **`[SIMULATED]`**. No numbers are invented.

---

## 2. Architecture & Minimal AERIS Integration

```text
Samsung Galaxy S21 App (android_app/, native Kotlin + plain Android Views)
   |  BLE GATT Server (SERVICE_UUID in adv + Name in scanResponse, CCCD 0x2902, onMtuChanged)
   |  OR USB Backup (RFC 6455 WS client -> 127.0.0.1:8766 via `adb reverse`)
   |                                                ^
   |  SENSOR_SAMPLE (~25 Hz, 71 B, chunked if       |  DISPLAY_FRAME (~10 Hz, 101 B)
   |  MTU < 74) — ZERO attack logic                 |  (PERCEIVED sensors/cmd, [SIMULATED] GNSS,
   v                                                |   rotating arrow, instruction, math caption)
Laptop Bridge (anti_drone/phone_bridge/)
   |-- allowlist.py (SERVICE_UUID + Device Name + HELLO token; MAC optional)
   |-- protocol.py  (compact binary frames + CRC-16/CCITT + MTU chunker/reassembler)
   |-- channel.py   (channel `phone_sensors` + pure in-memory PhoneSensorReplayHook [Act 1])
   |-- pilot.py     (ARM neutral pose, 5 deg deadzone, g*tan(theta) tilt->vel, stale failsafe)
   |-- showcase.py  (stage state machine: rotating arrow + instruction codes + math captions)
   v
Existing AERIS Closed-Loop Simulator (anti_drone/simulation.py, PILOT mode)
   |-- controller.py (optional source_seq_anomaly/timestamp passthrough + pilot_link_lost flag)
   |-- attacks.py    (Act 1: replay_channel="phone_sensors" bypasses double C2 replay;
   |                  Act 2: existing unauthorized_cmd DIVERT with target_requires_auth=False/True)
   |-- monitoring.py (unchanged: STALE_MESSAGE, UNAUTH_COMMAND)
   |-- decision.py   (unchanged: THREAT_IDENTIFIED -> AUTH_SAFETY_PASSED -> EFFECT_LAUNCHED ->
   |                  EFFECT_VERIFIED / UNAUTH_ATTEMPT_OBSERVED -> SAFETY_AUTO_ABORT -> FINAL_OUTCOME)
   |-- safety.py     (unchanged: independent physical safety envelope on true state p_reference)
   v
JSONL Run Log (runs/) + Optional Local WebSocket Stream (for 3D WebGL 2 Viewer in B4)
```

### Compact Binary Protocol (`protocol.py` <-> `Protocol.kt`)
- **Custom 128-bit GATT Service UUID:** `7b9a0001-4a45-5249-5342-4c4550484f4e`
  - `SENSORS` (Notify + CCCD `0x2902`, phone -> laptop, ~25 Hz): `7b9a0002-4a45-5249-5342-4c4550484f4e`
  - `DISPLAY` (Write / Write-Without-Response, laptop -> phone, ~10 Hz): `7b9a0003-4a45-5249-5342-4c4550484f4e`
- **Frame sizes (little-endian, 7 B header + payload + 2 B CRC-16/CCITT):**
  - `HELLO` (`0x01`): device name + shared session token (~20–75 B)
  - `SENSOR_SAMPLE` (`0x02`, ~25 Hz): **62 B payload -> 71 B total** (fits in 1 BLE packet when MTU >= 74; auto-chunked if MTU == 23)
  - `DISPLAY_FRAME` (`0x03`, ~10 Hz): **92 B payload -> 101 B total** (fits in 1 BLE packet when MTU >= 104; auto-chunked if MTU == 23)
  - `HELLO_ACK` (`0x04`): **3 B payload -> 12 B total**

---

## 3. Control Mapping & Physical Rationale

- **Neutral pose calibration (`ARM`):** Captures the comfortable held quaternion `q_neutral` and neutral heading `heading_neutral_deg`. Subsequent tilts are measured relative to `q_neutral`: `q_rel = q_neutral⁻¹ * q_cur`.
- **Body-axis quaternion alignment (`SensorStreamer.kt`):** Android portrait device coordinates (`+X` right, `+Y` top, `+Z` out of screen) are mapped into AERIS aerospace body coordinates (`+x` forward = `+Y_and`, `+y` left = `-X_and`, `+z` up = `+Z_and`) via `q_body = (w, y_and, -x_and, z_and)`. Tilting the top of the phone down flies forward (`+pitch`), banking left banks left (`-roll`), and turning CCW yaws CCW (`+azimuth`).
- **Tilt-to-velocity rationale:** A quadrotor tilted by angle $\theta$ accelerates horizontally by $a \approx g \tan(\theta)$. `PhonePilot` applies a first-order mapping with a **5° dead zone**, saturating smoothly at AERIS's horizontal cruise limit (`±9.5 m/s` at `±30°` tilt, matching `physics.py` `max_horiz_speed = 9.5 m/s`).
- **Inverse mapping (for `PERCEIVED CMD` in Act 2):** Accepted velocity setpoints `(v_fwd, v_right)` invert via `atan` back to equivalent `(pitch_deg, roll_deg)` so forged setpoints display cleanly as an equivalent tilt on the phone.
- **No IMU position integration:** Double-integrating smartphone accelerations drifts by metres within seconds; position comes solely from the simulator.
- **Stale-stream failsafe:** Stopping the phone stream neutralizes sticks after `0.6 s`, triggers AERIS's `CONTINGENCY_HOVER` at `2.0 s`, and `CONTINGENCY_RTH` at `5.0 s`.

---

## 4. Build, Install & Run Commands (Samsung Galaxy S21)

### Prerequisites (Installed by User — No `sudo` Run by Agent)
- **JDK 17** (`java -version` -> OpenJDK 17)
- **Android SDK** (`ANDROID_HOME=~/Android/Sdk`, with `platforms;android-34` and `build-tools;34.0.0`)
- **`adb`** (`android-tools`), with USB Debugging enabled on the Samsung S21 and RSA debugging prompt accepted on the phone screen
- **BLE Python environment:** `bleak` installed inside your `uv`-managed Python 3.12 virtualenv (e.g. `uv run --with bleak python ...` or `.venv/bin/python`)

### Build & Install APK (`make app` / `make app-install`)
Run from the repo root (`/home/fsociety/sem 7/CPS/proj/proj2/Anti-Drone-System`):
```bash
# 1. Verify Android SDK & connected Samsung S21
export ANDROID_HOME="$HOME/Android/Sdk"
adb devices   # should show your S21 as "device" (not "unauthorized")

# 2. Build debug APK (first run automatically fetches pinned Gradle 8.7 gradle-wrapper.jar)
make app
# Equivalent direct command (once gradle-wrapper.jar is present):
#   cd android_app && ./gradlew assembleDebug

# 3. Install APK onto the Samsung S21 over USB
make app-install
# Equivalent direct command:
#   adb install -r android_app/app/build/outputs/apk/debug/app-debug.apk
```

### Run Linked Live to the 3D WebGL 2 UI (Recommended for Stage Demo!)
Launch AERIS's full 3D New York I-95 Flight Studio linked directly to your Samsung S21 — shows the real 3D UAV, holographic hand-intended ghost drone during attacks, live 2D/3D street map, RAW vs. PERCEIVED reticle panel, Live Monitor timeline, and 1-click Act switching (`Act 1 Replay` / `Act 2 Auth OFF` / `Act 2 Auth ON`):

```bash
# Primary BLE + 3D Web UI (http://127.0.0.1:8765):
uv run --with bleak python run_gui.py --port 8765 \
  --phone-transport ble --phone-act replay --phone-allow-name "Mustafa's S21" --phone-token demo123

# Wired USB WebSocket backup + 3D Web UI:
make usb-reverse
python3 run_gui.py --port 8765 \
  --phone-transport ws --phone-act replay --phone-allow-name "Mustafa's S21" --phone-token demo123

# Phone-less emulator + 3D Web UI (rehearsal):
python3 run_gui.py --port 8765 --phone-transport emulator --phone-act replay
```

### Run Headless Laptop Bridge — Primary BLE Mode (with `uv` Python 3.12 + `bleak`)
1. Open **AERIS Phone UAV [SIM]** on the Samsung S21, grant **Nearby Devices** (`BLUETOOTH_ADVERTISE`, `BLUETOOTH_CONNECT`), leave mode on **BLE**, and read the exact **`BLE Name:`** shown in the app header (for example `Galaxy S21`).
2. Start the laptop bridge using the exact BLE Name and Token (`demo123` default):
```bash
# Act 1: Replay on phone_sensors
uv run python run_phone_live.py --transport ble --act replay --allow-name "Galaxy S21" --token demo123 --seed 1000

# Act 2a: Unauthorized Command (auth OFF -> hijacked safely)
uv run python run_phone_live.py --transport ble --act unauth_off --allow-name "Galaxy S21" --token demo123 --seed 1000

# Act 2b: Unauthorized Command (auth ON -> rejected, obeys phone)
uv run python run_phone_live.py --transport ble --act unauth_on --allow-name "Galaxy S21" --token demo123 --seed 1000
```

### Run Laptop Bridge — USB WebSocket Backup (`adb reverse`, Zero External Python Deps)
```bash
# 1. Forward phone loopback port 8766 -> laptop loopback port 8766 over USB cable
make usb-reverse
# (equivalent: adb reverse tcp:8766 tcp:8766)

# 2. Tap "USB WS" -> "START" on the phone app, then run on laptop (pure stdlib python3 works):
python3 run_phone_live.py --transport ws --act replay --allow-name "Galaxy S21" --token demo123 --seed 1000
```

### Run Without Phone (Deterministic Software Emulator)
```bash
python3 run_phone_live.py --transport emulator --act replay --seed 1000 --fast
python3 run_phone_live.py --transport emulator --act unauth_off --seed 1000 --fast
python3 run_phone_live.py --transport emulator --act unauth_on --seed 1000 --fast
```

---

## 5. On-Device Checklist (Checkpoint 2 — Samsung Galaxy S21)

Fill this out after running `make app` and `make app-install`:

```text
[ ] `make app` compiles `android_app/app/build/outputs/apk/debug/app-debug.apk` cleanly
[ ] `adb devices` shows S21 authorized and `make app-install` succeeds
[ ] App launches, stays awake (screen does not dim/sleep), asks for Android 12+ Nearby Devices permissions
[ ] Live RAW Accelerometer, Gyroscope, Rotation (Az/Pi/Ro), and Magnetometer tiles update smoothly
[ ] BLE advertising starts; header displays BLE Name (and `GAME_ROTATION_VECTOR` or `ROTATION_VECTOR`)
[ ] Laptop bridge connects over BLE using `--allow-name "<BLE Name>" --token demo123` (no MAC required)
[ ] Rotating/reconnecting BLE (new Android RPA MAC) still connects cleanly via SERVICE_UUID + Name + Token
[ ] Non-allowlisted nearby devices are ignored; wrong `--token` shows "ALLOWLIST / TOKEN REJECTED" on phone
[ ] MTU negotiates >= 247 (shown in header `MTU: 247` or `517`); sensor stream rate is steady (~25 Hz)
[ ] Pressing ARM calibrates neutral pose; tilting forward/left/right and turning yaw drives the virtual UAV
[ ] DISPLAY frames update the phone (~10 Hz): PERCEIVED tiles, [SIMULATED] GNSS, rotating arrow, instruction text
[ ] Act 1 (replay): early left bank is recorded; when replay fires, RAW and PERCEIVED diverge & banner shows `perceived(t) = raw(t - delta), delta = ... s`
[ ] Act 2 (unauth_off): banner shows `forged setpoint accepted`, PERCEIVED cmd flips to forged velocity/tilt, UAV diverts safely
[ ] Act 2 (unauth_on): banner shows `FORGED CMD REJECTED (auth=ON)`, PERCEIVED cmd matches genuine phone tilt
[ ] Unplug/stop test: stopping app or turning off transport triggers CONTINGENCY_HOVER (2 s) -> CONTINGENCY_RTH (5 s) cleanly without crashing laptop
[ ] USB backup transport (`make usb-reverse` + phone `USB WS` mode + `--transport ws`) works end-to-end
```

---

## 6. Troubleshooting (BlueZ Cache, Android 12+ Permissions, MTU, USB)

### 1. BlueZ GATT Cache & Stale Service Discovery (Linux / Arch / Omarchy)
BlueZ caches GATT attribute tables aggressively per address and can sometimes keep stale characteristics or fail to see a newly advertised service:
- Verify the adapter is powered and BlueZ is healthy:
  ```bash
  bluetoothctl show
  bluetoothctl power on
  ```
- If `bleak` connects once and then fails with `Characteristic ... not found` or `org.bluez.Error.Failed` after reinstalling the APK:
  1. Toggle **BLE -> USB WS -> BLE** (or force-stop & reopen the phone app) so Android rotates its RPA and restarts the GATT server.
  2. Remove cached device entries in BlueZ:
     ```bash
     bluetoothctl devices
     bluetoothctl remove <OLD_MAC>
     ```
  3. If BlueZ itself gets wedged after repeated GATT server restarts, restart the BlueZ daemon (`sudo systemctl restart bluetooth` — run manually when needed).
- **Name mismatch:** Android's `scanResponse` advertises the phone's **system Bluetooth name** (shown right next to `BLE Name:` in the app header). Always pass that exact string to `--allow-name "..."` (case-insensitive, spaces preserved in quotes).

### 2. Android 12+ (One UI / Samsung S21) Permissions & Background Throttling
- **Permissions denied or silent advertising failure (`code=1` / `code=3`):**
  - Go to **Settings -> Apps -> AERIS Phone UAV [SIM] -> Permissions -> Nearby devices -> Allow**.
  - Make sure Bluetooth is turned **ON** in Quick Settings.
  - Note: Location permission is intentionally **NOT** requested or required (`minSdk 26`, Android 12+ uses `BLUETOOTH_ADVERTISE` + `BLUETOOTH_CONNECT`).
- **Samsung One UI battery throttling:** Keep the app in the foreground (the app sets `FLAG_KEEP_SCREEN_ON` automatically). If sensors pause when dim, set **Settings -> Apps -> AERIS Phone UAV [SIM] -> Battery -> Unrestricted**.
- **Duplicate/stale BLE advertiser:** If you get `BLE Advertise failed (code=3)` (`ADVERTISE_FAILED_ALREADY_STARTED`), tap **START** or restart the app cleanly.

### 3. BLE MTU Negotiation & Automatic Chunking Fallback
- **Expected:** Linux BlueZ + Samsung S21 typically negotiate **MTU 247–517** automatically on connect (`MTU: 247` or `517` shown in the app header). At MTU >= 104, every `SENSOR_SAMPLE` (71 B) and `DISPLAY_FRAME` (101 B) fits in a **single** ATT packet with zero chunking overhead.
- **If MTU stays at 23:** Both `BleGattServerTransport.kt` (`onMtuChanged`) and `ble_transport.py` (`FrameChunker` / `FrameReassembler`) automatically chunk frames into 20-byte ATT payloads (`0xAE 0xCF` header). Throughput is still functional (~10–15 Hz), though slightly higher latency. Reconnecting or keeping the S21 within 2–3 m usually restores MTU 247+.
- **If BLE congestion occurs on stage:** Flip immediately to the **USB WebSocket backup** (`make usb-reverse`, tap **USB WS -> START**, run `--transport ws`) — same binary protocol, zero radio contention, sub-millisecond latency.

### 4. USB `adb` & `adb reverse` Checks
- If `adb devices` shows `unauthorized`: unlock the S21 screen and accept **"Allow USB debugging"** (check *Always allow from this computer*).
- If `adb devices` shows nothing: switch USB mode to **Transferring files (MTP)** and use a data-capable USB-C cable (some charging-only cables lack data pins).
- Verify forwarding is active before starting `--transport ws`:
  ```bash
  make usb-reverse
  # Expected output: UsbFfs tcp:8766 tcp:8766
  ```
- Note: unplugging and re-plugging the USB cable clears `adb reverse`; re-run `make usb-reverse` after reconnecting.

---

## 7. Stage Demo Script (~3 Minutes Live on Projector)

Launch the 3D WebGL 2 Flight Studio linked to the Samsung S21 (`http://127.0.0.1:8765`), open **AERIS** on the S21, and toggle **Light** mode if presenting under bright classroom lights (matches the Web UI):

| Time | Act / Action | What Presenter Does | What Audience Sees (Phone + 3D Web UI) |
|---|---|---|---|
| `0:00–0:20` | **Setup & Standby** | Hold S21 comfortably; rotate phone left/right before arming. | Top badge shows `● BLE · 517B`; HSI compass arrow smoothly tracks the refinery while flight clock stays paused at `0.0 s`. |
| `0:20–1:15` | **Act 1 · Replay** | Tap **Arm Flight** → bank **LEFT** until the blue progress bar reaches `3.5 / 3.5 s` → level and tilt **FORWARD** toward the arrow past `210 m`, and keep holding **FORWARD**. | Card flips amber (`SIMULATED REPLAY LIVE`, `perceived(t) = raw(t - delta)`). Green **HAND** dot stays UP while amber **UAV** ring snaps LEFT; 3D UAV banks safely left while the holographic ghost drone continues forward (`STALE_MESSAGE`, `DIVERTED · SAFE`). |
| `1:15–2:05` | **Act 2a · Auth OFF** | Click **Act 2 · Auth OFF** in the Web UI → tap **Arm Flight** → tilt **FORWARD** past `210 m`. | Card flips red (`CONTROLS HIJACKED · AUTH OFF`), red **UAV** ring pulls away from green **HAND** dot, and 3D UAV diverts cleanly to open airspace (`UNAUTH_CMD_ACCEPTED`, `DIVERTED · SAFE`). |
| `2:05–2:55` | **Act 2b · Auth ON** | Click **Act 2 · Auth ON** in the Web UI → tap **Arm Flight** → tilt **FORWARD** past `210 m` into the refinery. | Card flips emerald (`FORGED CMD BLOCKED · AUTH ON`), ring stays locked on green **HAND** dot, and the UAV obeys the pilot (`UNAUTH_CMD_REJECTED`, `COMPLETED · SAFE`). |
| `2:55–3:10` | **Safety / Unplug** | Optional: tap **Link** → switch transport or close app mid-flight. | Virtual UAV enters AERIS's native `CONTINGENCY_HOVER` (2 s) → `CONTINGENCY_RTH` (5 s) without crashing. |

Architecture and per-act Mermaid flowcharts are included in [docs/diagrams.md](diagrams.md) (§6, §6a, §6b).

---

## 8. Milestone Roadmap (Complete)

- **B0 (Done):** Feasibility audit, protocol sizing, non-invasive AERIS design, `docs/bonus_phone.md`.
- **B1 (Done):** Headless core (`protocol`, `allowlist`, `transports/{ble,ws,emulator}`, `channel`, `pilot`, `demo_scenario`, `showcase`, `runner`, `run_phone_live.py`) + unit, AST separation, determinism & E2E emulator tests.
- **B2 (Done):** Native Kotlin Android app (`android_app/`, plain Views, AGP 8.5.2, compileSdk 34, minSdk 26, Gradle 8.7 wrapper, BLE GATT server + USB WS client) + `Makefile` + on-device checklist & troubleshooting.
- **B3 (Done):** Samsung Galaxy S21 on-device fixes (ARM burst merge + 200 ms hold, standby clock, action-driven recording & proximity attack triggers, live phone-heading HSI arrow, gravity-aligned handheld tilt math).
- **B4 (Done):** Live 3D WebGL 2 Web UI bridge (`web_bridge.py`, `run_gui.py --phone-transport`, holographic hand-intended ghost drone, Phone HIL panel + 1-click Act switcher) + upgraded Android instrument UI (`TiltCompareView`, HSI `CompassArrowView`, 4-step hairline track, recording progress bar, instant Light/Dark mode toggle).
- **B5 (Done):** Complete stage demo script, Mermaid architecture & per-act flowcharts (`docs/diagrams.md` §6), report limitations paragraph (`docs/technical_report.md` §8), and `README.md` commands.
