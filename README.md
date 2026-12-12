# AERIS - New York I-95 Counter-UAV Flight Lab (CCY4301)

**SIMULATION ONLY.** All flights, cyber effects, and measurements are synthetic.
No real UAV, GNSS signal, radio link, or third-party system is attacked.

AERIS is an offline New York I-95 3D drone simulator with five workspaces:
Flight Studio, Attack Lab, Live Monitor, Results, and Lab & Settings.
The existing bundled New York PBR scene and drone assets are used by default.
The flight scene, tracking map, collision model, RF/GNSS propagation, and numerical experiments share
the New York ENU origin and safety profile.

## Realistic Cyber-Physical Simulation Architecture

AERIS models a full closed-loop UAV CPS with **strict isolation** between cyber-effect injection and onboard avionics (`controller.py` and `estimator.py` have zero references to `attacks.py`):

- **Onboard physical sensors & Joseph-form EKF (`sensors.py`, `estimator.py`):** 6-axis MEMS IMU with drifting bias, unspoofable atmospheric barometer, magnetometer, and 5 Hz GNSS receiver with 3D New York building urban-canyon/overpass occlusion (`HDOP`, `VDOP`, `4–12` satellites). Fused via a 3-state per-axis Joseph-form EKF, acceleration-compensated Mahony PI attitude filter with online gyro-bias estimation, chi-square (`NIS`) innovation gating, barometer-anchored altitude, and 2.0 s PX4-style persistent-lock GNSS reset.
- **2.45 GHz RF propagation & link budgets (`rf_channel.py`):** Friis free-space path loss plus 3D New York building NLOS shadowing (`12 dB/building`, `30 dB` cap), separate hostile GCS C2 uplink (`23 dBm`), Defender C-UAS emitter (`36 dBm`), logistic J/S jamming efficiency, RF capture arbitration, and separate UAV Remote-ID downlink (`20 dBm`).
- **6-DoF aerodynamics, 4S LiPo battery & crash physics (`physics.py`):** Quadratic drag, anti-windup PI wind-disturbance rejection running on EKF estimates, 4S LiPo discharge/voltage sag (`16.8 V → 13.2 V`), cubic rotor power draw, automatic `LOW_BATTERY_RTH` at `<= 20%` SoC, and high-speed structural `CRASH_IMPACT` (`>= 6.0 m/s`).
- **Defender C-UAS Radar/EO-IR & Remote-ID tracker (`tracker.py`):** Site-mounted alpha-beta tracker (`LOCKED` / `DEGRADED` / `COASTING` under NY 3D building LOS occlusion) plus RF-dependent Remote-ID reception, replacing omniscient ground truth in monitoring and decision modules.
- **Scientific Telemetry UI:** Live readouts for EKF lock/NIS/satellites, C2 SNR/NLOS/J/S, 4S LiPo SoC/voltage/watts, and Defender Radar/Remote-ID status.

## Windows quick start

1. Download the complete repository using **Code > Download ZIP** and extract it.
2. Double-click **Start-Anti-Drone.cmd** in the extracted folder.
3. Use the browser address printed after **Simulator ready**. Keep the launcher open.
4. Choose a clear launch point, then click **Start Manual Flight**.

Windows 10/11, PowerShell, and a current WebGL 2 browser are required. The complete
download includes verified official Python 3.13.17 portable packages for x64, x86,
and ARM64. No pip packages, administrator access, or network download are needed
for normal startup. Installed Python 3.10+ is reused when available; otherwise the
runtime is extracted into `.runtime/`. Extract the entire ZIP into a writable
folder. A custom distribution that omits runtime packages needs installed Python
or a first-time download from python.org. See [runtime licenses](runtime-packages/README.md).

## macOS and Linux

Extract the ZIP, open a terminal in the folder containing `run_gui.py`, and use
Python 3.10 or later with a WebGL 2 browser. The simulator uses the Python
standard library and the bundled scene files.

```sh
python3 run_gui.py --port 0
```

Keep the terminal open and use the local URL printed after **Simulator ready**.
Press Ctrl+C in the terminal to stop the server.

## Command-line startup

```text
python run_gui.py --port 8765
```

New York I-95 is the only supported world. Port `0` selects an available port.
Startup is paused, manual-first, and has no selected launch position. Coordinates
can be entered in ENU metres or geographic latitude/longitude. The operator
explicitly starts manual flight or selects **Run guided imagery mission**.

Keyboard: W/A/S/D, Q/E, Space/Shift. Browser gamepad input supports Mode 2 and
Classic mappings; physical controller compatibility must be checked on the demo
machine. Diagnostic trails, geofences, and reported-position overlays are optional.

### Synchronized minimap

The compact map beside the 3D scene defaults to north-up 2D. Its heading arrow,
coordinates, altitude, speed, and recent path use the same simulated reference
position as the drone in 3D. Clicking either the 2D minimap or the 3D Flight Scene
resolves the true 3D street/building mesh surface height so launch points always
spawn cleanly above street level. Panning releases camera follow; **Follow UAV** resumes
it. **Expand** opens a larger map; **Close map** or Escape restores the compact view.
An optional 3D tracking view remains available.

**Street map · online** explicitly enables OpenStreetMap street tiles with visible
attribution; disabling it restores the bundled offline scene map. Tile failure
also restores offline geometry. Normal startup makes no tile requests. There is
no tile prefetch or bulk/offline tile download feature. The simulator's assigned
New York origin is shared consistently, but the artistic 3D scene is not a surveyed
georeferenced model. Street alignment is approximate; this is simulated position,
not a physical drone's GPS fix. Street tiles do not drive physics or collision.

## Synthetic effects and decision workflow

The host Attack Lab has a guided workbench: **choose one of four effects ->
configure -> Arm -> Apply -> Stop**. Available effects are GPS spoofing,
communication loss/DoS, replay, and unauthorized command. Editing parameters
invalidates prior arming. Effects modify the simulated information/control path;
they do not teleport the physical drone. Friendly-target and active-safety checks
gate intervention. Command authentication is a Boolean acceptance/rejection model,
not a cryptographic implementation.

Live Monitor records telemetry, the intervention timeline, alerts, and event logs.
In live interactive sessions (Guided or Manual), the drone recovers cleanly once
a finite attack finishes and can accumulate the 5-second airborne imagery exposure
even after multi-attack flights exceeding 120 s (the 120 s mission deadline applies
strictly to automated benchmark evaluations).
**Defender success** means the unauthorized mission was prevented AND no physical
safety breach occurred. A disruption with a safety breach is not safe success.

## Black-box forensic session logging

Every simulator session automatically writes two synchronized files under
`results/logs/` (ignored by Git; automatically pruned to the 20 most recent sessions):

- `session_<UTC>_<id>.log` — Human-readable chronological trace capturing session
  configuration, every operator/API action (with pairing keys redacted), every
  event/alert, every flight-mode/attack/gate/EKF/RF/radar/crash/safety transition,
  1 Hz telemetry summaries, and exact final stop reason.
- `session_<UTC>_<id>.jsonl` — Machine-readable every-tick JSON Lines black-box
  stream containing full physics, raw sensors, EKF, RF link budgets, C2 packets,
  attack state, tracker, monitoring, safety, and decision snapshots.

Download the active session files directly from **03 Live Monitor** or via
`GET /api/export/log` and `GET /api/export/blackbox.jsonl`.

## Reproduce the measured New York benchmark

```text
python run_experiments.py --trials 30 --seed 1000 --out results
python scripts/sync_evidence.py
python scripts/sync_evidence.py --check --reproduce
```

The benchmark uses 30 trials for each of six conditions: baseline, benign-noisy
control, and the four effects. Results are written to `results/summary.json`,
`results/trials.csv`, and four labeled SVG charts. The Results workspace shows
the benchmark world/seed, completion/disruption/safety rates, confusion matrix,
route offset, and distinct effect-to-detection and detection-to-decision delays.
The route ends above a fenced refinery integrated into the original New York city mesh. The complete Simutrans model and its license are documented in the [refinery asset notes](docs/REFINERY.md). An uninterrupted five-second exposure at the airborne objective records a simulated photograph. With Flight Studio open, a completed exposure automatically saves a 1280 × 800 simulated camera PNG in `results/mission-photos/`. Open **Mission photographs** beneath the 3D view to display or download it. A prevented exposure produces no camera image. The defender aims to prevent collection while preserving flight safety. The rule-based decision module uses a 0.30-second simulated confirmation delay (`decision_confirm_delay_s = 0.30 s`) between first verified inconsistency and recorded defensive decision — this is simulation time, not a measurement of CPU or network latency.
Missing decisions/observations are null, not invented zeroes.

[View a sample mission comparison](results/mission-demo/mission-comparison.png).
The gallery starts empty on a fresh download. Each installation keeps its own
captures in `results/mission-photos/`.

## Optional paired classroom device

Use **Start-Paired-Lab.cmd** or `python run_gui.py --lan --port 8765`. On the host,
open **Lab & Settings > Pair another device**. A teammate on the same private LAN
opens the displayed `/lab.html` URL and uses the 15-minute pairing key. The paired
device is limited to the three core synthetic effects (GPS, DoS, replay), with
automatic safety stop enforced. No firewall rules are changed automatically.
See [paired lab setup](docs/LAB_CONNECTION.md). Physical two-device networking
requires a check on the actual classroom LAN.

## Verification

```text
python -B -m unittest discover -s tests -v
python -B scripts/smoke_windows_launcher.py
python -B scripts/sync_evidence.py --check --reproduce
node --test tests/test_minimap.cjs
```

CI checks Windows/Linux on Python 3.10 and 3.13, source/report consistency, and
the Windows launcher with no Python on PATH, cached runtime, paired mode, and an
installed interpreter. The launcher check verifies the New York profile and assets.
Node.js is needed only for the optional frontend test command, not to run AERIS.

## Documentation and modeling limits

- [Engineering changelog & realism report](docs/ENGINEERING_CHANGELOG_AND_REALISM_REPORT.md): complete breakdown of Phases 1–3 physics/RF/EKF/tracker/logger upgrades, authentic attack mechanics, and every diagnosed bug & fix.
- [Technical report](docs/technical_report.md): architecture, assumptions, generated measurements, and limitations.
- [Requirements mapping](docs/REQUIREMENTS.md), [architecture and attack flowcharts](docs/diagrams.md).
- [New York geography and attribution](docs/GEOGRAPHY.md), [demo outline](docs/presentation_and_demo.md).
- [Technical validation](docs/VALIDATION.md). Team identities/contributions and presentation delivery remain team-owned.
- [Bonus Phone-as-UAV BLE/USB HIL guide](docs/bonus_phone.md): Samsung Android companion app (Dark/Light instrument UI), live 3D Web UI link, compliance tests, stage script, and troubleshooting.

### Bonus: Phone-as-UAV Hardware-in-the-Loop Demo (`[SIMULATED]`)

```bash
# Build and install the Android companion app onto a USB-debugging phone:
make app && make app-install

# Launch the 3D WebGL 2 Flight Studio linked live to the phone over BLE (allowlisted by Service UUID + Name + Token):
uv run --with bleak python run_gui.py --port 8765 \
  --phone-transport ble --phone-act replay --phone-allow-name "Mustafa's S21" --phone-token demo123

# Or run the wired USB WebSocket backup (zero extra Python deps):
make usb-reverse
python3 run_gui.py --port 8765 \
  --phone-transport ws --phone-act replay --phone-allow-name "Mustafa's S21" --phone-token demo123

# Or rehearse without a phone using the deterministic software emulator:
python3 run_gui.py --port 8765 --phone-transport emulator --phone-act replay
```

The 3D scene is an educational asset, not a surveyed aviation map. Collision checks
use footprint prisms and elevated-span heights derived from the mesh (with high-speed
`>= 6.0 m/s` structural crash cutoff); they are not full triangle-level structural
FEM/aerodynamics. All results are synthetic and model-specific.
