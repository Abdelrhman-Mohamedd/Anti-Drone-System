# AERIS - Port Said Flight Lab (CCY4301)

> **SIMULATION ONLY — OFFLINE SYNTHETIC CPS MODEL.**  
> All flight data and effects are synthetic. The paired-device lab controls only this simulator; it provides no real UAV, GNSS, radio or third-party attack capability.

Offline closed-loop cyber-physical simulation and 5-workspace interactive 3D ground control station built for **CCY4301: Cyber Physical Systems Security (Fall 2026 — AAST, Smart Village, Dr. Ashraf Samy)** according to [Project_Anti-Drone_CCY4301.md](Project_Anti-Drone_CCY4301.md).

---

## 1. Setup & Requirements
- **Python 3.10+** (tested on Python 3.12.14) — **zero external pip packages required** (100% Python standard library + local WebGL 2.0 / HTML5 / JS + bundled MapLibre GL JS 6.20.0).
- **Physics and geography:** 6-DoF quadrotor dynamics with cascaded PID guidance, 4-motor spin-up response, turbulent wind, and a shared offline Port Said world (`31.265° N, 32.302° E` ENU origin). The main 3D flight scene and simultaneous 3D tracking map share 711 OSM building footprints, 530 road segments, coastal water, and exact East/North/Up ↔ Lat/Lon coordinate conversions. Physical contact, start-location validation (`≥ 2.0 m` clearance), and safety checks use the same visible building polygons. Diagnostic overlays (trails, geofences, and reported ghost position) are **OFF by default**.

---

## 2. Quick Start Commands

### Windows double-click launcher

Download the complete repository using **Code > Download ZIP**, extract it, then
double-click **Start-Anti-Drone.cmd** inside the extracted folder. Keep its console
open while using the simulator. Press **Ctrl+C** in that console to stop it.

The launcher uses an available local port and opens the browser after an HTTP
readiness check succeeds. Use the URL printed as **Simulator ready** if you need
to open the page again. The port can change between launches.

It looks for Python 3.10+ on your machine. If Python is missing, the first launch
extracts the included official portable Python 3.13.17 package and verifies its
SHA-256 checksum before use. The complete GitHub ZIP includes packages for
Windows x64, x86, and ARM64, so no Python installation, pip installation, admin
access, or Internet download is needed. The extracted runtime stays in `.runtime`
inside the project and is reused on later launches. Windows 10/11 with PowerShell
and a current WebGL 2 capable browser is required.

Extract the **entire ZIP** before running the launcher; do not open the CMD file
from inside a ZIP viewer. The full download is about 35 MB because it includes
the three official Python runtime packages. A custom distribution that omits
these packages will need installed Python or a first-time download from python.org.

If setup fails, the console stays open with the error. Copy that message when
asking for help. Extract the whole ZIP into a writable folder before launching.
The command-line entry points below remain available on other platforms.

### Run the 5-Workspace Offline 3D GUI

```powershell
python run_gui.py --port 8765
```
Open `http://127.0.0.1:8765` (auto-opens by default).

AERIS boots in **manual-first paused standby** with no automatic route running on startup:
1. Choose a starting location in **01 Flight Studio** by clicking the 3D tracking map, entering Local ENU metres or Lat/Lon coordinates, or clicking an optional Port Said quick-fill spot (which only previews and validates clearance against bundled OSM and training-enclosure buildings).
2. Click **Start Manual Flight** to fly freely with keyboard (`W/A/S/D`, `Q/E`, `Space/Shift`) or gamepad — or click **Run guided baseline route** to opt into the reproducible CCY4301 course route.

The interface is organized into **five single-purpose workspaces**:

- **01 Flight Studio:** WebGL 2.0 Port Said 3D flight scene (`Chase`, `Inspect`, `FPV`, `Orbit`, `Free`, `Top` cameras) alongside an always-visible 3D tracking map, explicit start-location picker and launch dock, Flight at a Glance + expandable Scientific Telemetry (both ENU and Lat/Lon), live keyboard and dual-stick gamepad telemetry, and a View Options menu (trails/route, geofence boundaries, reported ghost position, mouse steering, and click-3D waypoints — all OFF by default).
- **02 Attack Lab (Attacks Only):** Compact Live Flight Impact Strip and four self-contained synthetic experiment cards in a 2×2 deck (**GPS Spoofing**, **Communication Loss / DoS**, **Replay Attack**, and **Unauthorized Command** with live `target_requires_auth` toggle). Each card provides presets, core controls, expandable Advanced parameters (`spoof_bias_z`, `spoof_mode`, `spoof_ramp_s`, `dos_drop_rate`, `dos_latency_s`, `auto_safety_abort`), truthful `Inactive` / `Armed` / `Active` / `Blocked` status badges, and strict `configure → 1. Arm → 2. Apply → Stop` gating. Selecting presets or editing parameters never launches an effect and invalidates any previous arming.
- **03 Live Monitor:** 6-step dual-phase intervention timeline (`Threat ID → Auth/Safety Check → Attack Start → Effect Observed → Decision → Final Outcome`), separated **Inner Protected Zone** (`100×100 m` security perimeter) vs. **Outer Physical Safety Envelope** (`300×300 m`, `2–60 m` altitude, `≥ 2 m` clearance) indicators, live 2D route comparison + `e(k)` + link health/loss plots, system/gate readouts, inconsistency alerts, and chronological streaming event log.
- **04 Results:** Fixed-seed Monte Carlo evaluation distinguishing **Mission Completed**, **Mission Disrupted (total)**, **Safe Disruption** (defender success = unauthorized mission prevented AND zero safety breaches), and **Safety Breach** (tracked independently), plus the full scientific comparison table (`C/I/D/L` outcomes), 2×2 detection confusion matrix, generated SVG plots, Run History, and Telemetry CSV / State JSON exports.
- **05 Lab & Settings:** Paired second-device classroom lab controls, reproducible CCY4301 scripted benchmark presets (including playback speed, seed, and course waypoint reset), OpenStreetMap attribution (ODbL 1.0), and world/scientific modeling limits.

A built-in offline **Field Guide & Manual** is available at `/help.html`.

#### Gamepad & Paired Second-Device Lab
- **Gamepad:** A USB/Bluetooth controller can be enabled explicitly in **01 Flight Studio**. Drone Mode 2 maps the left stick to climb/turn and the right stick to forward/strafe; Classic gamepad mode is also available, with an adjustable dead zone. Losing window focus, disconnecting the controller, or losing the input stream releases the sticks automatically. *Verification limit:* controller input was tested with synthetic browser input; physical USB/Bluetooth controller compatibility still requires checking on the presentation machine.
- **Paired Second-Device Lab:** For a teammate on the same trusted private LAN, launch **Start-Paired-Lab.cmd** or run `python run_gui.py --lan --port 8765`. In **05 Lab & Settings**, click **Pair another device** and share the displayed `/lab.html` URL and 15-minute temporary pairing key. The paired companion can configure, arm, apply, and stop only the three core synthetic effects (`GPS Spoofing`, `Communication Loss / DoS`, `Replay Attack`) with automatic physical safety stop always enabled. No firewall settings are changed automatically. *Verification limit:* paired API and browser workflows were tested on one machine; a separate physical laptop on the classroom Wi-Fi/LAN and firewall policy still require an end-to-end check. See [Lab connection](docs/LAB_CONNECTION.md).

The main WebGL flight scene and 3D tracking map use bundled local geographic data with zero runtime tile servers, API keys, or Internet requests. OpenStreetMap attribution remains visible, 707 of 711 building heights are deterministic estimates, and the 118×118 m virtual research training enclosure replaces six mapped structures. See [Geography](docs/GEOGRAPHY.md).

### Run Reproducible Batch Monte Carlo Experiments & Generate SVG Charts
```powershell
python run_experiments.py --trials 30 --seed 1000 --out results
```
Generates:
- `results/summary.json` (aggregated PDF §8 metrics + confusion matrix + per-trial records)
- `results/trials.csv` (tabular trial dataset)
- `results/charts/trajectory_comparison.svg`
- `results/charts/ek_timeseries.svg`
- `results/charts/outcome_metrics.svg`
- `results/charts/confusion_matrix.svg`

### Run Unit & Integration Tests
```powershell
python -m unittest discover -s tests -v
```

To verify the Windows launchers from a fresh folder with no Python on its PATH:

```powershell
python scripts/smoke_windows_launcher.py
```

This check exercises a path containing spaces, the bundled-runtime first launch,
cached repeat launch, paired-lab launch, and reuse of an existing Python. It
checks that startup remains paused until a location and flight mode are chosen.
GitHub Actions runs the test suite on Windows and Linux with Python 3.10/3.13,
and runs the clean-download launcher check on Windows.

---

## 3. Repository Layout
- `anti_drone/config.py` — configurable scenario, site geometry, safety limits, and attack parameters.
- `anti_drone/models.py` — vector math, telemetry snapshots, command packets, alerts, events, trial summaries.
- `anti_drone/geography.py` — shared Port Said ENU ↔ WGS84 projection, bundled OSM world loader, and polygon footprint distance.
- `anti_drone/physics.py` — `SimulationBackend` ABC, `RigidBody6DoFUAVBackend` (`DeterministicUAVBackend` alias), and collision resolution.
- `anti_drone/attacks.py` — closed-loop `CyberattackEffectSimulator` (GNSS spoofing, Comms DoS, Replay, Unauthorized Command).
- `anti_drone/controller.py` — `UAVNavigationAndGuidance` (estimator input, manual pilot & autonomous C2 guidance, hover/RTH contingency, command auth check).
- `anti_drone/monitoring.py` — `MonitoringModule` (`e(k)`, link health, message freshness, inconsistency alerts).
- `anti_drone/decision.py` — `CounterUAVDecisionModule` (PDF §7 pre-intervention gate & PDF §6 post-intervention assessment).
- `anti_drone/safety.py` — `SafetyAndEvaluationModule` (protected zone vs. safety envelope + metric aggregation & confusion matrix).
- `anti_drone/simulation.py` — `SimulationEngine` closed-loop orchestrator.
- `anti_drone/charts.py` & `anti_drone/experiments.py` — SVG plot generator & fixed-seed Monte Carlo suite.
- `anti_drone/web/` — local `ThreadingHTTPServer` + offline 5-workspace 3D frontend (`index.html`, `app.js`, `viewport3d.js`, `map3d.js`), paired companion (`lab.html`, `lab.js`), and offline field guide (`help.html`).
- `docs/technical_report.md` — final CCY4301 Technical Report (background, scenario, 5-module CPS architecture, threat model, 180-trial simulated findings, safety & limitations).
- `docs/diagrams.md` — Mermaid system architecture, 5-workspace GUI/paired-lab integration diagram, and per-attack flowcharts.
- `docs/presentation_and_demo.md` — 12-slide presentation outline and rehearsed 10–15 minute live demo script (PDF §11 flow).
- `docs/individual_contributions.md` — individual contribution statement template (≤ 8 students).
- `docs/REQUIREMENTS.md`, `docs/GEOGRAPHY.md`, `docs/LAB_CONNECTION.md` — course traceability, geographic reconstruction notes, and paired-lab contract.
