# Cyberattack-Based Anti-Drone System (CCY4301)

> **SIMULATION ONLY — OFFLINE SYNTHETIC CPS MODEL.**  
> No real UAVs, third-party infrastructure, radio hardware, SDRs, GNSS signals, or network-attack interfaces are used or authorized.

Offline closed-loop cyber-physical simulation and 3-tab interactive 3D dashboard built for **CCY4301: Cyber Physical Systems Security (Fall 2026 — AAST, Smart Village, Dr. Ashraf Samy)** according to [Project_Anti-Drone_CCY4301.md](Project_Anti-Drone_CCY4301.md).

---

## 1. Setup & Requirements
- **Python 3.10+** (tested on Python 3.14.4) — **zero external pip packages required** (100% Python standard library + offline WebGL 2.0 / HTML5 / JS).
- **Physics & 3D Stack:** Self-contained **6-DoF Newton–Euler Rigid-Body Quadrotor** (`anti_drone/physics.py`, 4-motor Quad-X mixer with ESC spin-up lag + cascaded PID + IMU/GNSS complementary estimator) paired with a custom **WebGL 2.0 3D Alpine-Coastal Industrial Environment** (`viewport3d.js`: FBM rock/snow mountains, animated Fresnel water & surf foam, 3D conifer forest, winding mountain road, industrial facility structures, shrouded 4-duct quadrotor with purple ribbon trail & spoofed ghost drone, plus an interactive 2D Topographic & Geofence Tactical Map).

---

## 2. Quick Start Commands

### Run the 3-Tab Offline 3D GUI
```powershell
python run_gui.py --port 8765
```
Open `http://127.0.0.1:8765` (auto-opens by default). Includes:
- **Tab 1 — UAV Control & Simulation:** Interactive 3D viewport (orbit/pan/zoom, chase/FPV/top-down cameras, industrial buildings, red Inner Protected Zone `100×100 m`, cyan Outer Safety Envelope `300×300 m`, click-to-place waypoints, manual `WASD`/gamepad controls, live `e(k)`).
- **Tab 2 — Counter-UAV Cyber-Effect Dashboard:** Defensive effect controller, authorization/safety gate (`Authorize & Arm` / `Launch` / `Stop`), dual-phase timeline, `e(k)` & link health charts, inconsistency alerts, separated protected-zone vs. safety-envelope indicators, and event log.
- **Tab 3 — Evaluation & Logs:** Batch fixed-seed Monte Carlo evaluation, PDF §8 metrics table, 2×2 confusion matrix, run history, and CSV/JSON/SVG exports.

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

---

## 3. Repository Layout
- `anti_drone/config.py` — configurable scenario, site geometry, safety limits, and attack parameters.
- `anti_drone/models.py` — vector math, telemetry snapshots, command packets, alerts, events, trial summaries.
- `anti_drone/physics.py` — `SimulationBackend` ABC, `DeterministicUAVBackend`, and optional `AirSimAdapter`.
- `anti_drone/attacks.py` — closed-loop `CyberattackEffectSimulator` (GNSS spoofing, Comms DoS, Replay, Unauthorized Command).
- `anti_drone/controller.py` — `UAVNavigationAndGuidance` (estimator input, C2 guidance, hover/RTH contingency, command auth check).
- `anti_drone/monitoring.py` — `MonitoringModule` (`e(k)`, link health, message freshness, inconsistency alerts).
- `anti_drone/decision.py` — `CounterUAVDecisionModule` (PDF §7 pre-intervention gate & PDF §6 post-intervention assessment).
- `anti_drone/safety.py` — `SafetyAndEvaluationModule` (protected zone vs. safety envelope + metric aggregation & confusion matrix).
- `anti_drone/simulation.py` — `SimulationEngine` closed-loop orchestrator.
- `anti_drone/charts.py` & `anti_drone/experiments.py` — SVG plot generator & fixed-seed Monte Carlo suite.
- `anti_drone/web/` — local `ThreadingHTTPServer` + offline 3-tab 3D frontend.
- `docs/diagrams.md` — Mermaid architecture block diagram and per-attack flowcharts.
