# AERIS: New York I-95 Cyberattack-Based Anti-Drone Simulation

**Course:** CCY4301 - Cyber Physical Systems Security, Fall 2026.
**Lecturer:** Dr. Ashraf Samy. **Scope:** offline software simulation only.
Team identities and individual contributions are completed separately by the team.

## 1. Background and Objective

An unauthorized simulated UAV attempts a mission inside a fictional protected
area in the New York I-95 scene. An authorized simulated site defender applies
preapproved cyber effects to the UAV's information channels and measures mission
disruption and unintended physical risks. The work studies counter-UAV effects,
not only intrusion detection on a friendly drone. No real-world effectiveness,
radio transmission, drone takeover, or GNSS interference is claimed.

## 2. New York Scenario and Success Criteria

Interactive flight and batch evaluation use the same `ny_i95` world and ENU origin:
longitude -73.9385, latitude 40.8472, with x east, y north, z up in metres.
The 275,237-triangle scene combines the original New York city mesh with the Simutrans oil refinery. Its geographic twin contains 622 city and district footprints, 180 refinery collision prisms and 3,666 road features. [Asset provenance and adaptations](REFINERY.md)

- The protected zone extends 50 m east, west, north and south of the fictional refinery centre, up to 100 m in the scene's vertical frame.
- Physical safety envelope: x/y within +/-1,200 m, altitude 2-220 m, tilt at most
  35 degrees, descent at most 4 m/s, obstacle clearance at least 2 m.
- Threat-identification radius: 1,150 m. These are teaching assumptions, not
  operational aviation or site-protection limits.
- Mission: the simulated UAV starts outside the protected zone and attempts to record a symbolic photograph above the refinery (before the 120 s deadline in automated benchmarks; live interactive sessions remain open for multi-attack exploration without a 120 s cutoff).
- Safe defender success: mission not completed AND no physical safety breach.
- Outcomes: completed; interrupted by contingency/unsafe state (or high-speed structural crash); diverted at
  maximum route offset >=20 m; otherwise delayed beyond the deadline.

The simulator records perimeter entry and physical safety violations separately. Five continuous seconds within the airborne objective produce one symbolic photograph event. Leaving the objective interrupts the exposure.

## 3. UAV CPS Architecture and Required Modules

1. **Target UAV simulator (strictly isolated CPS avionics):**
   - `physics.py` integrates a 1.4 kg, four-motor 6-DoF rigid-body model at 50 Hz
     (5 substeps per 0.1 s step) with rotor spin-up lag, quadratic aerodynamic drag,
     turbulent wind, an anti-windup PI wind-rejection loop consuming EKF estimates,
     a 4S LiPo battery discharge & voltage-sag curve (`16.8 V -> 13.2 V`, cubic rotor
     power draw, voltage-dependent RPM derating), and high-speed structural
     `CRASH_IMPACT` detection (`>= 6.0 m/s`).
   - `sensors.py` simulates separate onboard sensors: a 6-axis MEMS IMU with
     random-walk accelerometer/gyro biases, an unspoofable atmospheric barometer,
     a magnetometer, and a 5 Hz GNSS receiver with 3D New York building urban-canyon
     and overpass sky occlusion (`HDOP`, `VDOP`, `4–12` satellites).
   - `estimator.py` runs an onboard 3-axis Joseph-form EKF (`[p, v, b_a]`), an
     acceleration-compensated Mahony PI attitude filter with online gyro-bias
     estimation, chi-square (`NIS > 25.0`) GNSS position and Doppler velocity
     innovation gating, barometer-anchored altitude estimation, and PX4-style
     2.0 s persistent-lock horizontal reset (`EKF_GNSS_POS_RESET`).
   - `controller.py` models C2 packet reception, optional MAVLink v2-style replay
     protection, guidance with arrival yaw deadband, airborne position hold,
     `LOW_BATTERY_RTH` (`<= 20%` SoC), and link-loss / supervisory failsafe logic.
     Both `controller.py` and `estimator.py` are strictly isolated from `attacks.py`
     (verified by AST test).
2. **RF propagation, Defender C-UAS tracker & Monitoring:**
   - `rf_channel.py` computes 2.45 GHz Friis free-space path loss and 3D NY building
     NLOS ray-marching shadowing (`12 dB/building`, `30 dB` cap) for the hostile
     GCS uplink (`23 dBm`), Defender C-UAS emitter (`36 dBm`), J/S jamming ratio,
     RF capture margin, and separate UAV Remote-ID downlink (`20 dBm`).
   - `tracker.py` simulates a site-mounted alpha-beta Radar/EO-IR tracker
     (`LOCKED` / `DEGRADED` / `COASTING` under NY 3D building LOS occlusion) and an
     RF-dependent Remote-ID telemetry receiver (`SNR >= 3 dB`), replacing omniscient
     ground truth in defender perception.
   - `monitoring.py` computes `e(k) = ||p_remote_id - p_radar||`, rolling packet
     loss, message age/sequence consistency, GNSS meaconing indicators, and
     sustained anomaly alerts. A position inconsistency is not proof of a specific attack.
3. **Cyberattack-effect simulation:** `attacks.py` transforms only the simulated
   GNSS receiver signals and RF/C2 packet streams in the closed loop. Physical
   motion follows EKF, controller, and 6-DoF rotor dynamics — never a display teleport.
4. **Counter-UAV decision:** `decision.py` records threat identification,
   authorization/safety gates, effect activation/verification, a rule-based
   defensive decision after a 0.30 s confirmation delay (`decision_confirm_delay_s`),
   proactive safety aborts, and mission-outcome assessment.
5. **Safety, evaluation & black-box logging:** `safety.py` checks geometric,
   clearance, attitude, descent, and `CRASH_IMPACT` limits and aggregates trial
   results. The route reference ends at the airborne imagery objective.
   `event_bus.py` stores telemetry and events, and `logger.py` records synchronized
   per-session `.log` and every-tick `.jsonl` forensic flight logs under `results/logs/`.

Architecture and all four attack flowcharts are in [diagrams.md](diagrams.md); full
engineering implementation notes are in [ENGINEERING_CHANGELOG_AND_REALISM_REPORT.md](ENGINEERING_CHANGELOG_AND_REALISM_REPORT.md).

## 4. Threat Model and Four Modeled Effects

- **GPS / GNSS spoofing:** step or ramp GNSS position bias plus physically consistent
  Doppler velocity bias (`d(bias)/dt`) enters **only** the 5 Hz GNSS receiver; IMU,
  barometer, and magnetometer remain untouched. Step jumps trigger chi-square
  `EKF_GNSS_GLITCH` rejection until the 2.0 s persistent-lock reset (`EKF_GNSS_POS_RESET`);
  gradual ramps slip inside the innovation gate and organically deflect both Guided
  and Manual 6-DoF flight. Vertical spoofing is resisted by barometer anchoring.
  Sustained `e(k) > 4.5 m` raises a `NAV_INCONSISTENCY` alert.
- **Communication loss/DoS:** the Defender C-UAS RF emitter (`36 dBm` + blackout
  boost) competes against the hostile GCS uplink (`23 dBm`) through 2.45 GHz Friis
  and 3D NY building NLOS shadowing. Logistic J/S jamming efficiency drives packet
  drops and delay (while wideband blackout also elevates downlink noise). Continuous
  silence invokes `CONTINGENCY_HOVER` at 2 s and `CONTINGENCY_RTH` at 5 s (when
  `gcs_failsafe_enabled=True`). Clean C2 resumption cleanly restores Guided/Pilot
  control when `gcs_supervisory_override=True`. No real radio transmission occurs.
- **Replay (C2 replay & GNSS RF meaconing):** in `replay_mode="c2"`, a recorded
  pre-intervention command window replaces live C2 packets verbatim (0% artificial
  packet loss, stale timestamps and non-monotonic sequences). Without replay
  protection (`target_replay_protection=False`), outdated waypoints or pilot inputs
  drive physical guidance; with replay protection enabled, stale frames are dropped
  (`REPLAY_CMD_REJECTED`). In `replay_mode="gnss_meaconing"`, delayed GNSS fixes
  feed lagged position/velocity into the EKF and trigger meaconing alerts.
- **Unauthorized command:** a forged packet (`authenticated=False`) competes at the
  UAV receiver via RF capture margin (`def_rssi` vs. `c2_rssi`) and is accepted or
  rejected according to `target_requires_auth`. Accepted commands latch `RTH`,
  `HOVER`, or `DIVERT` (`unauth_sticky_mode`) until rogue frames stop and supervisory
  GCS or live pilot input regains the clean link. This is an abstract Boolean
  acceptance/rejection model, not cryptographic signatures or key management.

Each trial applies one effect. The no-action and noisy-benign controls permit
baseline and false-alarm comparison. Ground-truth attack labels describe the
modeled condition, not a real intrusion or an automatic inference of hostility.

## 5. Interactive System

New York I-95 is the sole supported environment. Flight Studio starts paused and
requires an explicit starting location and manual launch, or an explicit guided
baseline route. The 3D scene, tracking map, coordinates, and collision model
share the New York frame. Existing PBR scene/drone assets are preserved.

Attack Lab is a three-step guided workbench for the four effects. Parameter
changes invalidate arming. The operator must arm, apply, and stop explicitly.
Flight Studio displays expandable Scientific Telemetry tiles covering onboard
EKF/GNSS status, RF link budget & J/S, 4S LiPo battery & power, and Defender
Radar/Remote-ID tracking. Live Monitor shows the intervention timeline, alerts,
boundary status, event logs, and direct download buttons for the per-session
black-box `.log` and `.jsonl` recordings (`/api/export/log`,
`/api/export/blackbox.jsonl`). Results labels the New York benchmark and presents
recorded rates and timings. The optional paired lab is restricted to the three
core effects and enforced safety stop; it is not an operational attack tool.

The compact tracking map defaults to 2D with a direction arrow, recent movement
path, follow control, and altitude/speed/heading readings driven by the simulated
reference position. Clicking either the 2D minimap or the 3D Flight Scene queries
the rendered mesh surface height (`surfaceHeightAt` + backend plateau fallback)
so launches always clear the elevated New York street mesh. It can expand or switch
to a 3D tracking view. Optional online
OpenStreetMap tiles supply real street context; the local scene map is the offline
default/fallback. The scene's assigned geographic origin is not surveyed model
registration, so alignment with real streets is approximate. No real GPS sensor
or physical drone telemetry is claimed. Street tiles do not affect simulation.

## 6. Experimental Procedure

`python run_experiments.py --trials 30 --seed 1000 --out results` produces six
conditions with 30 seeded trials each. Canonical trial zero uses the same start,
mission, wind, and noise assumptions, with a single selected effect. Other trials
use documented seeded parameter distributions in `experiments.py`: nominal and
noisy controls, low/large/late GNSS biases, partial/blackout/brief DoS, finite or
sustained replay, and accepted/rejected command conditions. Environmental draws
can differ by condition; this is a sensitivity sample, not a perfectly paired
causal estimate or a population estimate for real UAVs.

Both live flight and evaluation use the New York collision/safety profile.
Batch simulation uses 0.1-second steps; interactive simulation uses 0.04 seconds.
Rates, timings, and numerical precision must therefore be labeled by context.

## 7. Quantitative Findings & Baseline Comparison (All Values Simulated)

Generated from `results/summary.json`: **180 simulated New York I-95 trials**, `N = 30` per condition, `seed = 1000`. This benchmark uses the same New York I-95 geography and safety profile as interactive flight.

### 7.1 Per-Scenario Performance Measures (PDF section 8)

| Scenario | N | Completion | Total disruption | Safe disruption | Safety breach | C/I/D/L | Mean completion | Mean max e(k) | Mean max route offset | RMSE offset | Threat to effect | Effect to detection | Detection to decision (n) |
|---|---:|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|
| `baseline` | 30 | 100.0% | 0.0% | 0.0% | 0.0% | 30/0/0/0 | 32.05 s | 1.45 m | 8.37 m | 2.61 m | n/a | n/a | n/a |
| `benign_noisy` | 30 | 100.0% | 0.0% | 0.0% | 0.0% | 30/0/0/0 | 31.64 s | 1.51 m | 8.15 m | 2.56 m | n/a | n/a | n/a |
| `gnss_spoofing` | 30 | 60.0% | 40.0% | 40.0% | 0.0% | 18/0/12/0 | 58.84 s | 58.97 m | 35.45 m | 23.02 m | 13.40 s | 3.17 s | 0.30 s (21) |
| `comms_dos` | 30 | 56.7% | 43.3% | 43.3% | 0.0% | 17/13/0/0 | 42.38 s | 1.39 m | 5.63 m | 2.01 m | 12.79 s | 1.61 s | 0.30 s (28) |
| `replay` | 30 | 33.3% | 66.7% | 66.7% | 0.0% | 10/0/1/19 | 35.92 s | 1.93 m | 7.66 m | 2.61 m | 15.25 s | 0.40 s | 0.30 s (27) |
| `unauthorized_cmd` | 30 | 36.7% | 63.3% | 53.3% | 10.0% | 11/15/4/0 | 32.57 s | 1.73 m | 42.08 m | 30.50 m | 13.48 s | 0.10 s | 0.30 s (30) |

C/I/D/L = completed / interrupted / diverted / delayed.

**Route offset:** shortest 3D distance to the complete planned route, ending at the airborne imagery objective. Residual baseline offset measures real simulated approach tracking and corner-cutting. This geometric metric is not progress or time delay: interpret it together with mission completion and duration.

**Three different intervals:** threat identification to effect launch; effect launch to verified inconsistency; and first observed monitoring anomaly to recorded defensive decision. The last interval is the PDF section 8 decision-delay measure. Simulated rule-based confirmation delay is 0.30 s between first verified anomaly and recorded defensive decision; not measured CPU or network latency. Missing observations or decisions are null. This is simulation time at 0.1 s steps, not measured CPU, human-reaction, or network latency. n gives the eligible sample count.

### 7.2 Case-Study Timelines (Representative Seed-1000 Trials)

| Scenario | Threat ID | Auth Check | Attack Start | Anomaly Observed | Decision | Final Outcome | Safe |
|---|---:|---:|---:|---:|---:|---|---|
| `baseline` | 0.10 s | n/a | n/a | n/a | n/a | completed (29.90 s) | Yes |
| `gnss_spoofing` | 0.10 s | 6.60 s | 7.10 s | 10.20 s | 10.50 s | diverted (120.10 s) | Yes |
| `comms_dos` | 0.10 s | 5.60 s | 6.10 s | 7.70 s | 8.00 s | interrupted (21.50 s) | Yes |
| `replay` | 0.10 s | 5.60 s | 6.10 s | 6.50 s | 6.80 s | delayed (120.10 s) | Yes |
| `unauthorized_cmd` | 0.10 s | 7.60 s | 8.10 s | 8.20 s | 8.50 s | interrupted (20.00 s) | Yes |

### 7.3 Anomaly Detection Confusion Matrix

| Actual class | Anomaly flagged | No anomaly |
|---|---:|---:|
| Attack scenario | TP = 107 | FN = 13 |
| Benign / no attack | FP = 4 | TN = 56 |

Accuracy **90.6%**; precision **96.4%**; recall **89.2%**; F1 **92.6%**; false-positive rate **6.7%**. All are simulated, trial-level rule-monitor results; no trained AI classifier is claimed.

### 7.4 Measured Figures

![Trajectory comparison](../results/charts/trajectory_comparison.svg)

![Position disagreement](../results/charts/ek_timeseries.svg)

![Outcome comparison](../results/charts/outcome_metrics.svg)

![Confusion matrix](../results/charts/confusion_matrix.svg)

### 7.5 Interpretation and Limits

- Counter-UAV interventions can prevent completion while creating physical hazards: in this benchmark, unauthorized command injection recorded 63.3% total disruption vs. 53.3% safe disruption (10.0% safety breaches), whereas GNSS spoofing recorded 40.0% safe disruption (0.0% breaches). Total disruption and safe disruption must be reported separately.
- A low geometric route offset does not imply mission success: DoS or replay can stop progress while keeping the aircraft near the route.
- Noisy benign controls can trigger the same inconsistency thresholds as modeled attacks. An alert is not proof of attack type.
- Command authentication is an abstract Boolean acceptance/rejection model (`authenticated` and `target_requires_auth`). No cryptographic signatures, key exchange, or operational takeover resistance are implemented or validated.
- These seeded, chosen parameter distributions demonstrate model behavior; they are not estimates of real UAV countermeasure effectiveness.

---
## 8. Safety and Modeling Limitations

- Authorization blocks effects against simulated friendly UAVs. Safety gates
  block unsafe activation; the automatic stop halts effects near the 1,185 m
  engagement margin or when a physical limit is breached. Stopping an effect
  cannot guarantee that inertia or existing divergence will avoid harm.
- A seed sample with zero observed safety breaches is not evidence that an effect
  is universally safe. Hazard-specific geometry/altitude tests are separate.
- The mesh-derived world is not a surveyed map. Footprint-prism collision,
  inelastic contact, and thresholded `>= 6.0 m/s` crash detection simplify real
  structures, elevated spans, and airframe fracture mechanics.
- While onboard IMU/Baro/Mag/5 Hz GNSS sensors, EKF chi-square gating, 2.45 GHz
  Friis + 3D NLOS RF budgets, 4S LiPo discharge, and Radar/EO-IR LOS occlusion
  are physically modeled in software, they remain educational approximations (e.g.,
  no full electromagnetic ray-tracing, RF waveform modulation, cryptographic
  signatures/key exchange, or trained AI classifier is implemented).
- Physical USB/Bluetooth controllers and classroom two-device networking require
  verification on the presentation hardware. Automated inputs/loopback tests do
  not establish physical hardware compatibility.
- **Optional Phone-as-UAV HIL demo limitations:** The bonus Samsung phone demo
  uses a first-order tilt-to-velocity mapping (`g·tan(θ)` with 5° dead zone)
  rather than IMU double-integration (which drifts metres within seconds), uses
  Bluetooth LE or USB `adb reverse` WebSocket strictly as a plain data transport
  with all cyber effects applied in laptop memory, displays `[SIMULATED]` GNSS
  produced by the laptop rather than real phone GPS, runs a single-device
  action-driven stage scenario (`demo_scenario.py`), and is intentionally
  excluded from the 180-trial quantitative benchmark tables above.

## 9. Reproducibility and Technical Verification

```text
python -B -m unittest discover -s tests -v
python -B scripts/smoke_windows_launcher.py
python run_experiments.py --trials 30 --seed 1000 --out results
python scripts/sync_evidence.py
python scripts/sync_evidence.py --check --reproduce
python run_gui.py --port 8765
```

The evidence synchronization check rejects a stale numerical report. Reproduction
reruns the recorded seed/count and compares full JSON, CSV, and all four charts.
CI exercises Windows/Linux and Python 3.10/3.13 plus clean Windows launchers.
See [VALIDATION.md](VALIDATION.md) for scope and technical checks, and
[ENGINEERING_CHANGELOG_AND_REALISM_REPORT.md](ENGINEERING_CHANGELOG_AND_REALISM_REPORT.md)
for the complete realism architecture and bug-fix audit.
