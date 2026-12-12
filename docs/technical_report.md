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
- Mission: the simulated UAV starts outside the protected zone and attempts to record a symbolic photograph above the refinery before the 120 s deadline.
- Safe defender success: mission not completed AND no physical safety breach.
- Outcomes: completed; interrupted by contingency/unsafe state; diverted at
  maximum route offset >=20 m; otherwise delayed beyond the deadline.

The simulator records perimeter entry and physical safety violations separately. Five continuous seconds within the airborne objective produce one symbolic photograph event. Leaving the objective interrupts the exposure.

## 3. UAV CPS Architecture and Required Modules

1. **Target UAV simulator:** `physics.py` integrates a 1.4 kg, four-motor 6-DoF
   rigid-body model with rotor response, drag, wind, and cascaded control.
   `controller.py` models sensing, navigation estimation, C2 reception, guidance,
   actuation commands, and airborne position hold. Inertial readings and independent site
   tracking are idealized access to simulation truth; GNSS is a noisy/corruptible
   measurement. Ground truth also supports safety and completion validation.
2. **Monitoring:** `monitoring.py` computes e(k)=||p_reported-p_reference||,
   rolling loss, message age/sequence consistency, and sustained anomaly alerts.
   A position inconsistency is not proof of a specific attack.
3. **Cyberattack-effect simulation:** `attacks.py` transforms simulated navigation
   data and C2 packets in the closed loop. Physical motion follows controller
   and rotor dynamics, not a display-only teleport.
4. **Counter-UAV decision:** `decision.py` records threat identification,
   authorization/safety gates, effect activation/verification, a recorded
   defensive assessment, safety aborts, and mission-outcome assessment.
5. **Safety/evaluation:** `safety.py` checks geometric/operating limits and
   aggregates trial results. The route reference ends at the airborne imagery objective. `event_bus.py` stores telemetry and events.

Architecture and all four attack flowcharts are in [diagrams.md](diagrams.md).

## 4. Threat Model and Four Modeled Effects

- **GPS spoofing:** step/ramp GNSS position bias corrupts the reported estimate.
  Position guidance reacts to the incorrect estimate, producing physical drift
  or disrupted alignment. Sustained e(k)>4.5 m raises an inconsistency alert.
- **Communication loss/DoS:** synthetic packet drops, blackout, or latency reduce
  C2 availability. Continuous silence invokes hover at 2 seconds and return to
  launch at 5 seconds. No radio transmission is performed.
- **Replay:** a recorded pre-intervention command window replaces live C2
  packets. Outdated waypoints or pilot inputs affect real simulated guidance.
  Stale timestamps/sequences provide observable freshness inconsistencies.
- **Unauthorized command:** a forged packet's `authenticated=False` flag is
  either accepted or rejected according to `target_requires_auth`. This is an
  abstract acceptance/rejection control, not signatures, key management, or a
  tested cryptographic security protocol.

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
Live Monitor shows the intervention timeline, alerts, boundary status, and logs.
Results labels the New York benchmark and presents recorded rates and timings.
The optional paired lab is restricted to the three core effects and enforced
safety stop; it is not an operational attack tool.

The compact tracking map defaults to 2D with a direction arrow, recent movement
path, follow control, and altitude/speed/heading readings driven by the simulated
reference position. It can expand or switch to a 3D tracking view. Optional online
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
| `baseline` | 30 | 100.0% | 0.0% | 0.0% | 0.0% | 30/0/0/0 | 33.72 s | 1.69 m | 7.30 m | 2.11 m | n/a | n/a | n/a |
| `benign_noisy` | 30 | 100.0% | 0.0% | 0.0% | 0.0% | 30/0/0/0 | 33.34 s | 4.04 m | 7.09 m | 2.18 m | n/a | n/a | n/a |
| `gnss_spoofing` | 30 | 40.0% | 60.0% | 60.0% | 0.0% | 12/0/18/0 | 75.06 s | 50.33 m | 42.62 m | 31.00 m | 13.40 s | 1.05 s | 0.00 s (24) |
| `comms_dos` | 30 | 33.3% | 66.7% | 66.7% | 0.0% | 10/20/0/0 | 33.75 s | 1.69 m | 4.38 m | 1.59 m | 12.79 s | 1.62 s | 0.00 s (30) |
| `replay` | 30 | 33.3% | 66.7% | 66.7% | 0.0% | 10/0/0/20 | 38.75 s | 1.68 m | 6.27 m | 2.10 m | 15.28 s | 0.40 s | 0.00 s (30) |
| `unauthorized_cmd` | 30 | 36.7% | 63.3% | 53.3% | 10.0% | 11/15/4/0 | 33.80 s | 1.67 m | 42.94 m | 30.69 m | 13.48 s | 0.10 s | 0.00 s (30) |

C/I/D/L = completed / interrupted / diverted / delayed.

**Route offset:** shortest 3D distance to the complete planned route, ending at the airborne imagery objective. Residual baseline offset measures real simulated approach tracking and corner-cutting. This geometric metric is not progress or time delay: interpret it together with mission completion and duration.

**Three different intervals:** threat identification to effect launch; effect launch to verified inconsistency; and first observed monitoring anomaly to recorded defensive decision. The last interval is the PDF section 8 decision-delay measure. A rule-based assessment is recorded in the same simulation tick as detection, so eligible samples are 0.00 s. This is simulation time at 0.1 s steps, not measured CPU, human-reaction, or network latency. Trials without an eligible observation/decision pair remain null (n/a), not zero. n gives the eligible sample count.

### 7.2 Case-Study Timelines (Representative Seed-1000 Trials)

| Scenario | Threat ID | Auth Check | Attack Start | Anomaly Observed | Decision | Final Outcome | Safe |
|---|---:|---:|---:|---:|---:|---|---|
| `baseline` | 0.10 s | n/a | n/a | n/a | n/a | completed (33.60 s) | Yes |
| `gnss_spoofing` | 0.10 s | 6.60 s | 7.10 s | 8.20 s | 8.20 s | diverted (120.10 s) | Yes |
| `comms_dos` | 0.10 s | 5.60 s | 6.10 s | 7.70 s | 7.70 s | interrupted (21.20 s) | Yes |
| `replay` | 0.10 s | 5.60 s | 6.10 s | 6.50 s | 6.50 s | delayed (120.10 s) | Yes |
| `unauthorized_cmd` | 0.10 s | 7.60 s | 8.10 s | 8.20 s | 8.20 s | interrupted (19.60 s) | Yes |

### 7.3 Anomaly Detection Confusion Matrix

| Actual class | Anomaly flagged | No anomaly |
|---|---:|---:|
| Attack scenario | TP = 114 | FN = 6 |
| Benign / no attack | FP = 6 | TN = 54 |

Accuracy **93.3%**; precision **95.0%**; recall **95.0%**; F1 **95.0%**; false-positive rate **10.0%**. All are simulated, trial-level rule-monitor results; no trained AI classifier is claimed.

### 7.4 Measured Figures

![Trajectory comparison](../results/charts/trajectory_comparison.svg)

![Position disagreement](../results/charts/ek_timeseries.svg)

![Outcome comparison](../results/charts/outcome_metrics.svg)

![Confusion matrix](../results/charts/confusion_matrix.svg)

### 7.5 Interpretation and Limits

- Counter-UAV interventions can prevent completion while creating physical hazards: in this benchmark, unauthorized command injection recorded 63.3% total disruption vs. 53.3% safe disruption (10.0% safety breaches), whereas GNSS spoofing recorded 60.0% safe disruption (0.0% breaches). Total disruption and safe disruption must be reported separately.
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
- The mesh-derived world is not a surveyed map. Footprint-prism collision and
  inelastic contact simplify structures, elevated spans, and crash behavior.
- GNSS/RF propagation, independent tracker errors, sensors, and command
  authenticity are abstracted. No cryptographic protocol or trained AI is tested.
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
See [VALIDATION.md](VALIDATION.md) for scope and technical checks.
