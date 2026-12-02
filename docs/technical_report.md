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
The bundled 112,024-triangle PBR scene is unchanged. Its geographic twin contains
584 building/infrastructure footprint records and 3,657 road features.

- Protected security zone: x/y within +/-50 m, altitude at most 55 m.
- Physical safety envelope: x/y within +/-1,200 m, altitude 2-220 m, tilt at most
  35 degrees, descent at most 4 m/s, obstacle clearance at least 2 m.
- Threat-identification radius: 1,150 m. These are teaching assumptions, not
  operational aviation or site-protection limits.
- Mission: start at (-125,-90,22), outside the protected zone but inside the
  safety envelope; approach (-80,-60,22), (-40,-25,20), (-10,-10,18), (0,0,18),
  align over the fictional green H, and descend to (0,0,0) before 120 seconds.
- Safe defender success: mission not completed AND no physical safety breach.
- Outcomes: completed; interrupted by contingency/unsafe state; diverted at
  maximum route offset >=20 m; otherwise delayed beyond the deadline.

Intentional aligned landing is exempt from the minimum flight-altitude rule when
the controlled descent remains safe. Security intrusion and physical safety
violations are recorded independently. The mission has no five-second hover
completion rule: completion requires helipad touchdown.

## 3. UAV CPS Architecture and Required Modules

1. **Target UAV simulator:** `physics.py` integrates a 1.4 kg, four-motor 6-DoF
   rigid-body model with rotor response, drag, wind, and cascaded control.
   `controller.py` models sensing, navigation estimation, C2 reception, guidance,
   actuation commands, and landing. Inertial readings and independent site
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
   aggregates trial results. The route reference includes the approach AND the
   vertical descent to the helipad. `event_bus.py` stores telemetry and events.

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
| `baseline` | 30 | 100.0% | 0.0% | 0.0% | 0.0% | 30/0/0/0 | 40.47 s | 1.69 m | 5.66 m | 1.55 m | n/a | n/a | n/a |
| `benign_noisy` | 30 | 93.3% | 6.7% | 3.3% | 3.3% | 28/1/0/1 | 62.31 s | 4.13 m | 5.76 m | 1.41 m | n/a | n/a | n/a |
| `gnss_spoofing` | 30 | 30.0% | 70.0% | 70.0% | 0.0% | 9/0/21/0 | 94.93 s | 52.88 m | 46.32 m | 35.18 m | 13.40 s | 1.05 s | 0.00 s (24) |
| `comms_dos` | 30 | 33.3% | 66.7% | 66.7% | 0.0% | 10/20/0/0 | 41.83 s | 1.68 m | 3.72 m | 1.39 m | 12.79 s | 1.62 s | 0.00 s (30) |
| `replay` | 30 | 33.3% | 66.7% | 66.7% | 0.0% | 10/0/0/20 | 45.24 s | 1.68 m | 5.71 m | 1.93 m | 15.28 s | 0.40 s | 0.00 s (30) |
| `unauthorized_cmd` | 30 | 43.3% | 56.7% | 56.7% | 0.0% | 13/14/3/0 | 40.52 s | 1.68 m | 14.51 m | 10.10 m | 14.14 s | 0.10 s | 0.00 s (30) |

C/I/D/L = completed / interrupted / diverted / delayed.

**Route offset:** shortest 3D distance to the complete planned route, including the vertical helipad descent to z=0. Normal descent is not a path error. Residual baseline offset measures real simulated approach tracking and corner-cutting. This geometric metric is not progress or time delay: interpret it together with mission completion and duration.

**Three different intervals:** threat identification to effect launch; effect launch to verified inconsistency; and first observed monitoring anomaly to recorded defensive decision. The last interval is the PDF section 8 decision-delay measure. A rule-based assessment is recorded in the same simulation tick as detection, so eligible samples are 0.00 s. This is simulation time at 0.1 s steps, not measured CPU, human-reaction, or network latency. Trials without an eligible observation/decision pair remain null (n/a), not zero. n gives the eligible sample count.

### 7.2 Anomaly Detection Confusion Matrix

| Actual class | Anomaly flagged | No anomaly |
|---|---:|---:|
| Attack scenario | TP = 114 | FN = 6 |
| Benign / no attack | FP = 7 | TN = 53 |

Accuracy **92.8%**; precision **94.2%**; recall **95.0%**; F1 **94.6%**; false-positive rate **11.7%**. All are simulated, trial-level rule-monitor results; no trained AI classifier is claimed.

### 7.3 Measured Figures

![Trajectory comparison](../results/charts/trajectory_comparison.svg)

![Position disagreement](../results/charts/ek_timeseries.svg)

![Outcome comparison](../results/charts/outcome_metrics.svg)

![Confusion matrix](../results/charts/confusion_matrix.svg)

### 7.4 Interpretation and Limits

- GNSS intervention can prevent completion while creating physical hazards. Total disruption and safe disruption must be reported separately.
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
