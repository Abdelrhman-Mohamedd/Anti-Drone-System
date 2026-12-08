# Cyberattack-Based Anti-Drone System (CCY4301) — Revised Project v3

> **Archival Note:** This document is the earlier v3 planning draft kept for course traceability. For the current implemented New York I-95 3D simulation (`2400 m × 2400 m` outer containment, `2–220 m` altitude envelope, Phase 1–3 physics/sensors/EKF/RF/tracker/black-box logger, 5-tab AERIS Flight Studio, paired lab, and 180-trial reproducible benchmark), refer to `README.md`, `docs/technical_report.md`, `docs/diagrams.md`, and `docs/ENGINEERING_CHANGELOG_AND_REALISM_REPORT.md`.

- **Course:** Cyber Physical Systems Security (CCY4301), Fall 2026 — AAST, College of Computing and Information Technology (Smart Village)
- **Lecturer:** Dr. Ashraf Samy
- **Project Format:** Group Project (maximum 8 students per group)
- **Evaluation:** 20 Marks

**Labeling convention**
- **[PDF]** = original requirement from the project description. It is the primary foundation and is unchanged.
- **[ADD]** = additional GUI and simulation requirement from the student. It is not from the doctor or the PDF. It supplements the PDF scope without replacing or modifying it.

---

## 1. Project Overview [PDF]

Design and evaluate a cyberattack-based anti-drone concept that counters an unauthorized, hostile, or illegally operated UAV in a controlled simulation. The project studies how simulated cyber actions against a target UAV's navigation, communication, or command-information channels reduce its ability to complete an unauthorized mission.

Unlike a project that only detects attacks on a friendly UAV, the cyber effect here is the defensive tool. Mission-level effect, unintended consequences, and the limits of the approach must all be assessed.

### 1.1 Scope and boundaries [PDF]
- Software simulation, synthetic data, or approved offline laboratory models only.
- The cyberattack component is an abstract software model of cyber effects, not an operational intrusion capability.
- Not allowed: real UAVs, third-party systems, radio links, GNSS signals, GNSS spoofers, jammers, radio interference equipment, real drone takeover methods, or unauthorized command transmission.
- Simulated outcomes must be clearly distinguished from real-world claims.
- Every number must be identified as simulated or experimentally measured.
- The assignment does not authorize identifying or targeting real drones.

### 1.2 Objectives [PDF]
1. Explain the UAV as a cyber-physical system (navigation, communication, sensing, control, actuation).
2. Define a realistic, authorized anti-drone protection scenario (e.g., protecting a restricted industrial site).
3. Model at least THREE cyberattack-effect scenarios against the simulated unauthorized UAV.
4. Explain how each attack changes UAV information, control decisions, and mission outcomes.
5. Develop a monitoring and decision module that evaluates whether a simulated counter-UAV action achieved its intended effect.
6. Compare effectiveness, false alarms, mission disruption, and possible physical safety risks.
7. Present a reproducible demonstration with block diagrams, flowcharts, and numerical results.

---

## 2. Scenario Definition [PDF]

| Item | Definition |
|---|---|
| Protected area (Inner Protected Zone — Security Boundary) | A restricted industrial site with a defined geofence in the simulator (configurable scenario assumption: `100 m × 100 m` centered on the target facility) |
| Outer Containment & Physical Safety Envelope (Safety Boundary) | Configurable operating limits surrounding the site: outer containment perimeter (`300 m × 300 m`), altitude `2 m ≤ z ≤ 60 m`, max roll/pitch `≤ 35°`, max descent rate `≤ 4 m/s`, min ground/structure clearance `≥ 2 m`, and no sustained control oscillation. Any violation sets `safety_breach = True` |
| UAV mission and normal route | An unauthorized UAV starts outside the perimeter, flies a multi-waypoint route into the restricted industrial site, and completes a mission action at the final waypoint (configurable assumption: enter within `3 m` radius of target waypoint and hover `5 s` before deadline `T_max = 120 s`) |
| Security objective | Prevent completion of the unauthorized mission without creating unsafe physical outcomes |
| Attack-effect assumptions | Effects are injected as synthetic data changes (availability, integrity, freshness) inside the simulator at defined start times and durations |
| Success criteria | Mission is not completed (`outcome != completed`) AND no safety limit is breached (`safety_breach == False`) |
| Failure criteria | Mission completes (`outcome == completed`) OR a safety limit is breached (`safety_breach == True`) |

### 2.1 CPS Control and Observability Assumptions [PDF]
- **Target UAV Control Loop:** The unauthorized UAV operates with an **offboard / ground-assisted guidance or state-feedback link** (receiving waypoint/velocity guidance or external state corrections over a communication link, alongside onboard GNSS navigation). This gives GNSS spoofing (corrupted position estimate), communication DoS (link delay/loss triggering contingency behavior), and replay (acting on outdated C2 commands or stale state feedback) clear, measurable causal effects on flight physics.
- **Anti-Drone Observability:** A separate anti-drone system observes both:
  - `p_reference(k)`: independent ground-truth tracking (e.g., simulated optical/radar site perimeter tracker + simulator ground truth).
  - `p_reported(k)`: the UAV's reported/estimated position and telemetry stream.

### 2.2 Mutually Exclusive Outcome Classification [PDF]
Each simulation run receives **one mutually exclusive mission outcome** plus an orthogonal **`safety_breach`** boolean (`True` / `False`):

| Outcome Class | Classification Rule |
|---|---|
| `completed` | Target waypoint reached and mission action completed within deadline `T_max` |
| `interrupted` | Mission not completed because the UAV enters failsafe/contingency mode (hover, RTH, abort) or loses control / crashes |
| `diverted` | Mission not completed, no failsafe abort occurs, and maximum/sustained path deviation from the reference route exceeds `D_divert` (configurable assumption: `≥ 20 m`) |
| `delayed` | Mission not completed within `T_max` while staying within `D_divert` and without failsafe abort |

---

## 3. System Architecture — Five Required Modules [PDF]

| Module | Required function |
|---|---|
| Target UAV simulator | Models position, altitude, speed, navigation status, control decisions, and mission progress |
| Monitoring module | Observes simulated telemetry, navigation consistency, communication status, and mission progress |
| Cyberattack-effect simulator | Injects synthetic changes to data availability, integrity, or message freshness inside the simulated UAV's data path; no live exploitation or transmission |
| Counter-UAV decision module | Selects a preapproved simulated scenario, logs its intended effect, and evaluates the mission outcome |
| Safety and evaluation module | Monitors boundary violations, unstable responses, unintended effects, and experimental performance |

The UAV is described as a cyber-physical system covering its navigation, communication, sensing, control, and actuation functions.

---

## 4. Modeled Attack-Effect Scenarios [PDF]

At least three are required from the PDF's six options. Selected core scenarios: **GNSS/GPS spoofing**, **Communication DoS / jamming effect**, and **Replay attack**.

| Scenario | Affected subsystem | Simulated abnormal condition (configurable parameters) | Expected control response & UAV contingency | Mission performance change |
|---|---|---|---|---|
| GNSS/GPS spoofing | Navigation | Synthetic incorrect navigation measurement fed to the simulated estimator (step or ramp bias `Δp`, e.g., `10–60 m` offset at start time `t_start` for duration `d`) | Controller steers using the corrupted position estimate `p_reported(k)` to null perceived error | Navigation error, off-route drift, or failure to reach the planned target waypoint (`diverted` / `delayed`) |
| Communication DoS / jamming effect | Communication | Simulated message delay, packet drop rate (`0–100%`), or temporary link blackout (`d` seconds) on telemetry/C2 (no radio transmission) | Reduced command/telemetry availability; UAV triggers contingency logic (e.g., hover after `2 s` link loss, RTH/abort after `5 s` continuous blackout) | Delayed, interrupted, or aborted mission progress (`delayed` / `interrupted`) |
| Replay attack | Communication / state information | Old recorded telemetry/state-feedback or C2 command messages replayed from a rolling buffer (replay window `Δt`, injection duration `d`) | Guidance/control acts on outdated state or stale commands instead of current state | Incorrect or outdated state information, oscillatory or reversed actions, stalled or misdirected mission (`interrupted` / `diverted` / `delayed`) |

*Note on additional PDF §5 options:* The PDF also lists **False telemetry injection**, **Unauthorized-command scenario** (modeling an unauthenticated command to test command acceptance/rejection logic), and **Sensor-data manipulation** (altitude, IMU, or velocity inconsistencies). Any of these may be added as an optional 4th scenario—in particular, **Unauthorized-command scenario** is a high-value extension to demonstrate command authentication controls.

Each modeled scenario gets its own flowchart. The UAV's actual responses are measured in simulation, not assumed.

---

## 5. Case Study: Restricted-Area UAV Mission [PDF]

1. **Baseline run:** Run with normal navigation and communication (no-action baseline). Record route, completion time, position error `e(k)`, and mission success.
2. **Attack-effect runs:** Run one modeled effect at a time under comparable starting conditions (fixed random seeds, identical initial states, identical waypoint plan).
3. **Effect parameterization:** For each run, explicitly log the effect conditions, parameter values, start time, and active duration.
4. **State recording:** Record changes in flight-state estimates, control status, link health, and mission progress.
5. **Dual-phase timeline:** Produce a timeline linking pre-intervention decision and post-intervention observation (see Section 6):
   `Threat identified → Authorization/safety check → Attack start → Anomaly/effect detected → Evaluation/safety decision → Final outcome`.
6. **Outcome classification:** Classify each run using the mutually exclusive labels (`completed` / `delayed` / `diverted` / `interrupted`) and record `safety_breach`.
7. **Safety review:** Discuss whether the response remained within the physical safety envelope and operating constraints.

Position disagreement: `e(k) = || p_reported(k) − p_reference(k) ||`. A large value indicates inconsistency; it is not proof of a particular attack.

---

## 6. Decision Workflow and Evaluation [PDF]

To satisfy both the **PDF §7 decision workflow** and the **PDF §6 timeline**, the workflow connects pre-intervention authorization with post-intervention verification in one coherent sequence:

1. **Phase 1 — Pre-Intervention Counter-UAV Decision (PDF §7):**
   `Simulated threat identification (unauthorized UAV approaching protected zone)` → `Authorization / safety pre-check` → `Selection and activation of a modeled cyberattack effect` → `Event log`
2. **Phase 2 — Post-Intervention Monitoring & Safety Evaluation (PDF §6):**
   `Attack start (t_attack)` → `Anomaly / effect observation (e(k) over threshold, link loss, stale freshness)` → `Evaluation / safety decision (confirm mission disruption or halt effect if safety limit threatened)` → `Final mission outcome assessment & event log`

- A **no-action baseline** must be supported for comparison.
- A **rule-based system** is acceptable.
- **AI/ML is optional** (classify observed UAV behavior, estimate likelihood of disruption, or identify unintended effects). If used, show how the model was trained, validated, and tested on separate data.

---

## 7. Performance Measures [PDF]

| Measure | Meaning |
|---|---|
| Mission completion rate | Fraction of trials in which the unauthorized mission is `completed` |
| Mission disruption rate | Fraction of modeled scenarios that prevent completion under the defined criteria (`outcome != completed` and `safety_breach == False` for safe disruption; report total vs. safe disruption clearly) |
| Detection/decision delay | Reported clearly for both phases: (a) **Pre-intervention delay** (time from simulated threat entry to authorized counter-UAV decision) and (b) **Post-intervention observation delay** (time from `t_attack` to observed anomalous behavior / evaluation decision) |
| Position/path deviation | Difference between actual simulated trajectory and baseline/reference route (e.g., max and RMSE path deviation, plus `e(k)`) |
| False positive / false negative | Incorrect decisions in a labeled threat-detection or anomaly-classification task (if implemented) |
| Safety outcome | Any simulated unsafe state or breach of defined operating limits (`safety_breach == True`) |

### Benign Control Trials & Experimental Matrix [PDF]
- To make **False Positive Rate (FPR)**, **Precision**, **Recall**, **F1-score**, and the **confusion matrix** mathematically well-defined, the test suite must include **Benign / Non-Attack Control Trials** (normal flight with realistic synthetic sensor noise, wind disturbances, brief natural packet jitter, or an authorized friendly UAV) alongside the no-action baseline and the attack scenarios.
- **Recommended baseline experimental matrix (configurable):** `N = 30` fixed-seed Monte Carlo trials per condition (e.g., No-Action Baseline, Benign-Noisy Control, GNSS Spoofing, Comms DoS, Replay = `150` trials total).
- Report the exact number of trials, scenario assumptions, and baseline results. Do not invent or extrapolate performance figures; label every numerical result as simulated.

---

## 8. Safety, Legal, and Academic Boundaries [PDF]
- No actual GNSS spoofers, jammers, radio interference equipment, real drone takeover, or unauthorized command transmission.
- No tests against real UAVs, third-party infrastructure, public radio services, or operational aviation systems.
- The attack component is an abstract software model of cyber effects, not an operational intrusion capability.
- Clearly distinguish simulated outcomes from real-world claims.
- Explain how an intervention might create unintended risks (e.g., uncontrolled drift into buildings/bystanders, crash on sudden link loss, collateral impact on nearby authorized links) and how a responsible system would avoid them (authorization gates, safety envelope monitoring, automatic effect abort).
- The safety module tracks boundary violations, unstable responses, and unintended effects; any breach of defined operating limits is logged as a safety outcome. The report states the limits of the approach.

---

## 9. Deliverables [PDF]
1. **Technical report:** background, anti-drone scenario, UAV CPS architecture, threat model, chosen attack effects, experimental procedure, findings, limitations, and safety discussion.
2. **Working offline simulation / source code:** with clear setup instructions and reproducible scenarios.
3. **Diagrams:** at least one architecture block diagram and one flowchart per modeled attack scenario.
4. **Quantitative results:** graphs and quantitative comparison of baseline vs. simulated cyberattack-effect trials.
5. **Presentation:** 10–15 minute group presentation and demonstration.
6. **Individual contribution statement:** listing responsibilities for each team member (maximum 8 students per group).

---

## 10. Final Demonstration Flow [PDF]
Unauthorized UAV Mission (Simulated) → Baseline Flight → Selected Cyberattack-Effect Simulation → UAV Response → Anti-Drone Decision / Mission Assessment → Safety Check → Results and Comparison.

> **PDF Evaluation Requirement:** The final demonstration must clearly show how the simulated cyber action affects the modeled UAV, whether the mission was disrupted, and what limitations or safety concerns remain.

---

# Part B — [ADD] GUI and Simulation Environment

> These are the student's own additional requirements. They do not replace, contradict, or modify the PDF scope.

## B0. Mapping onto the PDF framing [ADD]
- The UAV flown in the GUI is the PDF's **simulated unauthorized UAV**.
- The **Counter-UAV Cyber-Effect Controller** (simulated attacker panel) in Tab 2 represents the PDF's **cyberattack-effect simulator** acting defensively for the anti-drone system, targeting only the modeled UAV inside the simulator.
- Detected threats, telemetry inconsistencies, suspicious activity, and alerts come from the PDF's **monitoring module**.

## B1. Tab 1 — UAV Control & Simulation [ADD]
| Requirement | Proposed design |
|---|---|
| Self-contained 3D simulation & physics engine | **Zero-dependency custom stack:** (1) **Deterministic 6-DoF Rigid-Body Quadrotor CPS Core** in Python (Newton–Euler translational/rotational dynamics, 4-motor mixer with ESC lag, cascaded PID flight controller, and IMU+GNSS complementary estimator); and (2) **Built-in WebGL 2.0 3D Environment** inside Tab 1 depicting an alpine-coastal restricted industrial valley (procedural FBM rock/snow mountains, animated Fresnel water & surf shoreline, conifer forest, winding access road, industrial facility structures, holographic `100×100 m` Protected Geofence, and a shrouded 4-duct quadrotor with purple ribbon trail & spoofed ghost drone) |
| Interactive map | Free-roam & orbit cameras in the WebGL 2.0 3D world, plus an interactive **2D Topographic & Geofence Tactical Map** panel showing terrain contours, shoreline, buildings, geofence volumes, planned route, actual trajectory, reported route, and click-to-place waypoints |
| UAV flight control | Manual flight (keyboard, gamepad, or on-screen controls) for exploration/demo; takeoff/land/hold; waypoint-mission mode with waypoints placed on the map; scripted mission mode for reproducible evaluation |
| Real-time visualization | Live position `(x, y, z)`, orientation `(roll, pitch, yaw)`, altitude, speed, navigation status, link status, mission progress, flight mode; reported vs. reference position; live `e(k)` |
| Interactive controls | Camera views (chase, first-person, top-down); pause/resume/reset; scenario and random-seed selection; mission start/abort |

## B2. Tab 2 — Counter-UAV Cyber-Effect Dashboard [ADD]
| Requirement | Proposed design |
|---|---|
| Counter-UAV Effect Controller (Simulated Attacker) | Profile card: defensive actor (anti-drone system), target (modeled unauthorized UAV), available abstract effect types, constraints (software-only, offline), current authorization/safety gate state |
| Attack simulation controls | Scenario selector (`GNSS spoofing`, `Comms DoS`, `Replay`, optional extras); parameters: start time, duration, bias magnitude, delay/loss rate, replay window; `Arm` / `Launch` / `Stop` buttons gated behind the authorization/safety check; no-action baseline and benign-noise control toggles |
| Real-time timeline & visualization | Dual-phase live event timeline (`Threat identified → Auth check → Attack start → Effect observed → Decision → Outcome`), active-effect indicators, streaming event log |
| UAV security status monitoring | Status indicator (`nominal` / `suspicious` / `effect-verified` / `safety-alert`); panels for navigation consistency, link health, message freshness, `e(k)` trace |
| Detected anomalies, suspicious activity, alerts | Alert panel with timestamp, severity, source module, evidence (`e(k)` over threshold, stale timestamp, message gap). Alerts are explicitly labeled as **inconsistencies** unless confirmed |
| Effects on UAV operations/communications | Baseline vs. attack route overlay; actual vs. reported trajectory; message delay and loss charts; mission progress; separate safety indicators for **Protected Zone Intrusion** vs. **Physical Safety Envelope Violation** |

A persistent **"SIMULATION ONLY"** banner appears on both tabs (and Tab 3 if implemented).

## B3. GUI structure [ADD]
- Required tabs: (1) **UAV Control & Simulation**, (2) **Counter-UAV Cyber-Effect Dashboard**.
- Optional third tab: **Evaluation & Logs** (PDF performance measures, Monte Carlo summary, confusion matrix, run history, exported graphs).
- Consistency: shared header (simulation state, scenario, seed, mode, `"SIMULATION ONLY"` banner), one theme, one set of status colors, same units everywhere.

## B4. Closed-Loop Integration Architecture [ADD]
- Attack effects are injected **inside the UAV's closed guidance/control loop** between ground-truth physics/C2 inputs and the UAV's navigation estimator / flight controller — never merely downstream on display telemetry. That ensures simulated spoofing, DoS, and replay produce **actual physical trajectory deviations, delays, or contingency behaviors** in the simulator.
- `p_reference(k)` (ground truth) and `p_reported(k)` (corrupted/estimated telemetry) are kept separate on the telemetry bus so `e(k)` and path deviation are computed directly.
- One shared event log feeds all GUI tabs and the PDF's metrics and graphs.

```
         ┌─────────────────────────────────────────────────────────────────┐
         │    6-DoF Rigid-Body Quadrotor Physics (Newton-Euler + 4 Motors) │
         │                outputs ground-truth p_reference(k)              │
         └───────────────┬─────────────────────────────────▲───────────────┘
                         │                                 │ actual control
                         ▼                                 │ commands u(k)
        ┌─────────────────────────────────┐     ┌──────────┴──────────────┐
        │   Cyberattack-Effect Layer      │────►│  UAV Navigation Est. &  │
        │ (software transforms in loop:   │     │   Guidance Controller   │
        │  spoof Δp, DoS delay/drop,      │     │ (produces p_reported(k) │
        │  replay stale state/C2)         │     │  & contingency logic)   │
        └────────────────▲────────────────┘     └──────────┬──────────────┘
                         │ arm / launch / abort            │
                         │                                 ▼
         ┌───────────────┴─────────────────────────────────────────────────┐
         │      Telemetry & Event Bus  ◄──►  Shared State Store + Log      │
         └───────────────┬─────────────────┬───────────────┬───────────────┘
                         ▼                 ▼               ▼
                    Monitoring       Counter-UAV      Safety & Eval
                      Module       Decision Module       Module
                         └─────────────────┼───────────────┘
                                           ▼
        GUI: Tab 1 (UAV Control)  |  Tab 2 (Counter-UAV Dashboard)  |  [Tab 3 (Eval)]
```

| PDF module | [ADD] GUI/simulation role |
|---|---|
| Target UAV simulator | Deterministic physics & controller (with optional AirSim/3D adapter), flown and observed in Tab 1 |
| Monitoring module | Security status, `e(k)` consistency checks, and alerts in Tab 2 |
| Cyberattack-effect simulator | Closed-loop data-path transforms controlled from Tab 2 |
| Counter-UAV decision module | Authorization/safety gate, effect selection, and decision log in Tab 2 |
| Safety and evaluation module | Protected-zone vs. safety-envelope indicators on both tabs; metric outputs in Tab 3 or exported logs |

## B5. Guardrails [ADD]
- **Reproducibility:** Manual flight is for exploration/demo only. All reported trials use scripted missions with fixed random seeds and logged parameters.
- **Offline operation:** The simulation core and GUI run locally with no internet dependency.
- **No real signals:** No radio, SDR, GNSS, or network-attack interfaces in the code.
- **Honest reporting:** The GUI displays only values computed from actual runs, each labeled as simulated.
- **Original scope preserved:** Every PDF deliverable and measure stays required.

---

# Part C — Updated Deliverables

| Deliverable | Source |
|---|---|
| Technical report | [PDF] |
| Working offline simulation / source code with setup instructions and reproducible scenarios | [PDF] |
| Architecture block diagram and one flowchart per attack scenario | [PDF] |
| Graphs and baseline-vs-attack quantitative comparison | [PDF] |
| 10–15 minute presentation and demonstration | [PDF] |
| Individual contribution statement (max 8 students per group) | [PDF] |
| GUI application with at least two tabs (UAV Control & Simulation, Counter-UAV Cyber-Effect Dashboard) | [ADD] |
| Simulation environment setup instructions (Python core / AirSim or 3D viewport) | [ADD] |
| Closed-loop GUI/integration architecture diagram | [ADD] |
| GUI and simulation environment section in the report | [ADD] |

---

# Part D — Demonstration Flow with the GUI

| Step (PDF sequence) | [ADD] GUI support |
|---|---|
| Unauthorized UAV mission (simulated) | Tab 1: explore the 3D industrial site, view protected zone & safety envelope, load the restricted-area mission |
| Baseline flight | Tab 1: run scripted no-action baseline with live telemetry; `e(k)` near zero |
| Selected cyberattack-effect simulation | Tab 2: review threat identification, pass authorization/safety gate, choose scenario, launch |
| UAV response | Tabs 1 and 2: live closed-loop route deviation, link/navigation status, `e(k)` spikes, and inconsistency alerts |
| Anti-drone decision / mission assessment | Tab 2: dual-phase timeline, decision log, and mutually exclusive outcome classification |
| Safety check | Both tabs: protected-zone intrusion vs. physical safety-envelope indicators |
| Results and comparison | Tab 3 or exported graphs: baseline vs. benign control vs. attack metrics across Monte Carlo runs |

---

# Part E — Suggested Approach & Team Division

### Recommended Build Sequence
1. **Lock scenario assumptions first:** Protected zone, outer safety envelope, waypoint route, deadline `T_max`, contingency rules, and mutually exclusive outcome criteria.
2. **Build the deterministic Python CPS core & baseline first:** Validate the Target UAV Simulator (physics + controller) and the 5 required PDF modules with zero GUI dependencies so 100% of the 20-mark PDF requirements work early.
3. **Implement closed-loop attack effects:** Add GNSS spoofing, Comms DoS, and Replay inside the guidance/control loop (plus optional 4th scenario).
4. **Run Monte Carlo trials & export graphs:** Run fixed-seed batch trials (Baseline, Benign-Noisy Control, and each attack scenario), compute all PDF §8 measures, and verify safety envelope logging.
5. **Attach the GUI & 3D visualization via the adapter:** Build Tabs 1–3 on top of the shared telemetry/event bus (using a lightweight offline 3D viewport or AirSim/Colosseum if pre-validated on target hardware).
6. **Finalize report & safety discussion:** Document limitations, unintended physical risks, mitigation gates, block diagrams, and per-attack flowcharts; label every figure as simulated.

### Suggested Team Role Division (Up to 8 Students)
| Role | Primary Ownership | Deliverables Supported |
|---|---|---|
| 1. Target UAV & Physics Lead | UAV dynamics, waypoint controller, contingency logic, site & geofence definition | Target UAV simulator, baseline runs |
| 2. Cyberattack-Effect Lead | Closed-loop spoofing, DoS, replay (and optional unauthorized-command) transforms | Cyberattack-effect simulator, attack flowcharts |
| 3. Monitoring & Detection Lead | `e(k)`, link health, freshness checks, alert logic, optional ML classifier & confusion matrix | Monitoring module, FPR/Recall metrics |
| 4. Decision & Safety Lead | Authorization gate, outcome classifier, safety-envelope checks, unintended-risk analysis | Decision & Safety modules, safety discussion |
| 5. Simulation Bus & Experiment Lead | Telemetry/event bus, fixed-seed Monte Carlo runner, CSV/JSON logs, baseline-vs-attack plots | Reproducible trials, quantitative graphs |
| 6. GUI Tab 1 & 3D Viewport Lead | Tab 1 UI, 3D scene/map, camera views, manual/scripted controls | GUI Tab 1, 3D setup docs |
| 7. GUI Tab 2/3 & Integration Lead | Tab 2 Counter-UAV dashboard, Tab 3 evaluation views, shared state & `"SIMULATION ONLY"` header | GUI Tabs 2 & 3, integration diagram |
| 8. Documentation & Demo Lead | Technical report assembly, architecture diagrams, demo script, individual contribution log | Report, slides, 10–15 min demo |

*Pitfalls to avoid:* building an open-loop attack layer that only changes display telemetry; omitting benign noisy trials when claiming FPR; reporting only the best trial; skipping the no-action baseline; treating a large `e(k)` as proof of a specific attack; making real-world claims from simulation; risking Unreal/AirSim build blockers before the core PDF simulation is complete.
