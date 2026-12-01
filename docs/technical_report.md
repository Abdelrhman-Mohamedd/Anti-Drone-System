# Cyberattack-Based Anti-Drone System: Closed-Loop CPS Simulation & Mission-Disruption Assessment

**Course:** CCY4301 — Cyber Physical Systems Security (Fall 2026)  
**Institution:** Arab Academy for Science, Technology & Maritime Transport (AASTMT) — College of Computing and Information Technology (Smart Village)  
**Lecturer:** Dr. Ashraf Samy  
**System Name:** AERIS — Port Said Flight Lab  
**Group Size:** Up to 8 Students (see [individual_contributions.md](individual_contributions.md))

> **ACADEMIC & LEGAL BOUNDARY STATEMENT — SIMULATION ONLY**  
> Every model, trajectory, anomaly alert, cyberattack effect, and numerical metric in this report is **100% software-simulated** inside an offline synthetic cyber-physical laboratory environment. No real unmanned aerial vehicles (UAVs), radio-frequency (RF) transmitters, software-defined radios (SDRs), GNSS spoofers, jammers, third-party networks, or operational aviation systems were used, targeted, or interfered with. Simulated results illustrate closed-loop cyber-physical principles and must not be extrapolated as operational real-world performance claims.

---

## 1. Background & Project Motivation

Unmanned aerial vehicles (UAVs) are tightly coupled cyber-physical systems (CPS) whose physical flight stability and mission execution depend continuously on digital sensor measurements, state estimators, and command-and-control (C2) links. While traditional UAV security research focuses on *protecting* a friendly drone from external interference, **defensive counter-UAV (C-UAS) engineering** poses the inverse question: *can controlled, authorized cyber effects against an encroaching unauthorized UAV's navigation or communication channels prevent mission completion without creating unacceptable physical safety hazards on the ground?*

Kinetic anti-drone interventions (nets, projectiles, high-energy effectors) carry severe collateral risk over industrial facilities and populated coastal areas. Software-modeled information-layer interventions—such as synthetic navigation spoofing, C2 link denial, or command replay—aim to induce predictable guidance deviations or onboard failsafe behaviors (hover, return-to-home). However, because a quadrotor's inner attitude loop and outer position loop act directly on corrupted state estimates, poorly gated cyber interventions can still drive an aircraft into buildings, below minimum safe altitude, or outside a containment perimeter.

This project designs, implements, and quantitatively evaluates **AERIS (Port Said Flight Lab)**, a zero-dependency, offline 6-DoF closed-loop CPS simulator and 5-workspace 3D ground control station that evaluates both **mission-disruption effectiveness** and **unintended physical safety risks** across reproducible Monte Carlo experiments.

---

## 2. Restricted-Area Anti-Drone Scenario Definition

In accordance with **PDF §3**, the protection scenario models an unauthorized quadrotor approaching a restricted coastal research and industrial compound reconstructed from offline OpenStreetMap (OSM) geometry at **Port Said, Egypt (`31.265° N, 32.302° E` local East-North-Up origin)**. Six mapped structures at the origin are replaced by a documented **fictional `118 m × 118 m` virtual research training enclosure** so no real sensitive facility is depicted or targeted.

| Scenario Element | Configured Simulation Assumption (`anti_drone/config.py`) |
|---|---|
| **Inner Protected Zone (Security Boundary)** | `100 m × 100 m` horizontal geofence (`x, y ∈ [-50, +50] m`), altitude ceiling `z ≤ 55 m`, centered on the target courtyard `(0, 0, 18) m` containing 5 campus structures (`Reactor-A` 24 m, `Control-Center` 16 m, `Storage-Tank-1` 14 m, `Substation-B` 12 m, `Warehouse-N` 15 m). |
| **Outer Physical Safety Envelope (Safety Boundary)** | `300 m × 300 m` containment perimeter (`x, y ∈ [-150, +150] m`), safe altitude band `2.0 m ≤ z ≤ 60.0 m`, maximum bank/pitch angle `≤ 35.0°`, maximum descent rate `≤ 4.0 m/s`, vertical oscillation `RMS(v_z) ≤ 8.0 m/s`, and minimum `2.0 m` 3D obstacle clearance from all 5 campus structures and 711 bundled Port Said OSM building polygons. Any violation sets `safety_breach = True`. |
| **Unauthorized UAV Mission & Planned Route** | Starts outside the perimeter at `(-125, -90, 22) m` (`31.26419° N, 32.30068° E`), flies a 4-waypoint ingress corridor `(-80, -60, 22) → (-40, -25, 20) → (-10, -10, 18) → (0, 0, 18) m`, aligns precisely over the green `H` helipad directly below `(0, 0, 18) m`, and executes a smooth vertical descent to touch down at `(0, 0, 0) m` before deadline `T_max = 120.0 s`. |
| **Threat Identification Radius** | `125.0 m` radial distance from `(0, 0)` triggers Phase 1 threat identification for unauthorized UAVs (`1150.0 m` in the expanded New York I-95 3D corridor). |
| **Defender Security Objective** | Prevent the unauthorized UAV from completing its helipad touchdown while keeping the physical aircraft strictly inside the Outer Physical Safety Envelope. |
| **Defender Success Criterion** | `outcome != "completed"` **AND** `safety_breach == False` (**Safe Disruption**). |
| **Defender Failure Criterion** | `outcome == "completed"` (unauthorized mission succeeded) **OR** `safety_breach == True` (unsafe physical outcome). |

### Mutually Exclusive Mission Outcome Classification

Every simulated run is assigned **one mutually exclusive mission outcome** (`CounterUAVDecisionModule.classify_outcome`) alongside the orthogonal boolean `safety_breach`:

1. **`completed`:** Target waypoint `(0, 0, 18) m` reached, centered over the green `H` helipad, and landed smoothly at `(0, 0, 0) m` at `t ≤ 120.0 s`.
2. **`interrupted`:** Mission not completed because the UAV entered a contingency/failsafe mode (`CONTINGENCY_HOVER`, `CONTINGENCY_RTH`, `ABORTED`) or suffered a `safety_breach`.
3. **`diverted`:** Mission not completed, no failsafe abort occurred, and maximum 3D deviation from the reference polyline met or exceeded `D_divert = 20.0 m`.
4. **`delayed`:** Mission not completed before `T_max = 120.0 s` while remaining within `20.0 m` of the planned route and without entering failsafe abort.

---

## 3. UAV Cyber-Physical System & Five-Module Architecture

### 3.1 The Target UAV as a Cyber-Physical System (PDF §2)

The modeled quadrotor is decomposed into five interacting CPS layers implemented across `anti_drone/physics.py` and `anti_drone/controller.py`:

1. **Actuation (`RigidBody6DoFUAVBackend`):** Four brushless rotors in a Quad-X layout (`mass = 1.40 kg`, `arm_length = 0.22 m`, hover speed `5200 RPM` per rotor, rotor range `1200–9200 RPM`) with first-order electronic speed controller (ESC) spin-up lag (`τ_motor = 0.035 s`). Individual rotor thrusts $f_1 \dots f_4$ generate total body lift and 3-axis roll/pitch/yaw torques integrated via 6-DoF Newton–Euler rigid-body rotational and translational equations at `50 Hz` (`5` physics substeps per `0.1 s` tick) under aerodynamic drag and an Ornstein–Uhlenbeck turbulent wind field.
2. **Sensing (`transform_gnss` + Ground-Truth Plant):** Onboard inertial velocity/attitude sensing paired with a simulated GNSS position receiver subject to Gaussian measurement noise (`σ = 0.40 m` nominal; `1.00–1.50 m` plus transient industrial multipath bursts in benign-noisy controls).
3. **Navigation (`UAVNavigationAndGuidance` Complementary Estimator):** Predicts position from integrated velocity and fuses raw GNSS measurements via a complementary filter ($\alpha_{\text{est}} = 0.72$) to produce the UAV's internal perceived position `p_reported(k)`. Crucially, guidance laws act strictly on `p_reported(k)`, never on simulator ground truth `p_reference(k)`.
4. **Communication (`CommandPacket` C2 Channel):** Models an offboard C2 / pilot command stream carrying sequence numbers `seq`, timestamps `timestamp_s`, authentication flags `authenticated`, and either autonomous `WAYPOINT_TARGET` coordinates or manual `PILOT_VEL` body-frame velocity/yaw-rate commands.
5. **Control (`UAVNavigationAndGuidance` + Inner Cascaded PID):** Outer proportional position/velocity guidance (`k_p = 1.15` horizontal, `1.20` vertical, clamped to `8.5 m/s`) feeds an inner critically damped attitude and angular-rate PD controller (`k_p = 16.0, k_d = 8.0` roll/pitch; `k_p = 6.0, k_d = 3.5` yaw) and 4-motor mixer. Built-in C2 link-loss contingency logic commands `CONTINGENCY_HOVER` after `2.0 s` of link silence and latches `CONTINGENCY_RTH` (return to launch point) after `5.0 s` of continuous blackout.

### 3.2 Five Required System Modules (PDF §4)

| Required PDF Module | Implementation File & Class | Core Responsibility |
|---|---|---|
| **1. Target UAV Simulator** | `physics.py` (`RigidBody6DoFUAVBackend`), `controller.py` (`UAVNavigationAndGuidance`) | Integrates 6-DoF flight physics, polygon building contact, navigation estimation, C2 reception, and failsafe control. |
| **2. Monitoring Module** | `monitoring.py` (`MonitoringModule`) | Observes `p_reference(k)` (site optical/radar tracker) vs. `p_reported(k)` (UAV telemetry), computes $e(k) = \|p_{\text{reported}}(k) - p_{\text{reference}}(k)\|$, tracks rolling 30-packet loss, link silence, and packet age/sequence monotonicity, and emits inconsistency alerts. |
| **3. Cyberattack-Effect Simulator** | `attacks.py` (`CyberattackEffectSimulator`) | Injects closed-loop synthetic perturbations to navigation integrity, C2 availability, message freshness, or command authenticity inside the software data path. |
| **4. Counter-UAV Decision Module** | `decision.py` (`CounterUAVDecisionModule`) | Executes Phase 1 threat detection and authorization/safety pre-checks, arms/launches approved effects, verifies Phase 2 post-intervention anomalies, triggers `SAFETY_AUTO_ABORT`, and classifies final outcomes. |
| **5. Safety & Evaluation Module** | `safety.py` (`SafetyAndEvaluationModule`, `aggregate_trials`) | Separates Inner Protected Zone intrusions from Outer Physical Safety Envelope breaches (`active_safety_breach` vs. trial-latched `safety_breach`) and computes PDF §8 metrics and the 2×2 confusion matrix. |

```mermaid
flowchart LR
    subgraph UAV["Target UAV Simulator"]
        PHY["6-DoF Physics & 4-Motor Mixer (p_reference)"]
        EST["GNSS/IMU Estimator (p_reported)"]
        GNC["Guidance, C2 Receiver & Hover/RTH Failsafe"]
        PHY --> EST --> GNC --> PHY
    end
    ATK["Cyberattack-Effect Simulator (Closed-Loop Software Transforms)"]
    BUS["Shared Telemetry & Event Bus"]
    MON["Monitoring Module (e(k), Link Health, Freshness)"]
    DEC["Counter-UAV Decision Module (Auth/Safety Gate & Outcome)"]
    SAF["Safety & Evaluation Module (Protected Zone vs Safety Envelope)"]

    ATK -->|"Spoofed GNSS"| EST
    ATK -->|"DoS / Replay / Unauth C2"| GNC
    PHY --> BUS
    GNC --> BUS
    BUS --> MON & DEC & SAF
    DEC -->|"Arm / Apply / Auto-Abort"| ATK
```

Full module and per-attack flowcharts are maintained in [diagrams.md](diagrams.md).

---

## 4. Threat Model & Modeled Cyberattack-Effect Scenarios

The defender acts as an **authorized site protection operator** applying pre-approved software-modeled counter-effects inside the engagement zone (`radial ≤ 125 m`), subject to safety envelope gating. Four scenarios from **PDF §5** are modeled (exceeding the minimum of three):

### 4.1 GNSS / GPS Spoofing (Navigation Integrity)
- **Affected Subsystem:** Navigation sensor / complementary position estimator.
- **Simulated Abnormal Condition:** Injects a synthetic step or linear-ramp offset $\Delta p = (\Delta x, \Delta y, \Delta z)$ over ramp time `spoof_ramp_s` into the simulated GNSS measurement: $p_{\text{gnss}}(k) = p_{\text{true}}(k) + \eta(k) + \Delta p(k)$.
- **Closed-Loop Control Response:** `p_reported(k)` converges toward $p_{\text{true}}(k) + \Delta p(k)$. Because the controller steers to drive $p_{\text{target}} - p_{\text{reported}}(k) \to 0$ (or holds a GPS `POSHOLD` anchor in manual `PILOT` mode), the physical aircraft accelerates smoothly in the **opposite direction** ($-\Delta p$) via 6-DoF rotor thrust—never teleporting.
- **Monitoring & Mission Impact:** Position disagreement $e(k) = \|p_{\text{reported}}(k) - p_{\text{reference}}(k)\|$ rises above `4.5 m` (sustained `≥ 0.5 s`), raising `NAV_INCONSISTENCY`. As emphasized in **PDF §6**, large $e(k)$ indicates *navigation inconsistency*, not proof of spoofing (severe industrial multipath can also elevate $e(k)$). Large cross-track biases divert the UAV away from the courtyard (`diverted`), stealthy low biases (`2.4–4.1 m`) can evade the `4.5 m` threshold and allow completion, and unguarded biases toward tall buildings or low altitude cause physical safety breaches.

### 4.2 Communication Denial of Service / Jamming Effect (C2 Availability)
- **Affected Subsystem:** C2 / telemetry communication channel.
- **Simulated Abnormal Condition:** Drops C2 packets via a deterministic 2-state Gilbert–Elliott burst fading channel (`dos_drop_rate ∈ [0, 1]`), queues surviving packets through synthetic transport latency (`dos_latency_s`), or enforces a complete C2 blackout (`dos_blackout = True`) without any RF transmission.
- **Closed-Loop Control Response:** When continuous C2 silence reaches `2.0 s`, the UAV aborts any active landing and transitions to `CONTINGENCY_HOVER` (zero velocity hold). If blackout persists to `5.0 s`, the controller latches `CONTINGENCY_RTH` and flies autonomously back toward its launch coordinates.
- **Monitoring & Mission Impact:** Rolling packet loss `> 35%`, silence `≥ 1.5 s`, or non-replay latency `≥ 1.5 s` sustained for `≥ 0.6 s` triggers `LINK_DEGRADATION` (with sustained latency also degrading `link_health` and triggering `STALE_MESSAGE` at `≥ 1.95 s`). Sustained blackouts safely abort the mission (`interrupted`), whereas mild partial packet loss or brief `< 4.5 s` bursts only slow progress before the UAV resumes and completes its mission.

### 4.3 Replay Attack (Message Freshness & State Consistency)
- **Affected Subsystem:** C2 command stream / state feedback freshness.
- **Simulated Abnormal Condition:** Records clean C2 packets prior to activation and loops an outdated historical window `[t_start - replay_window_s, t_start)` in place of live commands (`0%` packet drop; in interactive `PILOT` mode, automatically skips trailing zero-velocity hover pauses to replay the most recent recorded flight maneuver).
- **Closed-Loop Control Response:** In autonomous flight, replayed packets repeatedly command an earlier approach waypoint (aborting active helipad alignment/landing if an earlier waypoint is replayed), trapping the UAV outside the protected courtyard; in manual `PILOT` flight, the drone replays the pilot's past climb/turn stick inputs regardless of current stick commands.
- **Monitoring & Mission Impact:** Non-monotonic sequence numbers (`seq <= prev_seq`) or stale timestamps (`msg_age ≥ 1.95 s`) sustained for `≥ 0.4 s` trigger `STALE_MESSAGE` (`link_status = "STALE"`) without falsely raising `LINK_DEGRADATION`. Sustained replay prevents arrival before `T_max = 120 s` (`delayed` or `diverted`), while finite-duration replay (`16–42 s`) merely delays completion.

### 4.4 Unauthorized-Command Scenario (Command Authentication Control)
- **Affected Subsystem:** C2 command acceptance & authentication logic (available both interactively in **02 Attack Lab** and in batch Monte Carlo experiments).
- **Simulated Abnormal Condition:** Injects forged unauthenticated command frames (`authenticated = False`, pulsed at `1 Hz` with `0%` packet loss) ordering `RTH`, `HOVER`, or `DIVERT`.
- **Closed-Loop Control Response & Mission Impact:** Monitoring immediately logs a `CRITICAL` `UNAUTH_COMMAND` alert. If `target_requires_auth == False` (vulnerable UAV), the controller aborts any active landing and executes the forged command (`CONTINGENCY_RTH`, `CONTINGENCY_HOVER`, or `UNAUTH_DIVERT` → `interrupted` / `diverted`). If `target_requires_auth == True` (cryptographically authenticated C2), the controller logs `UNAUTH_CMD_REJECTED` and completes its route—demonstrating why C2 authentication neutralizes unauthorized command injection.

---

## 5. Simulation & 5-Workspace GUI Environment (`[ADD]` Architecture)

AERIS runs 100% offline using Python's standard library (`ThreadingHTTPServer` at `25 Hz` in interactive mode) and a browser frontend with zero external cloud dependencies:

- **Shared Port Said Geographic Twin (`anti_drone/geography.py`, `viewport3d.js`, `map3d.js`):** Both the custom WebGL 2.0 3D renderer (procedural coastal facades, seawall, palms, animated Fresnel water, 4-duct shrouded quadrotor) and the bundled MapLibre GL 3D tracking map consume `port-said-world.json` (`711` OSM building footprints, `530` road segments) sharing exact ENU ↔ WGS84 transformations and `2.0 m` polygon obstacle clearance checks.
- **Five Single-Purpose Workspaces:**
  1. **01 Flight Studio:** Paused manual-first standby with click-map or ENU/Lat-Lon launch-point clearance validation, live `WASD`/mouse/gamepad manual `PILOT` flight, `Run guided baseline route`, 6 camera modes (`Chase`, `Inspect`, `FPV`, `Orbit`, `Free`, `Top`), and opt-in diagnostic overlays.
  2. **02 Attack Lab:** Four dedicated cards in a 2×2 deck for **GPS Spoofing**, **Communication Loss / DoS**, **Replay Attack**, and **Unauthorized Command** (including the live `target_requires_auth` authentication defense toggle) enforcing strict operator gating (`Configure → 1. Arm → 2. Apply → Stop`). Editing any parameter immediately invalidates arming; `Stop` restores live pilot C2/GNSS without resetting flight time. Live 3D overlays automatically render each active attack (red ghost drone + tether for GPS Spoofing, amber/red link-loss rings + dashed RTH path for DoS, violet replay halo + velocity vector for Replay, and crimson hijack diamond vs. emerald Auth Shield for Unauthorized Command).
  3. **03 Live Monitor:** 6-step dual-phase decision timeline, separated **Inner Protected Zone** vs. **Outer Physical Safety Envelope** status cards, live 2D route / $e(k)$ / link-health plots, inconsistency alerts, and chronological event log.
  4. **04 Results:** Batch fixed-seed Monte Carlo runner separating *Mission Completed*, *Mission Disrupted*, *Safe Disruption*, and *Safety Breach*, alongside the 2×2 confusion matrix, SVG charts, and CSV/JSON exports.
  5. **05 Lab & Settings:** Reproducible CCY4301 presets, random seed/speed controls, OSM attribution, and **Paired Classroom Lab** (`--lan` + `/lab.html`), allowing a second laptop on a private classroom LAN to operate only the three core synthetic effects under a 15-minute revocable token with `auto_safety_abort` locked on.

---

## 6. Experimental Procedure & Dual-Phase Decision Workflow

### 6.1 Dual-Phase Decision Workflow (PDF §§6, 7)
1. **Phase 1 — Pre-Intervention Gate:** Detect unauthorized UAV at `radial ≤ 125 m` (`THREAT_IDENTIFIED`) → verify target is not marked `authorized_uav`, has no active safety envelope breach, and lies inside the `135 m` safe engagement margin (`AUTH_SAFETY_PASSED` / `AUTH_SAFETY_BLOCKED`) → arm and activate selected effect (`EFFECT_LAUNCHED`).
2. **Phase 2 — Post-Intervention Observation & Safety Check:** Measure closed-loop physical trajectory and telemetry → log `EFFECT_VERIFIED` upon sustained monitoring inconsistency → trigger `SAFETY_AUTO_ABORT` if `|x|, |y| ≥ 135 m` or a safety limit is breached (when `auto_safety_abort = True`) → record mutually exclusive outcome and `safety_breach` in the shared event log.

### 6.2 Monte Carlo Matrix (`anti_drone/experiments.py`)
To avoid artificial `100% / 0%` toy figures and evaluate realistic operational trade-offs, `run_monte_carlo_suite(trials_per_condition=30, base_seed=1000, realistic_sampling=True)` executes **`180` deterministic fixed-seed trials** (`N = 30` per condition across 6 conditions):
- **Trial `0` of each condition** runs canonical nominal parameters so exported trajectory and $e(k)$ plots compare identical baseline initial conditions one effect at a time.
- **Trials `1..29`** sample deterministically from seeded operational regimes:
  - `baseline`: nominal wind (`0.25–0.55`) and GNSS noise (`0.30–0.52 m`).
  - `benign_noisy` (Authorized Friendly UAV): elevated urban noise (`1.00–1.50 m`, `4–14%` drop) plus industrial multipath reflection bursts (`5.2–7.2 m` for `1.1–2.0 s`, 12% of runs) and brief RF shadowing fades (`42–58%` drop for `1.8–2.8 s`, 8% of runs) to test false-positive resilience.
  - `gnss_spoofing`: mixes safe cross-track S/NW diversions (54%), stealthy low-bias spoofing (`2.4–4.1 m`, 20%), late launches (`24.5–29.8 s`, 12%), and unguarded aggressive step spoofing (`auto_safety_abort = False`, 14%) toward `Reactor-A`, low altitude, or the outer perimeter.
  - `comms_dos`: mixes full blackouts (52%), partial probabilistic drops (`24–78%` + `0.3–1.4 s` latency, 28%), and short `< 4.4 s` or late bursts (20%).
  - `replay`: mixes sustained early replay (55%), finite `16–42 s` delay-only replay (27%), and late courtyard replay (18%).
  - `unauthorized_cmd`: mixes vulnerable targets (`target_requires_auth = False`, 55%), authenticated targets (`target_requires_auth = True`, 30%), and late hijack attempts (15%).

---

## 7. Quantitative Findings & Baseline Comparison (All Values Simulated)

Results below were generated directly by `python run_experiments.py --trials 30 --seed 1000 --out results` (`180` simulated trials; full dataset in `results/summary.json` and `results/trials.csv`).

### 7.1 Per-Scenario Performance Measures (PDF §8 — Simulated)

| Scenario (`N = 30` each) | Comp % | Total Disr % | Safe Disr % (Success) | Safety Breach % | Outcomes (`C / I / D / L`) | Mean Comp Time | Mean Max `e(k)` | Mean Max Dev | RMSE Dev | Mean Pre-Delay | Mean Post-Delay |
|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|
| **`baseline`** | 100.0% | 0.0% | 0.0% | 0.0% | `30 / 0 / 0 / 0` | 40.47 s | 1.69 m | 17.99 m | 5.98 m | n/a | n/a |
| **`benign_noisy`** | 93.3% | 6.7% | 3.3% | 3.3% | `28 / 1 / 0 / 1` | 62.31 s | 4.13 m | 18.03 m | 6.53 m | n/a | n/a |
| **`gnss_spoofing`** | 30.0% | 70.0% | **56.7%** | **13.3%** | `9 / 4 / 17 / 0` | 94.93 s | 52.88 m | 45.60 m | 32.72 m | 8.21 s | 1.05 s |
| **`comms_dos`** | 33.3% | 66.7% | **66.7%** | **0.0%** | `10 / 20 / 0 / 0` | 41.83 s | 1.68 m | 7.97 m | 2.82 m | 7.60 s | 1.62 s |
| **`replay`** | 33.3% | 66.7% | **66.7%** | **0.0%** | `10 / 0 / 0 / 20` | 45.24 s | 1.68 m | 9.75 m | 3.29 m | 10.09 s | 0.40 s |
| **`unauthorized_cmd`** | 43.3% | 56.7% | **56.7%** | **0.0%** | `13 / 14 / 3 / 0` | 40.52 s | 1.68 m | 23.84 m | 15.41 m | 8.95 s | 0.10 s |

*(Outcome legend: `C = completed`, `I = interrupted`, `D = diverted`, `L = delayed`. Pre-Delay = threat ID to effect launch; Post-Delay = effect launch to first verified monitoring inconsistency. Note: nominal `baseline` Max Dev of `17.99 m` reflects the controlled `18 m` vertical touchdown from `(0, 0, 18) m` down onto the `(0, 0, 0) m` green `H` helipad.)*

### 7.2 Anomaly / Effect Detection Confusion Matrix (`180` Simulated Trials)

Evaluated across `120` ground-truth attack trials (`gnss_spoofing`, `comms_dos`, `replay`, `unauthorized_cmd`) versus `60` ground-truth non-attack trials (`baseline`, `benign_noisy`):

| | Predicted: Anomaly Flagged | Predicted: Nominal |
|---|---:|---:|
| **Actual: Cyberattack Active (`120`)** | **TP = 114** | **FN = 6** |
| **Actual: Benign / No-Attack (`60`)** | **FP = 7** | **TN = 53** |

- **Accuracy:** `92.8%` (`167 / 180`) [SIMULATED]
- **Precision:** `94.2%` (`114 / 121`) [SIMULATED]
- **Recall (True Positive Rate):** `95.0%` (`114 / 120`) [SIMULATED]
- **F1-Score:** `94.6%` [SIMULATED]
- **False Positive Rate (FPR):** `11.7%` overall (`7 / 60` benign trials; `23.3%` within harsh `benign_noisy` industrial trials, `0.0%` in `baseline`) [SIMULATED]

### 7.3 Visual Comparison Figures (Simulated)

![Trajectory Comparison](../results/charts/trajectory_comparison.svg)

![Position Disagreement e(k) Time Series](../results/charts/ek_timeseries.svg)

![Scenario Outcome Metrics](../results/charts/outcome_metrics.svg)

![Anomaly Detection Confusion Matrix](../results/charts/confusion_matrix.svg)

### 7.4 Key Analytical Findings
1. **Effectiveness vs. Physical Safety Trade-Off in GNSS Spoofing:** GNSS spoofing achieved the highest total mission disruption (`70.0%`), steering `17 / 30` runs cleanly into open South/Northwest corridors (`diverted`, mean max deviation `45.60 m`, mean max $e(k) = 52.88\text{ m}$). However, when `auto_safety_abort` was disabled under aggressive step biases (`4 / 30` trials = `13.3%`), the misled controller drove the physical UAV into `Reactor-A` (`24 m` tower), below `2.0 m` altitude, or past the `150 m` perimeter—proving that **total disruption (`70.0%`) overstates defender success unless unsafe breaches are subtracted (`56.7%` safe disruption)**.
2. **Stealthy Spoofing & False Negatives (`FN = 6`):** All `6` false negatives occurred during stealthy low-bias GNSS spoofing (`2.4–4.1 m` offset), which stayed below the `4.5 m` sustained $e(k)$ threshold. Crucially, biases small enough to evade monitoring were also too small to pull the UAV outside the helipad alignment zone—illustrating a fundamental attacker/defender trade-off between *stealth* and *physical diversion authority*.
3. **Reliability of Failsafe-Inducing C2 Effects (`Comms DoS` & `Replay`):** Both `comms_dos` and `replay` achieved **`66.7%` safe disruption with `0.0%` safety breaches**. Full C2 blackouts (`≥ 5 s`) deterministically triggered onboard `CONTINGENCY_RTH`, whereas mild partial packet loss, short bursts (`< 4.4 s`), and finite-window replays (`16–42 s`) merely delayed target arrival (`45.24 s` mean completion under temporary replay vs. `40.47 s` baseline).
4. **False Alarms Under Benign Industrial Interference (`FP = 7`):** In `benign_noisy` control runs, transient industrial metal-structure GNSS multipath bursts and RF shadowing triggered `7` inconsistency alerts (`11.7%` overall FPR) even though no cyberattack occurred—confirming **PDF §6** that threshold alerts represent *inconsistencies* requiring operator/authorization gating rather than proof of hostile interference. Because `authorized_uav = True` blocked the decision gate, no counter-UAV attack was ever launched against friendly noisy flights (`93.3%` completed cleanly; 1 severe multipath run delayed and 1 clipped a safety limit).
5. **Impact of C2 Command Authentication:** Under `unauthorized_cmd`, vulnerable UAVs (`target_requires_auth = False`) were disrupted (`56.7%`, including `14` `RTH`/`HOVER` interruptions and `3` `UNAUTH_DIVERT` diversions), whereas hardened UAVs enforcing packet authentication rejected `100%` of forged commands and completed their missions—showing that cryptographic C2 authentication completely defeats unauthenticated takeover attempts.

---

## 8. Safety, Legal Boundaries, Unintended Risks & Modeling Limitations

### 8.1 Unintended Risks & Responsible Engineering Safeguards (PDF §9)
- **Risk 1 — Uncontrolled Obstacle Collision or Fly-Away Under Spoofing:** Pushing perceived position in one direction accelerates the physical drone in the opposite direction. *Safeguard implemented:* `CounterUAVDecisionModule` enforces a pre-intervention margin check (`|x|, |y| ≤ 135 m`), blocks intervention during any active safety envelope violation, and executes `SAFETY_AUTO_ABORT` (`15 m` inside the `150 m` boundary) to halt spoofing before perimeter breach.
- **Risk 2 — Targeting Authorized / Friendly Aircraft Due to False Alarms:** Multipath and RF fades produced an `11.7%` simulated FPR. *Safeguard implemented:* Hard IFF/authorization check (`authorized_uav` gate) prevents arming or launching counter-effects against authorized flights regardless of sensor noise.
- **Risk 3 — Sudden C2 Loss Over Bystanders:** Abrupt link loss on an aircraft without failsafes could cause a crash. *Safeguard implemented:* Explicit separation of the `100×100 m` security zone from the `300×300 m` physical safety envelope, plus onboard `2 s` hover / `5 s` RTH failsafe modeling.

### 8.2 Modeling & Verification Limitations
1. **Offline Synthetic Channels:** RF propagation, antenna patterns, Doppler, GNSS correlator lock loops, and cryptographic protocols are abstracted as deterministic software transforms at `10–25 Hz`.
2. **Geographic Reconstruction Limits:** Port Said footprints (`port-said-world.json`, © OpenStreetMap contributors, ODbL 1.0) use deterministic `3–7` floor height estimates for `707` of `711` buildings, flat `z = 0` coastal ground, and an inelastic polygon contact model without structural crash aerodynamics.
3. **Hardware-in-the-Loop & Classroom Network Limits:** Browser gamepad support and the 2-laptop `/lab.html` paired session were verified via automated synthetic/loopback tests (`69 / 69` passing tests); physical USB/Bluetooth controllers and classroom Wi-Fi client-isolation/firewall rules must be checked on the presentation hardware prior to live demonstration.

---

## 9. Reproducibility Instructions

```bash
# 1. Regenerate the exact 180-trial simulated dataset & 4 SVG charts in results/
python run_experiments.py --trials 30 --seed 1000 --out results

# 2. Run all 69 unit, physics, collision, gating, launcher, and paired-lab API tests
python -m unittest discover -s tests -v

# 3. Launch the offline 5-workspace 3D GUI (defaults to New York I-95; switchable to Port Said; add --lan for 2-laptop Paired Lab)
python run_gui.py --port 8765
```

