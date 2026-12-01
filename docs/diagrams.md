# CCY4301 Architecture Block Diagrams & Attack Flowcharts

> **SIMULATION ONLY — OFFLINE SYNTHETIC CPS MODEL.**  
> All diagrams below describe the offline software-simulated cyber-physical system implemented in `anti_drone/` for **AERIS — Port Said Flight Lab (CCY4301)**. No real UAVs, RF hardware, GNSS signals, or external networks are targeted.

---

## 1. System Architecture Block Diagram (5 Required PDF Modules + UAV CPS Subsystems)

```mermaid
flowchart LR
    subgraph GEO["Shared Offline Port Said World (geography.py)"]
        WORLD["port-said-world.json (31.265N, 32.302E ENU Origin, 711 OSM Footprints + 5 Campus Structures)"]
    end

    subgraph UAV["1. Target UAV Simulator (CPS Subsystems)"]
        PHY["Actuation & 6-DoF Physics (RigidBody6DoFUAVBackend: Newton-Euler + 4-Motor ESC Mixer + Wind)"]
        SNS["Sensing & Navigation Estimator (Complementary IMU + GNSS Filter -> p_reported)"]
        CTL["Guidance & Control (UAVNavigationAndGuidance: Manual PILOT, Autonomous Waypoints, Hover/RTH Failsafes, Auth Check)"]
        PHY -->|"Ground-truth state & p_reference(k)"| SNS
        SNS -->|"Estimated position p_reported(k)"| CTL
        CTL -->|"Velocity & yaw commands u(k)"| PHY
    end

    ATK["3. Cyberattack-Effect Simulator (Closed-Loop Software Transforms: Spoof, DoS, Replay, Unauth Cmd)"]
    BUS["Telemetry & Event Bus (Shared State Store, p_reference vs p_reported, Alerts & Event Log)"]
    MON["2. Monitoring Module (Position Disagreement e(k), Link Health/Loss, Freshness & Inconsistency Alerts)"]
    DEC["4. Counter-UAV Decision Module (Phase 1 Threat/Auth/Safety Gate, Phase 2 Verification & Outcome Classifier)"]
    SAF["5. Safety & Evaluation Module (100x100m Protected Zone vs 300x300m Safety Envelope, Clearance & Monte Carlo Metrics)"]

    WORLD -->|"Shared collision polygons & ENU/WGS84"| PHY
    WORLD -->|"2.0 m obstacle clearance bounds"| SAF
    ATK -->|"Synthetic GNSS bias / noise"| SNS
    ATK -->|"Synthetic C2 drop / delay / replay / unauth"| CTL
    PHY -->|"p_reference(k), attitude, RPMs"| BUS
    CTL -->|"p_reported(k), flight_mode, C2 status"| BUS
    BUS --> MON
    BUS --> DEC
    BUS --> SAF
    DEC -->|"1. Arm / 2. Apply / Stop / Auto-Safety-Abort"| ATK
```

---

## 2. Closed-Loop 5-Workspace GUI & Paired-Lab Integration Diagram

```mermaid
flowchart TD
    subgraph CORE["Python Offline CPS Simulation Core (anti_drone/)"]
        LOOP["25 Hz Live Loop / Fixed-Seed Monte Carlo Runner (SimulationEngine)"]
        MODULES["5 CPS Modules: Target UAV + Monitoring + Cyber-Effect + Decision + Safety/Eval"]
        STORE["TelemetryEventBus & SimulationControllerState (Thread-Safe REST State)"]
        LOOP --> MODULES
        MODULES <--> STORE
    end

    subgraph HOST["Host 5-Workspace Offline Browser GCS (127.0.0.1:8765)"]
        W1["01 Flight Studio: WebGL 2.0 Port Said 3D Scene + MapLibre 3D Map + Launch Picker + WASD/Gamepad"]
        W2["02 Attack Lab: GPS Spoofing, Comms DoS, Replay, Unauthorized Command Cards (Strict Configure -> 1. Arm -> 2. Apply -> Stop)"]
        W3["03 Live Monitor: 6-Step Dual-Phase Timeline, Protected vs Safety Boundaries, e(k) & Link Plots, Alerts"]
        W4["04 Results: Monte Carlo Suite, Safe Disruption vs Safety Breach, 2x2 Confusion Matrix, SVG/CSV/JSON Exports"]
        W5["05 Lab & Settings: Scripted CCY4301 Presets, Seed/Speed Controls, LAN Pairing & Modeling Limits"]
    end

    subgraph LAB["Optional Paired Classroom Companion (/lab.html on Private LAN)"]
        COMP["Authenticated 15-Min Token Session (Scoped Strictly to 3 Core Synthetic Effects + Forced Auto-Safety-Abort)"]
    end

    W1 -->|"POST /api/control (start_session, pilot_input, waypoints)"| STORE
    W2 -->|"POST /api/attack (configure, authorize_arm, launch, stop)"| STORE
    W4 -->|"POST /api/evaluate & GET /api/charts/*.svg"| STORE
    W5 -->|"POST /api/lab/pair (host loopback only)"| STORE
    STORE -->|"GET /api/state (ENU + Lat/Lon telemetry, alerts, timeline)"| W1
    STORE -->|"GET /api/state"| W3
    COMP -->|"POST /api/lab/attack & GET /api/lab/state (X-Aeris-Lab-Token)"| STORE
```

---

## 3. GNSS / GPS Spoofing Flowchart

```mermaid
flowchart TD
    A["Trial / Flight Active: Unauthorized UAV Approaches Restricted Site"] --> B["Phase 1: Threat Identified (radial <= 125 m) & Auth/Safety Pre-Check"]
    B -->|"Blocked (Authorized UAV or Active Safety Breach)"| B1["Gate = BLOCKED; Counter-Effect Prevented"]
    B -->|"Authorized & Armed"| C["Activate GNSS Spoofing at t_start (Step or Ramp Bias delta_p)"]
    C --> D["Inject Synthetic Offset into Simulated GNSS Receiver"]
    D --> E["Complementary Estimator Updates Corrupted p_reported(k)"]
    E --> F["Closed-Loop Guidance Reacts (Waypoint Error or Pilot POSHOLD Anchor Pull)"]
    F --> G["Physical 6-DoF UAV Drifts Off Planned Route Without Teleportation"]
    G --> H{"Monitoring: e(k) = ||p_rep - p_ref|| > 4.5 m for >= 0.5 s?"}
    H -->|"Yes"| I["Emit NAV_INCONSISTENCY Alert (Flagged as Inconsistency, Not Proof)"]
    H -->|"No (e.g. Stealthy Low-Bias Spoof)"| J["Remains Unflagged (Potential False Negative)"]
    I --> K{"Approaching Outer Perimeter (135 m) or Safety Breach?"}
    J --> K
    K -->|"Yes & auto_safety_abort = True"| L["Trigger SAFETY_AUTO_ABORT & Halt Spoofing Effect"]
    K -->|"No"| M["Continue Closed-Loop Observation Until Stop or T_max"]
    L --> N["Classify Mutually Exclusive Outcome (diverted / delayed / interrupted / completed) & Record safety_breach"]
    M --> N
```

---

## 4. Communication DoS / Jamming Effect Flowchart

```mermaid
flowchart TD
    A["Trial / Flight Active: UAV Operating Over Simulated C2 Link"] --> B["Phase 1: Threat Identified & Auth/Safety Pre-Check"]
    B -->|"Passed & Armed"| C["Activate Software Comms DoS (Blackout, Gilbert-Elliott Burst Drop, or Latency Queue)"]
    C --> D["Filter Outgoing C2 Waypoint or Pilot Stick Packets in Software"]
    D --> E{"Continuous C2 Link Silence >= 2.0 s?"}
    E -->|"No (< 2.0 s, Partial Drop/Latency)"| F["Degraded Guidance Continues With Delayed/Burst-Faded Updates"]
    E -->|"2.0 s <= Silence < 5.0 s"| G["UAV Aborts Landing & Enters CONTINGENCY_HOVER (Holds Position)"]
    E -->|"Silence >= 5.0 s"| H["UAV Latches CONTINGENCY_RTH (Flies Back Toward Launch Point)"]
    D --> I{"Monitoring: Loss > 35%, Silence >= 1.5 s, or Non-Replay Latency >= 1.5 s?"}
    I -->|"Yes"| J["Emit LINK_DEGRADATION (+ STALE_MESSAGE if Latency >= 1.95 s)"]
    I -->|"No"| K["Link Status Nominal / Suspicious"]
    F --> L{"Effect Stopped Live in Pilot Mode?"}
    G --> L
    H --> L
    L -->|"Yes"| M["Clear Contingency Latches & Restore Live Pilot C2 Control"]
    L -->|"No (Scripted Trial Ends)"| N["Classify Outcome (interrupted / delayed / completed) & Verify Safety Envelope"]
```

---

## 5. Replay Attack Flowchart

```mermaid
flowchart TD
    A["Normal Flight Prior to Intervention: Clean C2 Packets Recorded in Rolling Buffer"] --> B["Phase 1: Threat Identified & Auth/Safety Pre-Check"]
    B -->|"Passed & Armed"| C["Capture Historical C2 Clip from Window [t_start - delta_t, t_start)"]
    C --> D["Replace Live C2 Stream With Looped Historical Command Packets"]
    D --> E["UAV Controller Executes Outdated Waypoint Targets or Past Pilot Inputs"]
    E --> F["Physical UAV Stalls on Earlier Segment or Repeats Old Maneuvers"]
    D --> G{"Monitoring: seq <= prev_seq or msg_age >= 1.95 s for >= 0.4 s? (0% Packet Drop)"}
    G -->|"Yes"| H["Emit STALE_MESSAGE Freshness Inconsistency Alert (No False LINK_DEGRADATION)"]
    G -->|"No (Very Brief / Late Window)"| I["No Alert Emitted"]
    F --> J{"Effect Expires Before Deadline T_max (120 s)?"}
    J -->|"Yes & UAV Resumes to Target"| K["Mission Delayed Then Completed (Outcome: completed)"]
    J -->|"No (Sustained Until T_max)"| L["Target Not Completed (Outcome: delayed or diverted) & Check safety_breach"]
```

---

## 6. 4th Scenario — Unauthorized-Command Flowchart (Attack Lab & Batch Evaluation)

```mermaid
flowchart TD
    A["Flight / Evaluation Trial: UAV Approaching Protected Site"] --> B["Phase 1: Threat Identified & Auth/Safety Pre-Check"]
    B -->|"Passed & Armed"| C["Inject Forged CommandPacket at 1 Hz (RTH / HOVER / DIVERT, authenticated = False, 0% Drop)"]
    C --> D["Monitoring Observes Unauthenticated Frame -> Emits CRITICAL UNAUTH_COMMAND Alert"]
    C --> E{"Target UAV Enforces Command Authentication (target_requires_auth)?"}
    E -->|"True (Hardened Target)"| F["Controller Logs UNAUTH_CMD_REJECTED & Ignores Forged Frame (Emerald Auth Shield)"]
    E -->|"False (Vulnerable Target)"| G["Controller Logs UNAUTH_CMD_ACCEPTED, Aborts Landing & Enters RTH / HOVER / UNAUTH_DIVERT"]
    F --> H["UAV Continues Planned Route -> Outcome: completed (Demonstrates Auth Defense)"]
    G --> I["UAV Aborts/Diverts -> Outcome: interrupted or diverted & Check safety_breach"]
```
