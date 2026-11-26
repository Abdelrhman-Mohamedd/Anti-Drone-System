# CCY4301 Architecture Block Diagrams & Attack Flowcharts

All diagrams below describe the **offline simulated CPS model** implemented in `anti_drone/`.

---

## 1. System Architecture Block Diagram (5 PDF Modules + UAV CPS Subsystems)

```mermaid
flowchart LR
    subgraph UAV["Target UAV Simulator (CPS Subsystems)"]
        PHY["Actuation & Physics<br/>(DeterministicUAVBackend / AirSimAdapter)"]
        SNS["Navigation & Sensing<br/>(GNSS Estimator + IMU/Velocity)"]
        CTL["Guidance & Control<br/>(UAVNavigationAndGuidance + Contingency)"]
        PHY -->|"Ground-truth p_reference(k)"| SNS
        SNS -->|"p_reported(k)"| CTL
        CTL -->|"Velocity & Yaw u(k)"| PHY
    end

    ATK["Cyberattack-Effect Simulator<br/>(Closed-Loop Software Transforms)"]
    BUS["Telemetry & Event Bus<br/>(Shared State + Chronological Log)"]
    MON["Monitoring Module<br/>(e(k), Link Health, Freshness, Alerts)"]
    DEC["Counter-UAV Decision Module<br/>(Auth/Safety Gate, Timeline, Outcome)"]
    SAF["Safety & Evaluation Module<br/>(Protected Zone vs. Safety Envelope, Metrics)"]
    GUI["3-Tab Offline GUI<br/>(Tab 1 Control | Tab 2 Counter-UAV | Tab 3 Eval)"]

    ATK -->|"Spoofed GNSS / DoS Drop / Replay / Unauth Cmd"| SNS
    ATK -->|"C2 Link Transform"| CTL
    PHY -->|"p_reference(k)"| BUS
    CTL -->|"p_reported(k), mode, link"| BUS
    BUS --> MON
    BUS --> DEC
    BUS --> SAF
    DEC -->|"Arm / Launch / Auto-Abort"| ATK
    MON --> GUI
    DEC --> GUI
    SAF --> GUI
```

---

## 2. GNSS / GPS Spoofing Flowchart

```mermaid
flowchart TD
    A["Start Trial: Unauthorized UAV Enters Site"] --> B["Threat Identified & Auth/Safety Pre-Check"]
    B -->|"Passed"| C["Activate GNSS Spoofing Effect at t_start"]
    C --> D["Inject Step or Ramp Bias Δp into p_reported(k)"]
    D --> E["UAV Guidance Computes Error e_ctrl = target - p_reported(k)"]
    E --> F["Controller Steers Physical UAV Off Planned Route"]
    F --> G{"Monitoring Checks e(k) = ||p_rep - p_ref|| > 4.5 m?"}
    G -->|"Sustained >= 0.5s"| H["Emit NAV_INCONSISTENCY Alert (Inconsistency, Not Proof)"]
    G -->|"No"| I["Continue Monitoring"]
    H --> J{"Safety Envelope Approached?"}
    J -->|"Yes"| K["Auto-Abort Effect (SAFETY_AUTO_ABORT)"]
    J -->|"No"| L["Hold Diversion Until T_max Expires"]
    K --> M["Classify Outcome (diverted / interrupted) & Log safety_breach"]
    L --> M
```

---

## 3. Communication DoS / Jamming Effect Flowchart

```mermaid
flowchart TD
    A["Start Trial: UAV Flies Offboard C2 Route"] --> B["Threat Identified & Auth/Safety Pre-Check"]
    B -->|"Passed"| C["Activate Software DoS Effect (Drop / Delay / Blackout)"]
    C --> D["C2 Command & Telemetry Packets Dropped or Delayed"]
    D --> E{"Link Silence Duration >= 2.0 s?"}
    E -->|"Yes (< 5.0 s)"| F["UAV Triggers CONTINGENCY_HOVER"]
    E -->|"Yes (>= 5.0 s)"| G["UAV Latches CONTINGENCY_RTH (Return to Launch)"]
    E -->|"No"| H["Degraded Tracking Continues"]
    D --> I["Monitoring Observes Packet Loss > 35% / Silence >= 1.5 s"]
    I --> J["Emit LINK_DEGRADATION Alert"]
    F --> K["Evaluate Mission Progress & Safety Envelope"]
    G --> K
    J --> K
    K --> L["Classify Outcome (interrupted / delayed) & Log Event"]
```

---

## 4. Replay Attack Flowchart

```mermaid
flowchart TD
    A["Pre-Attack Flight: C2 Packet History Recorded"] --> B["Threat Identified & Auth/Safety Pre-Check"]
    B -->|"Passed"| C["Capture Rolling Clip [t_start - Δt, t_start)"]
    C --> D["Loop & Replay Old Recorded C2 Packets to UAV"]
    D --> E["UAV Guidance Steers Toward Outdated Waypoint Target"]
    E --> F["UAV Stalls / Circles Outside Target Courtyard"]
    D --> G["Monitoring Checks Packet Timestamp Age & Sequence Monotonicity"]
    G -->|"age > 2.0s or seq <= prev_seq"| H["Emit STALE_MESSAGE Inconsistency Alert"]
    F --> I{"Reaches Final Target Before T_max?"}
    I -->|"No"| J["Classify Outcome (delayed / diverted) & Verify Safety Envelope"]
    I -->|"Yes"| K["Classify Outcome (completed)"]
```

---

## 5. Optional 4th Scenario — Unauthorized-Command Flowchart

```mermaid
flowchart TD
    A["Start Trial: UAV Approaching Protected Site"] --> B["Inject Unauthenticated Command Packet (authenticated=False)"]
    B --> C{"Target UAV Enforces Command Authentication?"}
    C -->|"target_requires_auth = True"| D["Reject Unauthenticated Command (UNAUTH_CMD_REJECTED)"]
    C -->|"target_requires_auth = False"| E["Accept Forged RTH / HOVER / DIVERT Command"]
    D --> F["UAV Continues Mission -> Outcome: completed"]
    E --> G["UAV Executes Forged Contingency -> Outcome: interrupted"]
    B --> H["Monitoring Emits UNAUTH_COMMAND Alert"]
```
