# New York I-95 Architecture and Attack Flowcharts

All diagrams describe offline software effects. No real UAV, RF link, GNSS
receiver, or third-party system is targeted.

## Five-module architecture and shared world

```mermaid
flowchart LR
    GEO["New York I-95 mesh-derived ENU world"] --> UAV["1. Target UAV: 6-DoF physics, sensing, navigation, C2, control, motors"]
    GEO --> SAFE["5. Safety and evaluation: geofences, physical limits, metrics"]
    EFFECT["3. Synthetic effect simulator"] -->|"GNSS / C2 transforms"| UAV
    UAV --> BUS["Telemetry and event bus"]
    BUS --> MON["2. Monitoring: e(k), loss, freshness, auth"]
    BUS --> DEC["4. Counter-UAV decision: gate, timeline, auto-abort"]
    BUS --> SAFE
    BUS --> UI["Web UI: Flight Studio, Attack Lab, Live Monitor, Results, Lab & Settings"]
    MON -->|"Alerts and status"| DEC
    SAFE -->|"Breaches and margins"| DEC
    DEC -->|"Arm / apply / stop / auto-abort"| EFFECT

    classDef world fill:#f1f5f9,stroke:#475569,color:#0f172a
    classDef uav fill:#eff6ff,stroke:#2563eb,color:#0f172a
    classDef effect fill:#fff7ed,stroke:#ea580c,color:#0f172a
    classDef monitor fill:#f5f3ff,stroke:#7c3aed,color:#0f172a
    classDef decision fill:#eef2ff,stroke:#4338ca,color:#0f172a
    classDef safety fill:#fef2f2,stroke:#dc2626,color:#0f172a
    classDef bus fill:#f8fafc,stroke:#64748b,color:#0f172a

    class GEO world
    class UAV uav
    class EFFECT effect
    class MON monitor
    class DEC decision
    class SAFE safety
    class BUS,UI bus
```

## Internal target UAV CPS layers and attack injection points

```mermaid
flowchart LR
    C2["C2 / Waypoint or Pilot Input"] -->|"Comms DoS / Replay / Unauth Cmd"| RX["Communications Receiver and Boolean Auth Check"]
    RX -->|"Accepted target or velocity"| CTRL["Guidance and Cascaded Attitude Controller (PID)"]
    RX -->|"Link, sequence, freshness, auth"| OUT["Monitoring, Safety and 3D Renderer"]
    GNSS["Synthetic GNSS Receiver"] -->|"GNSS Spoofing Bias"| NAV["Navigation Estimator p_reported(k)"]
    NAV -->|"p_reported(k)"| CTRL
    NAV -->|"p_reported(k)"| OUT
    CTRL --> MIX["4-Motor Mixer and ESC Actuation"]
    MIX --> PHYS["6-DoF Rigid-Body Dynamics, Wind and Collisions"]
    PHYS -->|"Ground-truth p_reference(k)"| GNSS
    PHYS -->|"p_reference(k) and state"| OUT

    classDef input fill:#f1f5f9,stroke:#475569,color:#0f172a
    classDef cyber fill:#fff7ed,stroke:#ea580c,color:#0f172a
    classDef control fill:#eff6ff,stroke:#2563eb,color:#0f172a
    classDef plant fill:#ecfdf5,stroke:#059669,color:#0f172a
    classDef obs fill:#f5f3ff,stroke:#7c3aed,color:#0f172a

    class C2,GNSS input
    class RX,NAV cyber
    class CTRL,MIX control
    class PHYS plant
    class OUT obs
```

## GPS spoofing

```mermaid
flowchart TD
    A["Unauthorized UAV identified"] --> B{"Authorization and safety gate"}
    B -->|"Fail"| X["Block effect and log AUTH_SAFETY_BLOCKED"]
    B -->|"Pass: arm then apply"| C["Inject synthetic step or ramp GNSS bias"]
    C --> D["Navigation estimate p_reported(k) shifts"]
    D --> E["Guidance drives physical 6-DoF rotor response"]
    E --> F["Monitor e(k), trajectory and physical limits (NAV_INCONSISTENCY)"]
    F --> G["Record EFFECT_VERIFIED; proactive auto_safety_abort if near safety limit, or Stop & Restore"]
    G --> H["Assess mission outcome, path deviation and independent safety state"]

    classDef gate fill:#eef2ff,stroke:#4338ca,color:#0f172a
    classDef block fill:#fef2f2,stroke:#dc2626,color:#0f172a
    classDef effect fill:#fff7ed,stroke:#ea580c,color:#0f172a
    classDef uav fill:#eff6ff,stroke:#2563eb,color:#0f172a
    classDef monitor fill:#f5f3ff,stroke:#7c3aed,color:#0f172a
    classDef outcome fill:#f1f5f9,stroke:#475569,color:#0f172a

    class A,B gate
    class X block
    class C effect
    class D,E uav
    class F,G monitor
    class H outcome
```

## Communication loss / DoS

```mermaid
flowchart TD
    A["Unauthorized UAV identified"] --> G0{"Authorization and safety gate"}
    G0 -->|"Fail"| X["Block effect and log AUTH_SAFETY_BLOCKED"]
    G0 -->|"Pass: arm then apply"| B["Synthetic C2 packet loss, burst drops, delay, or blackout"]
    B --> C["Monitor loss rate, link silence and message age (LINK_DEGRADATION)"]
    C --> D{"Continuous C2 silence"}
    D -->|"Under 2 s or partial"| G["Degraded guidance may continue"]
    D -->|"2 s to under 5 s"| E["Hover contingency (CONTINGENCY_HOVER)"]
    D -->|"5 s or more"| F["Return to launch (CONTINGENCY_RTH)"]
    E -->|"Silence reaches 5 s"| F
    E --> H["Record EFFECT_VERIFIED; auto-abort if unsafe (interactive C2 recovers when clean)"]
    F --> H
    G --> H
    H --> I["Assess mission outcome and independent safety state"]

    classDef gate fill:#eef2ff,stroke:#4338ca,color:#0f172a
    classDef block fill:#fef2f2,stroke:#dc2626,color:#0f172a
    classDef effect fill:#fff7ed,stroke:#ea580c,color:#0f172a
    classDef uav fill:#eff6ff,stroke:#2563eb,color:#0f172a
    classDef monitor fill:#f5f3ff,stroke:#7c3aed,color:#0f172a
    classDef outcome fill:#f1f5f9,stroke:#475569,color:#0f172a

    class A,G0,D gate
    class X block
    class B effect
    class E,F,G uav
    class C,H monitor
    class I outcome
```

## Replay

```mermaid
flowchart TD
    A["Record clean C2 history; unauthorized UAV identified"] --> G0{"Authorization and safety gate"}
    G0 -->|"Fail"| X["Block effect and log AUTH_SAFETY_BLOCKED"]
    G0 -->|"Pass: arm then apply"| C["Loop historical C2 window instead of live packets (0% packet loss)"]
    C --> D["UAV executes stale waypoints or recorded pilot inputs"]
    C --> E["Monitor stale timestamps and non-monotonic sequence (STALE_MESSAGE, not link loss)"]
    E --> G["Record EFFECT_VERIFIED and defensive decision; proactive auto_safety_abort if unsafe"]
    D --> F["Resume live C2 after duration_s or Stop & Restore; assess outcome and safety"]
    G --> F

    classDef gate fill:#eef2ff,stroke:#4338ca,color:#0f172a
    classDef block fill:#fef2f2,stroke:#dc2626,color:#0f172a
    classDef effect fill:#fff7ed,stroke:#ea580c,color:#0f172a
    classDef uav fill:#eff6ff,stroke:#2563eb,color:#0f172a
    classDef monitor fill:#f5f3ff,stroke:#7c3aed,color:#0f172a
    classDef outcome fill:#f1f5f9,stroke:#475569,color:#0f172a

    class A,G0 gate
    class X block
    class C effect
    class D uav
    class E,G monitor
    class F outcome
```

## Unauthorized command

```mermaid
flowchart TD
    A["Unauthorized UAV identified"] --> G0{"Authorization and safety gate"}
    G0 -->|"Fail"| X["Block effect and log AUTH_SAFETY_BLOCKED"]
    G0 -->|"Pass: arm then apply"| B["Inject forged C2 frame with authenticated=False at 1 Hz (0% packet loss)"]
    B --> C{"Boolean target_requires_auth model"}
    C -->|"True (auth enabled)"| D["Reject forged frame (UNAUTH_CMD_REJECTED); preserve concurrent legitimate C2"]
    D --> M1["Monitor logs UNAUTH_COMMAND and UNAUTH_ATTEMPT_OBSERVED; status holds SUSPICIOUS"]
    M1 --> R1["UAV continues mission uninterrupted"]
    C -->|"False (auth disabled)"| E["Accept forged frame (UNAUTH_CMD_ACCEPTED); execute RTH / HOVER / DIVERT"]
    E --> M2["Monitor logs UNAUTH_COMMAND and EFFECT_VERIFIED; proactive auto_safety_abort if enabled"]
    M2 --> R2["Restore pilot/guided control on duration expiry, SAFETY_AUTO_ABORT, or Stop & Restore"]
    R1 --> F["Assess mission outcome, path deviation and independent safety state"]
    R2 --> F

    classDef gate fill:#eef2ff,stroke:#4338ca,color:#0f172a
    classDef block fill:#fef2f2,stroke:#dc2626,color:#0f172a
    classDef effect fill:#fff7ed,stroke:#ea580c,color:#0f172a
    classDef safeok fill:#ecfdf5,stroke:#059669,color:#0f172a
    classDef uav fill:#eff6ff,stroke:#2563eb,color:#0f172a
    classDef monitor fill:#f5f3ff,stroke:#7c3aed,color:#0f172a
    classDef outcome fill:#f1f5f9,stroke:#475569,color:#0f172a

    class A,G0,C gate
    class X block
    class B effect
    class D,R1 safeok
    class E,R2 uav
    class M1,M2 monitor
    class F outcome
```

This command model demonstrates acceptance/rejection logic, not a cryptographic
protocol implementation or proof of operational security.

## 6. Bonus Hardware-in-the-Loop Phone-as-UAV Architecture (`[SIMULATED]`)

```mermaid
flowchart TB
    P["Samsung S21 App (Kotlin Views · Dark/Light)<br/>RAW Accel / Gyro / GameRotationVector / Mag"]
    T["Plain Data Transport (Zero Attack Logic)<br/>BLE GATT (SERVICE_UUID + Name + Token, MTU/Chunking)<br/>or USB WebSocket Backup (adb reverse :8766) or Emulator"]
    CH["In-Memory Channel: phone_sensors<br/>Pure Python PhoneSensorReplayHook (Act 1)"]
    PP["PhonePilot (ARM Neutral, 5° Deadzone,<br/>g·tan(θ) Tilt→Vel, Gravity-Aligned Yaw, Failsafe)"]
    SIM["Existing AERIS 6-DoF Simulator (PILOT Mode)<br/>Controller · Attacks · Monitor · Decision · Safety"]
    UI["AERIS 3D WebGL 2 UI (NY I-95)<br/>Real UAV + Ghost Hand-Intended Drone + Phone HIL Panel"]
    SH["Showcase State Machine<br/>DISPLAY_FRAME (~10 Hz): PERCEIVED + [SIM] GNSS + Arrow + Banner"]

    P -->|"SENSOR_SAMPLE (~25 Hz, 71 B)"| T
    T --> CH
    CH -->|"PERCEIVED samples"| PP
    PP -->|"PILOT_VEL + seq/ts meta"| SIM
    SIM --> UI
    SIM --> SH
    CH -->|"RAW vs PERCEIVED"| SH
    SH -->|"DISPLAY_FRAME (101 B)"| T
    T --> P

    classDef phone fill:#ecfdf5,stroke:#059669,color:#0f172a
    classDef pipe fill:#f1f5f9,stroke:#475569,color:#0f172a
    classDef effect fill:#fff7ed,stroke:#ea580c,color:#0f172a
    classDef uav fill:#eff6ff,stroke:#2563eb,color:#0f172a
    classDef ui fill:#f5f3ff,stroke:#7c3aed,color:#0f172a

    class P phone
    class T pipe
    class CH effect
    class PP,SIM uav
    class UI,SH ui
```

### 6a. Phone HIL Act 1 — Replay on `phone_sensors`

```mermaid
flowchart TD
    A["1. Connect allowlisted S21 (SERVICE_UUID + Name + Token)<br/>Clock paused in Standby; live HSI arrow active"] --> B["2. Press Arm Flight<br/>Capture neutral pose & start flight clock"]
    B --> C["3. Bank LEFT (~3.5 s progress bar)<br/>Clean left-bank samples tagged in memory"]
    C --> D["4. Level & tilt FORWARD toward arrow<br/>Fly virtual UAV inside 210 m threat zone"]
    D --> E["5. THREAT_IDENTIFIED → AUTH_SAFETY_PASSED → EFFECT_LAUNCHED"]
    E --> F["In-memory PhoneSensorReplayHook loops recorded left bank<br/>perceived(t) = raw(t - delta), original seq & t_measured kept"]
    F --> G["User holds FORWARD (green HAND dot UP)<br/>Amber UAV ring snaps LEFT; 3D UAV diverts while ghost flies forward"]
    F --> H["Monitoring raises STALE_MESSAGE → EFFECT_VERIFIED"]
    G --> I["Outcome: DIVERTED · Safety verdict: SAFE [SIMULATED]"]
    H --> I
```

### 6b. Phone HIL Act 2 — Unauthorized Command (`auth=OFF` vs. `auth=ON`)

```mermaid
flowchart TD
    A["1. Press Arm Flight & tilt FORWARD toward arrow"] --> B["2. Enter 210 m threat zone<br/>THREAT_IDENTIFIED → AUTH_SAFETY_PASSED → EFFECT_LAUNCHED"]
    B --> C["Inject forged DIVERT frame (authenticated=False, 1 Hz) on cmd_uplink"]
    C --> D{"target_requires_auth?"}
    D -->|"False (auth = OFF)"| E["UNAUTH_CMD_ACCEPTED · Red HIJACKED reticle<br/>UAV diverts safely to (-520,-520,98); ghost tracks hand"]
    E --> F["Monitor logs UNAUTH_COMMAND + EFFECT_VERIFIED<br/>Outcome: DIVERTED · SAFE [SIMULATED]"]
    D -->|"True (auth = ON)"| G["UNAUTH_CMD_REJECTED · Emerald BLOCKED reticle<br/>Genuine PhonePilot commands preserved"]
    G --> H["Monitor logs UNAUTH_COMMAND + UNAUTH_ATTEMPT_OBSERVED<br/>User flies to refinery · Outcome: COMPLETED · SAFE [SIMULATED]"]
```
