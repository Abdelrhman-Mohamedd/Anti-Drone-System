# New York I-95 Architecture and Attack Flowcharts

All diagrams describe offline software effects. No real UAV, RF link, GNSS
receiver, or third-party system is targeted.

## Five-module architecture, RF/tracker layers, and shared world

```mermaid
flowchart LR
    GEO["New York I-95 mesh-derived ENU world"] --> UAV["1. Target UAV: 6-DoF physics + 4S LiPo + Sensors + Joseph EKF + Controller"]
    GEO --> RF["2.45 GHz RF Channel: Friis FSPL, 3D NLOS, J/S, RF Capture, Downlink"]
    GEO --> TRK["Defender C-UAS Tracker: Site Radar/EO-IR LOS + Remote-ID RX"]
    GEO --> SAFE["5. Safety and evaluation: geofences, physical limits, crash, metrics"]
    EFFECT["3. Synthetic effect simulator (GNSS / RF / C2 transforms)"] -->|"GNSS spoof/meacon & C2 RF"| UAV
    RF -->|"J/S, capture margin, NLOS"| EFFECT
    RF -->|"Telemetry SNR / LOS"| TRK
    UAV -->|"Truth pos & Remote-ID"| TRK
    UAV --> BUS["Telemetry and event bus"]
    TRK -->|"p_radar & p_remote_id"| MON["2. Monitoring: e(k), loss, freshness, meaconing, auth"]
    BUS --> MON
    BUS --> DEC["4. Counter-UAV decision: gate, 0.30 s confirm delay, timeline, auto-abort"]
    BUS --> SAFE
    BUS --> LOG["Black-Box Session Logger (results/logs/*.log & *.jsonl)"]
    BUS --> UI["Web UI: Flight Studio, Attack Lab, Live Monitor, Results, Lab & Settings"]
    MON -->|"Alerts and status"| DEC
    SAFE -->|"Breaches, crash and margins"| DEC
    DEC -->|"Arm / apply / stop / auto-abort"| EFFECT

    classDef world fill:#f1f5f9,stroke:#475569,color:#0f172a
    classDef uav fill:#eff6ff,stroke:#2563eb,color:#0f172a
    classDef effect fill:#fff7ed,stroke:#ea580c,color:#0f172a
    classDef monitor fill:#f5f3ff,stroke:#7c3aed,color:#0f172a
    classDef decision fill:#eef2ff,stroke:#4338ca,color:#0f172a
    classDef safety fill:#fef2f2,stroke:#dc2626,color:#0f172a
    classDef bus fill:#f8fafc,stroke:#64748b,color:#0f172a

    class GEO world
    class UAV,RF uav
    class EFFECT effect
    class TRK,MON monitor
    class DEC decision
    class SAFE safety
    class BUS,LOG,UI bus
```

## Internal target UAV CPS layers and strict attack isolation boundaries

```mermaid
flowchart LR
    C2["Hostile GCS C2 (23 dBm)"] -->|"2.45 GHz RF + DoS / Replay / Unauth Capture"| RX["C2 Receiver, Optional Replay Protection & Boolean Auth"]
    RX -->|"Accepted target or vel (zero attack visibility)"| CTRL["Guidance, PosHold, Failsafes & LOW_BATTERY_RTH"]
    IMU["6-Axis MEMS IMU + Barometer + Magnetometer (unspoofable)"] --> EKF["Onboard Joseph-Form EKF + Mahony PI Attitude + Chi-Square NIS Gate"]
    GNSS["5 Hz GNSS Receiver (3D Urban Canyon / Overpass)"] -->|"GNSS Spoofing (pos + Doppler) or Meaconing"| EKF
    EKF -->|"Estimated pos, vel, attitude"| CTRL
    EKF -->|"Estimated vel & attitude"| MIX["50 Hz Inner PI Velocity + Attitude PD + 4-Motor Mixer + 4S LiPo"]
    CTRL -->|"Vel & yaw setpoint"| MIX
    MIX --> PHYS["6-DoF Rigid-Body Dynamics, Quadratic Drag, Wind, Collisions & Crash"]
    PHYS -->|"True state"| IMU
    PHYS -->|"True state"| GNSS
    PHYS -->|"True pos"| TRK["Defender Radar/EO-IR + Remote-ID -> Monitoring, Safety & 3D UI"]
    EKF -->|"Remote-ID broadcast (20 dBm downlink)"| TRK

    classDef input fill:#f1f5f9,stroke:#475569,color:#0f172a
    classDef cyber fill:#fff7ed,stroke:#ea580c,color:#0f172a
    classDef control fill:#eff6ff,stroke:#2563eb,color:#0f172a
    classDef plant fill:#ecfdf5,stroke:#059669,color:#0f172a
    classDef obs fill:#f5f3ff,stroke:#7c3aed,color:#0f172a

    class C2,IMU,GNSS input
    class RX,EKF cyber
    class CTRL,MIX control
    class PHYS plant
    class TRK obs
```

## GPS / GNSS spoofing

```mermaid
flowchart TD
    A["Unauthorized UAV tracked by site Radar/EO-IR"] --> B{"Authorization and safety gate"}
    B -->|"Fail"| X["Block effect and log AUTH_SAFETY_BLOCKED"]
    B -->|"Pass: arm then apply"| C["Inject step or ramp position + Doppler velocity bias into 5 Hz GNSS only"]
    C --> D{"EKF chi-square NIS gate (NIS <= 25.0)"}
    D -->|"Step jump (NIS > 25)"| G1["Reject fix (EKF_GNSS_GLITCH); coast on IMU/Baro; optional 2.0 s EKF_GNSS_POS_RESET"]
    D -->|"Ramp inside gate"| G2["EKF smoothly tracks spoofed horizontal fix (Barometer resists Z spoof)"]
    G1 --> E["Guidance & inner velocity loop organically tilt rotors via 6-DoF physics"]
    G2 --> E
    E --> F["Defender Radar vs. Remote-ID detects sustained e(k) > 4.5 m (NAV_INCONSISTENCY)"]
    F --> G["0.30 s confirm delay -> DEFENSIVE_DECISION; proactive auto_safety_abort if unsafe"]
    G --> H["Natural EKF re-lock on stop/expiry; assess outcome and independent safety state"]

    classDef gate fill:#eef2ff,stroke:#4338ca,color:#0f172a
    classDef block fill:#fef2f2,stroke:#dc2626,color:#0f172a
    classDef effect fill:#fff7ed,stroke:#ea580c,color:#0f172a
    classDef uav fill:#eff6ff,stroke:#2563eb,color:#0f172a
    classDef monitor fill:#f5f3ff,stroke:#7c3aed,color:#0f172a
    classDef outcome fill:#f1f5f9,stroke:#475569,color:#0f172a

    class A,B,D gate
    class X block
    class C effect
    class G1,G2,E uav
    class F,G monitor
    class H outcome
```

## Communication loss / DoS (2.45 GHz RF J/S jamming)

```mermaid
flowchart TD
    A["Unauthorized UAV tracked by site Radar/EO-IR"] --> G0{"Authorization and safety gate"}
    G0 -->|"Fail"| X["Block effect and log AUTH_SAFETY_BLOCKED"]
    G0 -->|"Pass: arm then apply"| B["Compute 2.45 GHz Friis + 3D NY NLOS J/S ratio -> logistic jamming efficiency"]
    B --> C["Modulate C2 packet drops, burst loss & latency; wideband jam degrades Remote-ID SNR"]
    C --> D{"Continuous C2 silence (if gcs_failsafe_enabled)"}
    D -->|"Under 2 s or partial J/S"| G["Degraded guidance continues (or autonomous continue if failsafe disabled)"]
    D -->|"2 s to under 5 s"| E["Hover contingency (CONTINGENCY_HOVER)"]
    D -->|"5 s or more"| F["Return to launch (CONTINGENCY_RTH)"]
    E -->|"Silence reaches 5 s"| F
    E --> H["LINK_DEGRADATION -> 0.30 s confirm -> DEFENSIVE_DECISION; auto-abort if unsafe"]
    F --> H
    G --> H
    H --> I["Clean C2 resumption unlatches failsafe (Pilot / Guided supervisory recovery); assess outcome"]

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

## Replay (Honest C2 replay & GNSS RF meaconing)

```mermaid
flowchart TD
    A["Buffer clean C2 & GNSS history; unauthorized UAV tracked"] --> G0{"Authorization and safety gate"}
    G0 -->|"Fail"| X["Block effect and log AUTH_SAFETY_BLOCKED"]
    G0 -->|"Pass: arm then apply"| M{"Replay mode"}
    M -->|"c2 (default)"| C1["Loop historical C2 window verbatim (0% artificial loss; stale seq & timestamps)"]
    M -->|"gnss_meaconing"| C2["Broadcast delayed GNSS fixes from replay_window_s earlier into GNSS receiver"]
    C1 --> RP{"target_replay_protection"}
    RP -->|"True (MAVLink v2 style)"| D1["Drop stale frames (REPLAY_CMD_REJECTED); continue live C2"]
    RP -->|"False"| D2["Execute outdated waypoints or sticks (REPLAY_CMD_ACCEPTED)"]
    C2 --> D3["EKF fuses lagged GNSS -> delayed/overshooting trajectory & meaconing alert"]
    D1 --> E["Monitor flags STALE_MESSAGE / GNSS_MEACONING -> 0.30 s confirm -> DEFENSIVE_DECISION"]
    D2 --> E
    D3 --> E
    E --> F["Resume live C2 / GNSS on duration expiry or Stop & Restore; assess outcome and safety"]

    classDef gate fill:#eef2ff,stroke:#4338ca,color:#0f172a
    classDef block fill:#fef2f2,stroke:#dc2626,color:#0f172a
    classDef safeok fill:#ecfdf5,stroke:#059669,color:#0f172a
    classDef effect fill:#fff7ed,stroke:#ea580c,color:#0f172a
    classDef uav fill:#eff6ff,stroke:#2563eb,color:#0f172a
    classDef monitor fill:#f5f3ff,stroke:#7c3aed,color:#0f172a
    classDef outcome fill:#f1f5f9,stroke:#475569,color:#0f172a

    class A,G0,M,RP gate
    class X block
    class D1 safeok
    class C1,C2 effect
    class D2,D3 uav
    class E monitor
    class F outcome
```

## Unauthorized command (RF capture & Boolean auth model)

```mermaid
flowchart TD
    A["Unauthorized UAV tracked by site Radar/EO-IR"] --> G0{"Authorization and safety gate"}
    G0 -->|"Fail"| X["Block effect and log AUTH_SAFETY_BLOCKED"]
    G0 -->|"Pass: arm then apply"| CAP{"RF capture arbitration (def_rssi vs. c2_rssi)"}
    CAP -->|"GCS signal dominates"| NC["Forged frame fails to capture UAV receiver; legitimate C2 continues"]
    CAP -->|"Defender captures link"| B["Deliver forged C2 frame (authenticated=False) at 1 Hz"]
    B --> C{"Boolean target_requires_auth model"}
    C -->|"True (auth enabled)"| D["Reject forged frame (UNAUTH_CMD_REJECTED); preserve concurrent legitimate C2"]
    D --> M1["Monitor logs UNAUTH_COMMAND & UNAUTH_ATTEMPT_OBSERVED (status SUSPICIOUS)"]
    M1 --> R1["UAV continues mission uninterrupted"]
    C -->|"False (auth disabled)"| E["Accept forged frame (UNAUTH_CMD_ACCEPTED); latch RTH / HOVER / DIVERT"]
    E --> M2["Monitor logs UNAUTH_COMMAND -> 0.30 s confirm -> DEFENSIVE_DECISION; auto_safety_abort if unsafe"]
    M2 --> R2["Restore Guided / Pilot control once rogue TX stops & clean C2 resumes (if gcs_supervisory_override or stick input)"]
    NC --> F["Assess mission outcome, path deviation and independent safety state"]
    R1 --> F
    R2 --> F

    classDef gate fill:#eef2ff,stroke:#4338ca,color:#0f172a
    classDef block fill:#fef2f2,stroke:#dc2626,color:#0f172a
    classDef effect fill:#fff7ed,stroke:#ea580c,color:#0f172a
    classDef safeok fill:#ecfdf5,stroke:#059669,color:#0f172a
    classDef uav fill:#eff6ff,stroke:#2563eb,color:#0f172a
    classDef monitor fill:#f5f3ff,stroke:#7c3aed,color:#0f172a
    classDef outcome fill:#f1f5f9,stroke:#475569,color:#0f172a

    class A,G0,CAP,C gate
    class X block
    class B effect
    class NC,D,R1 safeok
    class E,R2 uav
    class M1,M2 monitor
    class F outcome
```

This command model demonstrates RF-capture and Boolean acceptance/rejection logic,
not a cryptographic protocol implementation or proof of operational security.

## 6. Bonus Hardware-in-the-Loop Phone-as-UAV Architecture (`[SIMULATED]`)

```mermaid
flowchart TB
    P["Samsung S21 App (Kotlin Views · Dark/Light)<br/>RAW Accel / Gyro / GameRotationVector / Mag"]
    T["Plain Data Transport (Zero Attack Logic)<br/>BLE GATT (SERVICE_UUID + Name + Token, MTU/Chunking)<br/>or USB WebSocket Backup (adb reverse :8766) or Emulator"]
    CH["In-Memory Channel: phone_sensors<br/>Pure Python PhoneSensorReplayHook (Act 1)"]
    PP["PhonePilot (ARM Neutral, 5° Deadzone,<br/>g·tan(θ) Tilt→Vel, Gravity-Aligned Yaw, Failsafe)"]
    SIM["AERIS V2 6-DoF Simulator (PILOT Mode)<br/>Sensors · EKF · RF Link · Controller · Attacks · Tracker · Monitor · Decision · Safety"]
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
