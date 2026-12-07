# New York I-95 Architecture and Attack Flowcharts

All diagrams describe offline software effects. No real UAV, RF link, GNSS
receiver, or third-party system is targeted.

## Five-module architecture and shared world

```mermaid
flowchart LR
    GEO["New York I-95 mesh-derived ENU world"] --> UAV["1. Target UAV: 6-DoF physics, sensing, navigation, C2, control, motors"]
    GEO --> SAFE["5. Safety and evaluation"]
    EFFECT["3. Synthetic effect simulator"] -->|"GNSS / C2 transforms"| UAV
    UAV --> BUS["Telemetry and event bus"]
    BUS --> MON["2. Monitoring: e(k), loss, freshness"]
    BUS --> DEC["4. Counter-UAV decision"]
    BUS --> SAFE
    MON --> DEC
    DEC -->|"Arm / apply / stop"| EFFECT
    SAFE --> DEC
    BUS --> UI["Flight Studio / Attack Lab / Live Monitor / Results"]
```

## Internal target UAV CPS layers and attack injection points

```mermaid
flowchart LR
    C2["C2 / Waypoint or Pilot Input"] -->|"Comms DoS / Replay / Unauth Cmd"| RX["Communications Receiver & Auth Check"]
    RX --> CTRL["Guidance & Attitude Controller (PID)"]
    GNSS["Synthetic GNSS Receiver"] -->|"GNSS Spoofing Bias"| NAV["Navigation Estimator p_reported(k)"]
    NAV --> CTRL
    CTRL --> MIX["4-Motor Mixer & ESC Actuation"]
    MIX --> PHYS["6-DoF Rigid-Body Dynamics & Wind/Collisions"]
    PHYS -->|"Ground-truth p_reference(k)"| GNSS
    PHYS -->|"Telemetry"| OUT["Monitoring, Safety & 3D Renderer"]
```

## GPS spoofing

```mermaid
flowchart TD
    A["Unauthorized UAV identified"] --> B{"Authorization and safety gate"}
    B -->|"Pass: arm then apply"| C["Synthetic step/ramp GNSS bias"]
    B -->|"Fail"| X["Block effect and log reason"]
    C --> D["Navigation estimate changes"] --> E["Guidance drives physical rotor response"]
    E --> F["Monitor e(k), trajectory and physical limits"]
    F --> G["Record decision; stop if unsafe; assess mission and safety"]
```

## Communication loss / DoS

```mermaid
flowchart TD
    A["Authorize, arm, apply"] --> B["Synthetic loss / delay / blackout"]
    B --> C["Observe loss, silence, message age"]
    C --> D{"Continuous C2 silence"}
    D -->|"At least 2 s"| E["Hover contingency"]
    D -->|"At least 5 s"| F["Return to launch"]
    D -->|"Short or partial"| G["Degraded guidance may continue"]
    E --> H["Record decision, outcome and independent safety state"]
    F --> H
    G --> H
```

## Replay

```mermaid
flowchart TD
    A["Record clean command history"] --> B["Authorize, arm, apply"]
    B --> C["Loop historical C2 window instead of live packets"]
    C --> D["UAV executes old targets or pilot inputs"]
    C --> E["Monitor stale timestamps and non-monotonic sequence"]
    D --> F["Measure progress, diversion, completion and safety"]
    E --> G["Record inconsistency and defensive assessment"]
    G --> F
```

## Unauthorized command

```mermaid
flowchart TD
    A["Authorize, arm, apply"] --> B["Synthetic command with authenticated=False"]
    B --> C{"Boolean target_requires_auth model"}
    C -->|"True"| D["Reject and log command"]
    C -->|"False"| E["Execute RTH / HOVER / DIVERT"]
    B --> F["Monitor unauthenticated frame; record decision"]
    D --> G["Assess mission outcome and safety"]
    E --> G
    F --> G
```

This command model demonstrates acceptance/rejection logic, not a cryptographic
protocol implementation or proof of operational security.
