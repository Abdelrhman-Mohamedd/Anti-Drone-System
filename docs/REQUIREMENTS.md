# Course requirements and this implementation

Reference: the five-page CCY4301 project description supplied on 29 November 2026.

## Working simulator

- The simulator boots in **manual-first paused standby** inside **01 Flight Studio**. Before manual takeoff, the operator explicitly selects and validates a launch point on the 3D tracking map or via Local ENU (`x, y, z`) / geographic (`lat, lon, z`) coordinates, with `2.0 m` clearance checked against all bundled Port Said OSM and training-enclosure buildings.
- An optional **Run guided baseline route** action (and reproducible presets in **05 Lab & Settings**) runs the defined CCY4301 unauthorized UAV approach route and five-second courtyard target hover.
- **01 Flight Studio** displays actual simulated flight position in both the WebGL 2.0 3D scene and the simultaneous 3D tracking map, alongside expandable Scientific Telemetry (both ENU and Lat/Lon for actual and reported positions). **03 Live Monitor** provides dedicated real-time telemetry, boundary separation, plots, alerts, and event logs. The shared reference frame is East/North/Up metres at longitude `32.302`, latitude `31.265`.
- Both 3D views use one bundled geographic extract (`port-said-world.json`). Building footprints and collision heights are shared by rendering, physical contacts, start-location clearance validation, and safety checks. Diagnostic overlays (trails, geofences, reported ghost position) are off by default. A documented fictional `118 × 118 m` virtual research training enclosure provides a controlled mission area.
- The 6-DoF physics model includes navigation, communication, sensing, cascaded PID control, and 4-motor actuation. Pilot inputs support keyboard, browser gamepad, or guided/waypoint navigation, with no unintended auto-steering in manual `PILOT` mode.

## Required experiments

- A no-action baseline is available via **Run guided baseline route** in **01 Flight Studio**, scripted presets in **05 Lab & Settings**, and repeatable fixed-seed batch evaluation in **04 Results**.
- **02 Attack Lab** is dedicated solely to the three core synthetic cyber effects, presented as three self-contained cards with presets, core settings, and expandable Advanced parameters:
  - **GPS Spoofing:** introduces a synthetic navigation bias (`spoof_bias_xyz`, `step`/`ramp`, `spoof_ramp_s`) into the simulated receiver; physical motion results from the controller reacting to the false reading, never teleportation.
  - **Communication Loss / DoS:** introduces synthetic C2 packet blackout, drop rate, or added latency, triggering hover (`2 s`) and return-to-launch (`5 s`) failsafes.
  - **Replay Attack:** replaces fresh simulated control packets with older recorded commands from the current flight's history window.
- Configuring presets or editing parameters never launches an effect and immediately invalidates any prior arming. Each effect requires explicit **1. Arm** (pre-intervention authorization & safety check) followed by **2. Apply** (re-checking parameter match and safety envelope before activation). **Stop** restores simulated navigation and C2 links live without resetting flight position or time.
- Pairing a second device (**05 Lab & Settings** → `/lab.html`) provides an authenticated remote control strictly limited to these three abstract simulator effects with automatic physical safety stop enforced; it is never an operational attack tool.

## Evidence and evaluation

- Actual run outputs in **04 Results** report and visually separate four distinct measures:
  - **Mission Completed:** UAV reached and held the target zone within the mission deadline.
  - **Mission Disrupted (total):** UAV did not complete the mission (interrupted, diverted, or delayed).
  - **Safe Disruption (Defender Success):** unauthorized mission was prevented (disrupted) **AND** zero physical safety breaches occurred.
  - **Safety Breach:** tracked independently whenever outer perimeter (`300 × 300 m`), altitude (`2–60 m`), tilt, descent rate, oscillation, or `2.0 m` building clearance limits are violated.
- **03 Live Monitor** records the six-step dual-phase timeline (threat identification, authorization/safety check, attack start, effect observed, decision, and final outcome) alongside separated **Inner Protected Zone** (`100 × 100 m`) vs. **Outer Physical Safety Envelope** indicators.
- **04 Results** pairs plain-language per-scenario cards with the full scientific comparison table (`C/I/D/L` outcome breakdown, `e(k)`, route offset, pre/post delays), 2×2 anomaly detection confusion matrix, generated SVG plots, Run History, and Telemetry CSV / State JSON exports.
- Batch evaluations vary across deterministic seeds under a shared scene and mission definition; no figures are invented or described as measurements from a real UAV.

## Academic deliverables in `docs/`

- **Technical Report:** `docs/technical_report.md` — covers background, Port Said restricted-area scenario, 5-module UAV CPS architecture, threat model, experimental procedure, 180-trial simulated findings, limitations, and safety discussion.
- **Architecture & Attack Flowcharts:** `docs/diagrams.md` — synced to the final Port Said 5-workspace & paired-lab implementation (`RigidBody6DoFUAVBackend`, `geography.py`, and all 4 modeled scenarios).
- **10–15 Minute Presentation & Demo Script:** `docs/presentation_and_demo.md` — 12-slide outline plus rehearsed PDF §11 live demonstration flow (single-laptop or 2-laptop `--lan` paired lab).
- **Individual Contribution Statement:** `docs/individual_contributions.md` — structured role/deliverable table for up to 8 confirmed group members (fill in confirmed student names and AAST IDs before submission).

## Limits to state in the demonstration

- The city is a geographic reconstruction, not photogrammetry. Most building heights (707 of 711) are deterministic estimates; the `118 × 118 m` virtual research enclosure and its clear approach corridor are fictional.
- Ground is modeled as a flat coastal plane. Building contact is an inelastic teaching model without crash damage or real aerodynamics validation.
- Controller support was tested with synthetic browser input. A physical USB/Bluetooth controller has **not** been verified here and still needs checking on the presentation machine.
- Paired API and browser behavior were tested on one machine (loopback/integration tests). A separate physical second laptop and the classroom Wi-Fi/firewall policy have **not** been verified end-to-end and still require a live classroom check.
