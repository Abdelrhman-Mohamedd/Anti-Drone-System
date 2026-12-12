# New York I-95 Technical Presentation and Demo Outline

Suggested 10-15 minute flow; final slides, team roles, and rehearsal are completed
by the team. All values are software-simulated. Use the generated technical-report
tables and `results/summary.json`, not numbers copied from an older environment.

## Suggested slide sequence (about 7 minutes)

1. Project objective and simulation-only boundary.
2. Unauthorized UAV mission in the New York I-95 3D scene and fictional protected zone.
3. UAV as a CPS: sensing, navigation, communication, control, and actuation.
4. Five-module architecture from `diagrams.md`.
5. Four synthetic effects and their information -> control -> physical consequences.
6. Threat, authorization, arm/apply, monitoring decision, outcome, and safety workflow.
7. Reproducible New York experiment design: six conditions, count/seed in results metadata.
8. Generated completion/disruption/safety table and trajectory/e(k) charts.
9. Confusion matrix and distinct effect-to-detection / detection-to-decision intervals.
10. Limitations: footprint-prism geometry/contact abstraction, Boolean command
    authenticity (not cryptography), educational RF/sensor approximations, finite
    seeded sample, and physical hardware verification limits.

## Live demonstration (about 5-6 minutes)

1. Start `python run_gui.py --port 8765` or the Windows launcher. Show the New York
   scene, paused standby, and synchronized 2D minimap. Pick a launch point on either
   the 2D map or 3D scene (resolving exact mesh elevation) and optionally expand the
   Scientific Telemetry strip (`EKF/GNSS`, `RF/J/S`, `4S LiPo`, `Radar/Remote-ID`).
2. Explicitly run the guided no-action baseline. Show perimeter entry, five seconds
   of simulated exposure, and the airborne photo event.
3. Start a fresh comparable flight. In Attack Lab choose GPS spoofing, configure,
   arm, and apply. Show EKF NIS glitch/reset, reported/reference divergence, physical
   6-DoF guidance response, and natural EKF recovery after Stop or duration expiry.
4. On a fresh flight demonstrate RF J/S-driven DoS (hover at 2 s, RTH at 5 s, clean
   Guided/Pilot recovery once C2 resumes), replay (C2 replay & optional GNSS meaconing),
   and unauthorized command (RF capture + Boolean auth toggle). Show **03 Live Monitor**
   and the downloadable black-box `.log` / `.jsonl` forensic logs.
5. Open Results. State **New York I-95**, the displayed seed and trial count.
   Compare total disruption with safe disruption and independent safety breaches.
   Explain that a smaller geometric route offset alone is not mission success.
6. Distinguish effect launch -> detected inconsistency from observed anomaly ->
   recorded decision. The `0.30 s` decision delay is the simulated rule-confirmation
   interval; it does not measure real processor, network, or human response. Missing
   values are n/a.
7. Finish with the modeling limits and the exact sequence required by PDF section 11:
   mission -> baseline -> effect -> UAV response -> decision/outcome -> safety -> comparison.

## Optional equipment

With `--lan`, the paired device operates only GPS/DoS/replay using a temporary
token. Physical controller and two-device LAN behavior must be tested on the
actual presentation equipment; automated loopback input is not that verification.

For the optional **Phone-as-UAV hardware-in-the-loop bonus demo** (Samsung S21
over plain BLE or USB `adb reverse` WebSocket linked live into the 3D WebGL 2
Flight Studio), see [bonus_phone.md](bonus_phone.md) and [diagrams.md](diagrams.md) §6.
