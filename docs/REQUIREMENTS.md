# CCY4301 Technical Requirements Mapping - New York I-95

The supplied five-page professor specification is the reference. All implemented
effects and outcomes are offline simulations, not operational counter-UAV tools.

## Scenario and working system (PDF sections 1-4)

New York I-95 is the only world. A fictional restricted mission zone, explicit
airborne imagery mission, no-action baseline, security objective, outcome
criteria, and distinct physical safety envelope are defined in `config.py` and
the technical report. Manual flight starts paused until the pilot explicitly
chooses a valid location and starts; the guided benchmark is an explicit action.

The five required modules are implemented by the strictly isolated UAV physics/sensors/EKF/controller
stack (`physics.py`, `sensors.py`, `estimator.py`, `controller.py`), RF propagation & defender
C-UAS tracker + monitoring (`rf_channel.py`, `tracker.py`, `monitoring.py`), attack-effect
simulation (`attacks.py`), counter-UAV decision (`decision.py`), and safety/evaluation +
black-box session logging (`safety.py`, `event_bus.py`, `logger.py`).
The existing NY 3D scene, geographic map, 3D RF/GNSS/radar LOS checks, and mesh-derived collision
footprints share the same ENU frame and safety profile.
The compact map defaults to synchronized 2D, with optional 3D and opt-in online
street context. Its reference marker follows actual simulated position and
heading; clicking either the 2D minimap or 3D scene resolves the rendered mesh surface
elevation so launches never spawn underground. Offline operation remains available.
Real-street registration is approximate.

## Effects, workflow, and case study (PDF sections 5-7)

Four effects exceed the minimum of three: GPS spoofing, communication loss/DoS,
replay, and unauthorized command. Each affects the closed-loop information path.
Attack Lab uses choose -> configure -> arm -> apply -> stop. Friendly-target and
physical safety checks gate intervention. No parameter edit silently launches.

The guided mission enters the fictional industrial compound and completes a simulated aerial photograph. Batch conditions preserve a shared start/mission, include a no-action
baseline, vary one effect at a time, and record assumptions, telemetry, control
state, intervention timeline, mission outcome, and safety violations.

## Measures and evidence (PDF section 8)

- Completion, total disruption, safe disruption, independent safety-breach rate.
- Complete-route 3D path offset to the airborne objective, and position disagreement e(k).
- Threat-to-effect, effect-to-detection, and observed-anomaly-to-decision intervals.
- Eligible delay sample counts; missing timestamps remain null. The rule-based
  decision module applies a 0.30-second simulated confirmation delay
  (`decision_confirm_delay_s = 0.30 s`) between first verified anomaly and recorded
  decision — this is simulation time, not CPU/network/human latency.
- Rule-monitor confusion matrix, Accuracy, Precision, Recall, F1, and FPR.
- Measured trial count/seed, JSON/CSV trial records, four labeled SVG plots, and
  report tables generated from the actual New York results.

No AI/ML classifier is claimed; the professor permits a rule-based system.

## Boundaries and deliverables (PDF sections 9-11)

No real UAV, GNSS/RF interference, third-party exploitation, or live takeover is
implemented. Command authenticity is an abstract Boolean model. The technical
report covers architecture, threat assumptions, procedure, findings, limits, and
safety. `diagrams.md` contains an architecture diagram and four attack flowcharts.
`presentation_and_demo.md` supplies a technically aligned demo outline.

Automated tests (`120` Python unit/integration tests + `9` Node minimap tests) cover
strict CPS isolation, onboard IMU/Baro/Mag/5 Hz GNSS sensors, Joseph-form EKF chi-square
gating & 300 s hover attitude stability, 2.45 GHz Friis + 3D NLOS RF propagation & J/S
jamming, C2 replay & GNSS meaconing, RF capture & sticky command auth, quadratic drag,
4S LiPo battery & `CRASH_IMPACT` physics, Defender Radar/EO-IR & Remote-ID tracking,
black-box `.log`/`.jsonl` logging & token redaction, 2D-map NY terrain-hole spawn height,
Guided post-attack recovery, post-120 s live airborne imagery completion, collision/underpass
geometry, paired HTTP boundaries, metrics, and exports. Separate checks reproduce the
recorded dataset/report and verify clean Windows startup. See
[ENGINEERING_CHANGELOG_AND_REALISM_REPORT.md](ENGINEERING_CHANGELOG_AND_REALISM_REPORT.md)
for the complete implementation audit.
Team identities/contributions, final presentation delivery, and physical hardware
or classroom network rehearsal are team-owned and are not claimed as completed.
