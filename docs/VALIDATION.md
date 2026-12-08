# Technical Verification Scope

New York I-95 is the only supported runtime and evaluation world. The existing
PBR scene and drone binary/texture assets are preserved. Team identities,
individual-contribution allocation, final presentation delivery, and physical
hardware/network rehearsal are outside this technical update.

## Required checks

```text
python -B -m unittest discover -s tests -v
python -B scripts/smoke_windows_launcher.py
python -B scripts/sync_evidence.py --check --reproduce
node --test tests/test_minimap.cjs
```

The `120` Python regression tests cover:
- **Phase 1 (Sensors & EKF):** strict AST-verified CPS isolation (`controller.py` and
  `estimator.py` never reference `attacks.py`), 5 Hz GNSS vs. every-tick IMU/Baro/Mag,
  barometer resistance to Z-spoofing, NY 3D urban-canyon/overpass GNSS occlusion,
  chi-square NIS gating + 2.0 s PX4 timeout reset, natural post-spoof recovery, and
  300 s continuous hover attitude stability without gyro-bias deadlock.
- **Phase 2 (RF & C2):** 2.45 GHz Friis path loss + 3D NY building NLOS shadowing,
  J/S-modulated DoS jamming, honest C2 replay vs. MAVLink v2 replay protection, GNSS RF
  meaconing, RF capture arbitration, sticky unauthorized mode, and autonomous
  `gcs_failsafe_enabled=False` behavior.
- **Phase 3 (Physics, Power & Tracker):** quadratic drag + steady crosswind PI
  rejection, 4S LiPo discharge/voltage sag/`LOW_BATTERY_RTH`, high-speed `CRASH_IMPACT`
  (`>= 6.0 m/s`), Defender Radar/EO-IR LOS occlusion (`LOCKED`/`DEGRADED`/`COASTING`) +
  Remote-ID downlink dropout, and 0.30 s decision confirmation delay.
- **Forensic Logging, UX & API:** per-session `.log` and `.jsonl` black-box capture,
  REST log export & secret token redaction, 2D-map NY terrain-hole surface picking,
  Guided post-attack continuation across all 4 effects, post-120 s live airborne
  imagery completion, airborne route reference, distinct effect-detection and
  detection-decision intervals, missing versus valid timestamps, JSON/CSV sample counts,
  shared New York provenance, manual standby, collision/underpass geometry, and paired
  HTTP boundaries.

See [ENGINEERING_CHANGELOG_AND_REALISM_REPORT.md](ENGINEERING_CHANGELOG_AND_REALISM_REPORT.md)
for the full module and bug-fix audit.

The clean Windows check starts with no Python on PATH, extracts the bundled
verified runtime, serves the New York assets, repeats with cached runtime, starts
paired mode, and reuses an installed interpreter. It does not prove compatibility
with every physical PC, GPU, browser, controller, or classroom network.

`sync_evidence.py --check --reproduce` reruns the seed/count recorded in the
published New York dataset and compares full JSON, CSV, all four SVG charts, and
the technical report's generated numerical section. The report cannot silently
retain numbers from an earlier world or measurement definition.
JSON and CSV measurements must match exactly. SVG labels, style, structure, and
vertex counts must match; rendered coordinates alone allow at most 0.1 pixel
(one SVG rounding unit) for Windows/Linux floating-point rounding differences.
This does not relax any numerical result, mission outcome, or statistical check.

The dependency-free Node tests exercise the actual browser minimap controller:
reference-versus-spoofed position, yaw-to-heading conversion, pan/follow behavior,
standby marker clearing, 2D/3D mode changes, bounded recent path, optional street
source activation/attribution/offline restoration, and map expansion. Node is a
verification dependency only; it is not required for normal simulator operation.

## Scientific interpretation

- The route reference ends at the imagery objective; approach tracking
  errors remain measurable and are not forced to zero.
- Decision delay is observed anomaly -> recorded decision in simulation time.
  The rule-based decision module applies a `0.30 s` simulated confirmation delay
  (`decision_confirm_delay_s = 0.30 s`); absent timestamps remain null. Sample counts
  disclose excluded trials. CPU/network/human latency is not measured.
- A zero safety-breach rate in a finite sample is not a universal safety guarantee.
- Command authenticity is a modeled Boolean condition, not cryptography.
- e(k) is evidence of inconsistency, not proof of attack type. All results are synthetic.
