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

The regression tests cover full-route landing reference without masking real
horizontal deviation; distinct effect-detection and detection-decision intervals;
missing versus zero timestamps; JSON/CSV sample counts; shared New York provenance;
manual standby and start selection; attack arm/apply/stop gates and recovery;
collision/underpass/altitude/obstacle behavior; and paired HTTP boundaries.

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

- The route reference includes the vertical landing segment; approach tracking
  errors remain measurable and are not forced to zero.
- Decision delay is observed anomaly -> recorded decision in simulation time.
  Same-tick rule decisions are zero; absent timestamps are null. Sample counts
  disclose excluded trials. CPU/network/human latency is not measured.
- A zero safety-breach rate in a finite sample is not a universal safety guarantee.
- Command authenticity is a modeled Boolean condition, not cryptography.
- e(k) is evidence of inconsistency, not proof of attack type. All results are synthetic.
