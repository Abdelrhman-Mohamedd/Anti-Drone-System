"""Keep the technical report's measured results synchronized with results/summary.json.

Use --check in CI; --reproduce additionally reruns all recorded trials in a
temporary directory and checks the published JSON, CSV, and charts.
"""

from __future__ import annotations

import argparse
import json
import re
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def compare_svg_rendering(expected: str, actual: str) -> float:
    """Require identical labels/style/structure; allow one 0.1 px rounding unit.

    Trigonometric floating-point evaluation can place a trace vertex on opposite
    sides of an SVG's one-decimal rounding boundary on Windows and Linux. This
    tolerance applies ONLY to rendered coordinates, never experiment JSON/CSV.
    """
    number = re.compile(r'[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?')
    coordinate_attributes = {'x', 'y', 'x1', 'x2', 'y1', 'y2', 'cx', 'cy', 'points', 'd'}
    largest_difference = 0.0

    def visit(left, right):
        nonlocal largest_difference
        if (left.tag != right.tag or left.attrib.keys() != right.attrib.keys()
                or len(left) != len(right)
                or (left.text or '').strip() != (right.text or '').strip()
                or (left.tail or '').strip() != (right.tail or '').strip()):
            raise ValueError('SVG structure or label changed')
        for key, value in left.attrib.items():
            other = right.attrib[key]
            if value == other:
                continue
            if key not in coordinate_attributes or number.sub('#', value) != number.sub('#', other):
                raise ValueError(f'SVG non-coordinate attribute changed: {key}')
            a, b = number.findall(value), number.findall(other)
            if not a or len(a) != len(b):
                raise ValueError(f'SVG coordinate count changed: {key}')
            difference = max(abs(float(x) - float(y)) for x, y in zip(a, b))
            if difference > 0.100000001:
                raise ValueError(f'SVG {key} differs by {difference:g} px (limit 0.1 px)')
            largest_difference = max(largest_difference, difference)
        for a, b in zip(left, right):
            visit(a, b)

    visit(ET.fromstring(expected), ET.fromstring(actual))
    return largest_difference


def evidence_section(payload: dict) -> str:
    summary = payload['summary']
    scenarios = summary['scenarios']
    cm = summary['confusion_matrix']
    percentage = lambda value: f'{100 * value:.1f}%'
    measure = lambda value, unit: 'n/a' if value is None else f'{value:.2f} {unit}'
    lines = [
        '## 7. Quantitative Findings & Baseline Comparison (All Values Simulated)', '',
        f"Generated from `results/summary.json`: **{summary['total_trials']} simulated New York I-95 trials**, "
        f"`N = {payload['trials_per_condition']}` per condition, `seed = {payload['base_seed']}`. "
        'This benchmark uses the same New York I-95 geography and safety profile as interactive flight.', '',
        '### 7.1 Per-Scenario Performance Measures (PDF section 8)', '',
        '| Scenario | N | Completion | Total disruption | Safe disruption | Safety breach | C/I/D/L | Mean completion | Mean max e(k) | Mean max route offset | RMSE offset | Threat to effect | Effect to detection | Detection to decision (n) |',
        '|---|---:|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|',
    ]
    for label, stats in scenarios.items():
        outcomes = stats['outcome_counts']
        decision = measure(stats['mean_detection_decision_delay_s'], 's')
        if stats['decision_delay_samples']:
            decision += f" ({stats['decision_delay_samples']})"
        values = [f'`{label}`', str(stats['trials']),
                  percentage(stats['mission_completion_rate']), percentage(stats['total_disruption_rate']),
                  percentage(stats['safe_disruption_rate']), percentage(stats['safety_breach_rate']),
                  '/'.join(str(outcomes[k]) for k in ('completed', 'interrupted', 'diverted', 'delayed')),
                  measure(stats['mean_completion_time_s'], 's'), measure(stats['mean_max_ek_m'], 'm'),
                  measure(stats['mean_max_path_deviation_m'], 'm'), measure(stats['mean_rmse_path_deviation_m'], 'm'),
                  measure(stats['mean_pre_delay_s'], 's'), measure(stats['mean_post_delay_s'], 's'), decision]
        lines.append('| ' + ' | '.join(values) + ' |')
    lines += [
        '', 'C/I/D/L = completed / interrupted / diverted / delayed.', '',
        '**Route offset:** shortest 3D distance to the complete planned route, ending at the airborne imagery objective. '
        'Residual baseline offset measures real simulated approach tracking and corner-cutting. '
        'This geometric metric is not progress or time delay: interpret it together with mission completion and duration.', '',
        '**Three different intervals:** threat identification to effect launch; effect launch to verified inconsistency; '
        'and first observed monitoring anomaly to recorded defensive decision. The last interval is the PDF section 8 decision-delay measure. '
        'A rule-based assessment is recorded in the same simulation tick as detection, so eligible samples are 0.00 s. '
        'This is simulation time at 0.1 s steps, not measured CPU, human-reaction, or network latency. '
        'Trials without an eligible observation/decision pair remain null (n/a), not zero. n gives the eligible sample count.', '',
    ]

    # Representative single-trial case-study timeline (seed = base_seed) for PDF section 6
    rep_trials = {}
    for trial in payload.get('trials', []):
        lbl = trial.get('scenario_label')
        if lbl in scenarios and lbl not in rep_trials:
            rep_trials[lbl] = trial

    lines += [
        f"### 7.2 Case-Study Timelines (Representative Seed-{payload['base_seed']} Trials)", '',
        '| Scenario | Threat ID | Auth Check | Attack Start | Anomaly Observed | Decision | Final Outcome | Safe |',
        '|---|---:|---:|---:|---:|---:|---|---|',
    ]
    for key in ('baseline', 'gnss_spoofing', 'comms_dos', 'replay', 'unauthorized_cmd'):
        tr = rep_trials.get(key)
        if not tr:
            continue
        tl = tr.get('timeline', {})
        outcome_txt = f"{tr.get('outcome', 'n/a')} ({measure(tl.get('outcome_s'), 's')})"
        safe_txt = 'No' if tr.get('safety_breach') else 'Yes'
        lines.append(
            '| ' + ' | '.join([
                f'`{key}`',
                measure(tl.get('threat_identified_s'), 's'),
                measure(tl.get('auth_checked_s'), 's'),
                measure(tl.get('attack_start_s'), 's'),
                measure(tl.get('effect_observed_s'), 's'),
                measure(tl.get('decision_s'), 's'),
                outcome_txt,
                safe_txt,
            ]) + ' |'
        )

    unauth_s = scenarios.get('unauthorized_cmd', {})
    gnss_s = scenarios.get('gnss_spoofing', {})
    lines += [
        '', '### 7.3 Anomaly Detection Confusion Matrix', '',
        '| Actual class | Anomaly flagged | No anomaly |', '|---|---:|---:|',
        f"| Attack scenario | TP = {cm['tp']} | FN = {cm['fn']} |",
        f"| Benign / no attack | FP = {cm['fp']} | TN = {cm['tn']} |", '',
        f"Accuracy **{percentage(cm['accuracy'])}**; precision **{percentage(cm['precision'])}**; "
        f"recall **{percentage(cm['recall'])}**; F1 **{percentage(cm['f1_score'])}**; "
        f"false-positive rate **{percentage(cm['false_positive_rate'])}**. All are simulated, trial-level rule-monitor results; no trained AI classifier is claimed.", '',
        '### 7.4 Measured Figures', '',
        '![Trajectory comparison](../results/charts/trajectory_comparison.svg)', '',
        '![Position disagreement](../results/charts/ek_timeseries.svg)', '',
        '![Outcome comparison](../results/charts/outcome_metrics.svg)', '',
        '![Confusion matrix](../results/charts/confusion_matrix.svg)', '',
        '### 7.5 Interpretation and Limits', '',
        f"- Counter-UAV interventions can prevent completion while creating physical hazards: in this benchmark, unauthorized command injection recorded {percentage(unauth_s.get('total_disruption_rate', 0.0))} total disruption vs. {percentage(unauth_s.get('safe_disruption_rate', 0.0))} safe disruption ({percentage(unauth_s.get('safety_breach_rate', 0.0))} safety breaches), whereas GNSS spoofing recorded {percentage(gnss_s.get('safe_disruption_rate', 0.0))} safe disruption ({percentage(gnss_s.get('safety_breach_rate', 0.0))} breaches). Total disruption and safe disruption must be reported separately.",
        '- A low geometric route offset does not imply mission success: DoS or replay can stop progress while keeping the aircraft near the route.',
        '- Noisy benign controls can trigger the same inconsistency thresholds as modeled attacks. An alert is not proof of attack type.',
        '- Command authentication is an abstract Boolean acceptance/rejection model (`authenticated` and `target_requires_auth`). No cryptographic signatures, key exchange, or operational takeover resistance are implemented or validated.',
        '- These seeded, chosen parameter distributions demonstrate model behavior; they are not estimates of real UAV countermeasure effectiveness.', '',
        '---', '',
    ]
    return '\n'.join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--reproduce', action='store_true')
    args = parser.parse_args()
    result_dir = ROOT / 'results'
    payload = json.loads((result_dir / 'summary.json').read_text(encoding='utf-8'))
    if payload.get('schema_version') != 2 or payload['experiment']['world_id'] != 'ny_i95':
        raise SystemExit('Regenerate the schema-v2 New York I-95 benchmark first.')
    report = ROOT / 'docs/technical_report.md'
    current = report.read_text(encoding='utf-8')
    start, end = current.index('## 7.'), current.index('## 8.')
    updated = current[:start] + evidence_section(payload) + current[end:]
    if args.check or args.reproduce:
        if updated != current:
            raise SystemExit('Technical report is out of sync. Run python scripts/sync_evidence.py.')
    else:
        report.write_text(updated, encoding='utf-8')
    if args.reproduce:
        from anti_drone.experiments import run_monte_carlo_suite
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            fresh = run_monte_carlo_suite(payload['trials_per_condition'], payload['base_seed'], output,
                                          realistic_sampling=payload['realistic_sampling'])
            if fresh != payload:
                raise SystemExit('Published JSON does not match a fresh fixed-seed run.')
            for path in output.rglob('*'):
                if not path.is_file():
                    continue
                expected = (result_dir / path.relative_to(output)).read_text(encoding='utf-8')
                actual = path.read_text(encoding='utf-8')
                if expected == actual:
                    continue
                if path.suffix != '.svg':
                    raise SystemExit(f'Published artifact differs: {path.relative_to(output)}')
                try:
                    difference = compare_svg_rendering(expected, actual)
                except ValueError as error:
                    raise SystemExit(f'Published chart differs: {path.name}: {error}') from error
                print(f'PASS: {path.name} labels/style/structure match; maximum coordinate rounding difference {difference:.3f} px.')
        print(f"PASS: reproduced {payload['summary']['total_trials']} trials; JSON/CSV match exactly and all four charts match within 0.1 px rendering precision.")
    print('PASS: technical report matches the recorded benchmark.')


if __name__ == '__main__':
    main()
