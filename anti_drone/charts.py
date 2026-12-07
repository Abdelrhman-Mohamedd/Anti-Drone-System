"""Pure-Python SVG chart generator for baseline vs. cyberattack-effect comparisons.

All outputs are labeled [SIMULATED] per CCY4301 academic reporting rules.
"""

from __future__ import annotations

import html
import math
from pathlib import Path
from typing import Any, Dict, List, Tuple

from .config import SiteGeometry
from .geography import nearby_collision_buildings


SCENARIO_COLORS = {
    "baseline": "#2563eb",
    "benign_noisy": "#0d9488",
    "gnss_spoofing": "#dc2626",
    "comms_dos": "#d97706",
    "replay": "#7c3aed",
    "unauthorized_cmd": "#db2777",
}

SCENARIO_LABELS = {
    "baseline": "Baseline (No Action)",
    "benign_noisy": "Benign-Noisy Control",
    "gnss_spoofing": "GNSS Spoofing",
    "comms_dos": "Comms DoS / Jamming",
    "replay": "Replay Attack",
    "unauthorized_cmd": "Unauthorized Cmd",
}


def _svg_header(width: int, height: int, title: str, subtitle: str) -> str:
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}" style="background:#0f172a;font-family:Segoe UI,Arial,sans-serif;">\n'
        f'  <rect x="0" y="0" width="{width}" height="{height}" fill="#0f172a"/>\n'
        f'  <text x="28" y="34" fill="#f8fafc" font-size="18" font-weight="700">{html.escape(title)}</text>\n'
        f'  <text x="28" y="54" fill="#94a3b8" font-size="12">{html.escape(subtitle)}</text>\n'
        f'  <rect x="{width - 150}" y="16" width="124" height="24" rx="4" fill="#1e293b" stroke="#38bdf8"/>\n'
        f'  <text x="{width - 88}" y="32" text-anchor="middle" fill="#38bdf8" font-size="11" font-weight="700">SIMULATED DATA</text>\n'
    )


def render_trajectory_svg(
    site: SiteGeometry,
    traces: Dict[str, List[Dict[str, Any]]],
    out_path: Path,
) -> None:
    """Render top-down 2D trajectory comparison across baseline and attack runs."""
    w, h = 880, 620
    pad_l, pad_t, plot_size = 66, 82, 480
    p_half = site.protected_half_size
    cx, cy, _ = site.target_waypoint
    xs: List[float] = [cx - p_half, cx + p_half, site.default_start[0]]
    ys: List[float] = [cy - p_half, cy + p_half, site.default_start[1]]
    for key, points in traces.items():
        for p in points:
            xs.append(float(p["p_reference"]["x"]))
            ys.append(float(p["p_reference"]["y"]))
            if key == "gnss_spoofing":
                xs.append(float(p["p_reported"]["x"]))
                ys.append(float(p["p_reported"]["y"]))
    for b in site.buildings:
        xs.extend([b.x_min, b.x_max])
        ys.extend([b.y_min, b.y_max])

    span_raw = max(max(xs) - min(xs), max(ys) - min(ys), 140.0)
    half = min(site.outer_half_size, max(100.0, math.ceil((span_raw * 0.5 + 30.0) / 25.0) * 25.0))
    mid_x = round((min(xs) + max(xs)) * 0.5 / 10.0) * 10.0
    mid_y = round((min(ys) + max(ys)) * 0.5 / 10.0) * 10.0
    x_min, x_max = mid_x - half, mid_x + half
    y_min, y_max = mid_y - half, mid_y + half

    def sx(x: float) -> float:
        return pad_l + ((x - x_min) / (2.0 * half)) * plot_size

    def sy(y: float) -> float:
        return pad_t + ((y_max - y) / (2.0 * half)) * plot_size

    # Choose adaptive grid spacing so 5-8 non-overlapping ticks appear per axis
    tick_step = 50
    for candidate in (25, 50, 100, 200, 500):
        if (2.0 * half) / candidate <= 8.0:
            tick_step = candidate
            break

    parts = [
        _svg_header(
            w,
            h,
            "New York I-95: Baseline vs. Cyberattack Effects",
            f"Mission-centered view ({2 * half:g} m square); protected zone {2 * p_half:g} m square; outer safety envelope {2 * site.outer_half_size:g} m square",
        ),
        f'  <defs><clipPath id="traj-clip"><rect x="{pad_l:.1f}" y="{pad_t:.1f}" width="{plot_size:.1f}" height="{plot_size:.1f}"/></clipPath></defs>\n',
    ]

    # Plot frame
    parts.append(
        f'  <rect x="{pad_l:.1f}" y="{pad_t:.1f}" width="{plot_size:.1f}" height="{plot_size:.1f}" '
        f'fill="#111c33" stroke="#64748b" stroke-width="1"/>\n'
    )
    # Adaptive grid lines and non-overlapping tick labels
    gx_start = math.ceil(x_min / tick_step) * tick_step
    for gx in range(gx_start, int(math.floor(x_max)) + 1, tick_step):
        px = sx(float(gx))
        parts.append(f'  <line x1="{px:.1f}" y1="{pad_t:.1f}" x2="{px:.1f}" y2="{pad_t + plot_size:.1f}" stroke="#1e293b" stroke-width="1"/>\n')
        parts.append(f'  <text x="{px:.1f}" y="{pad_t + plot_size + 17:.1f}" text-anchor="middle" fill="#94a3b8" font-size="10">{gx}</text>\n')
    gy_start = math.ceil(y_min / tick_step) * tick_step
    for gy in range(gy_start, int(math.floor(y_max)) + 1, tick_step):
        py = sy(float(gy))
        parts.append(f'  <line x1="{pad_l:.1f}" y1="{py:.1f}" x2="{pad_l + plot_size:.1f}" y2="{py:.1f}" stroke="#1e293b" stroke-width="1"/>\n')
        parts.append(f'  <text x="{pad_l - 7}" y="{py + 3:.1f}" text-anchor="end" fill="#94a3b8" font-size="10">{gy}</text>\n')
    parts.append(f'  <text x="{pad_l + plot_size / 2}" y="{h - 12}" text-anchor="middle" fill="#cbd5e1" font-size="12">East x (m)</text>\n')
    parts.append(f'  <text transform="translate(16,{pad_t + plot_size / 2}) rotate(-90)" text-anchor="middle" fill="#cbd5e1" font-size="12">North y (m)</text>\n')

    # Clipped geometry layer (buildings/refinery, protected zone, target, trajectories)
    parts.append('  <g clip-path="url(#traj-clip)">\n')

    # Buildings / NY I-95 refinery & district collision footprints within the view window
    if site.buildings:
        for b in site.buildings:
            bx = sx(b.x_min)
            by = sy(b.y_max)
            bw = sx(b.x_max) - sx(b.x_min)
            bh = sy(b.y_min) - sy(b.y_max)
            parts.append(
                f'  <rect x="{bx:.1f}" y="{by:.1f}" width="{bw:.1f}" height="{bh:.1f}" '
                f'fill="#334155" stroke="#64748b" stroke-width="1"/>\n'
            )
            parts.append(
                f'  <text x="{bx + bw / 2:.1f}" y="{by + bh / 2 + 4:.1f}" text-anchor="middle" fill="#cbd5e1" font-size="9">{html.escape(b.name)}</text>\n'
            )
    else:
        for b in nearby_collision_buildings(site.outer_half_size, world_id=site.world_id):
            poly = b.get("polygon") or []
            if len(poly) < 3:
                continue
            pxs = [p[0] for p in poly]
            pys = [p[1] for p in poly]
            if max(pxs) < x_min or min(pxs) > x_max or max(pys) < y_min or min(pys) > y_max:
                continue
            is_refinery = "refinery" in str(b.get("name", "")).lower() or "refinery" in str(b.get("category", "")).lower()
            fill = "#334155" if is_refinery else "#1e293b"
            stroke = "#64748b" if is_refinery else "#475569"
            pts_str = " ".join(f"{sx(float(pt[0])):.1f},{sy(float(pt[1])):.1f}" for pt in poly)
            parts.append(
                f'  <polygon points="{pts_str}" fill="{fill}" fill-opacity="0.7" stroke="{stroke}" stroke-width="0.8"/>\n'
            )

    # Inner protected zone
    pw = (2.0 * p_half / (2.0 * half)) * plot_size
    parts.append(
        f'  <rect x="{sx(cx - p_half):.1f}" y="{sy(cy + p_half):.1f}" width="{pw:.1f}" height="{pw:.1f}" '
        f'fill="rgba(239,68,68,0.12)" stroke="#ef4444" stroke-width="2"/>\n'
    )

    # Launch point marker
    lx0, ly0, _ = site.default_start
    parts.append(f'  <circle cx="{sx(lx0):.1f}" cy="{sy(ly0):.1f}" r="4.5" fill="#94a3b8" stroke="#f8fafc" stroke-width="1.2"/>\n')

    # Target waypoint
    tx, ty, _ = site.target_waypoint
    parts.append(f'  <circle cx="{sx(tx):.1f}" cy="{sy(ty):.1f}" r="7" fill="none" stroke="#22c55e" stroke-width="2"/>\n')
    parts.append(f'  <circle cx="{sx(tx):.1f}" cy="{sy(ty):.1f}" r="2.5" fill="#22c55e"/>\n')

    # Trajectories
    for key, pts in traces.items():
        if not pts:
            continue
        color = SCENARIO_COLORS.get(key, "#e2e8f0")
        coords = " ".join(f'{sx(p["p_reference"]["x"]):.1f},{sy(p["p_reference"]["y"]):.1f}' for p in pts[::2])
        parts.append(f'  <polyline fill="none" stroke="{color}" stroke-width="2.4" points="{coords}"/>\n')
        if key == "gnss_spoofing":
            rep = " ".join(f'{sx(p["p_reported"]["x"]):.1f},{sy(p["p_reported"]["y"]):.1f}' for p in pts[::3])
            parts.append(f'  <polyline fill="none" stroke="#fca5a5" stroke-width="1.5" stroke-dasharray="4,4" points="{rep}"/>\n')

    parts.append('  </g>\n')

    # Legend panel
    lx, ly = 576, 95
    parts.append(f'  <rect x="{lx}" y="{ly}" width="282" height="332" rx="8" fill="#1e293b" stroke="#334155"/>\n')
    parts.append(f'  <text x="{lx + 16}" y="{ly + 26}" fill="#f8fafc" font-size="14" font-weight="700">Legend (Simulated Runs)</text>\n')
    row_y = ly + 52
    for key in traces:
        color = SCENARIO_COLORS.get(key, "#e2e8f0")
        lbl = SCENARIO_LABELS.get(key, key)
        parts.append(f'  <line x1="{lx + 16}" y1="{row_y - 4}" x2="{lx + 42}" y2="{row_y - 4}" stroke="{color}" stroke-width="3"/>\n')
        parts.append(f'  <text x="{lx + 52}" y="{row_y}" fill="#e2e8f0" font-size="12">{html.escape(lbl)}</text>\n')
        row_y += 26
    parts.append(f'  <line x1="{lx + 16}" y1="{row_y - 4}" x2="{lx + 42}" y2="{row_y - 4}" stroke="#fca5a5" stroke-width="2" stroke-dasharray="4,3"/>\n')
    parts.append(f'  <text x="{lx + 52}" y="{row_y}" fill="#fca5a5" font-size="11">GNSS Spoofed p_reported(k)</text>\n')
    row_y += 26
    parts.append(f'  <rect x="{lx + 16}" y="{row_y - 12}" width="16" height="12" fill="#334155" stroke="#64748b"/>\n')
    parts.append(f'  <text x="{lx + 42}" y="{row_y - 2}" fill="#cbd5e1" font-size="11">Refinery &amp; Building Footprints</text>\n')
    row_y += 24
    parts.append(f'  <rect x="{lx + 16}" y="{row_y - 12}" width="16" height="12" fill="rgba(239,68,68,0.2)" stroke="#ef4444"/>\n')
    parts.append(f'  <text x="{lx + 42}" y="{row_y - 2}" fill="#cbd5e1" font-size="11">Inner Protected Zone (100x100m)</text>\n')
    row_y += 24
    parts.append(f'  <rect x="{lx + 16}" y="{row_y - 12}" width="16" height="12" fill="none" stroke="#38bdf8" stroke-dasharray="3,2"/>\n')
    parts.append(f'  <text x="{lx + 42}" y="{row_y - 2}" fill="#cbd5e1" font-size="11">Safety envelope: +/-{site.outer_half_size:g} m</text>\n')
    parts.append(f'  <text x="{lx + 16}" y="{row_y + 20}" fill="#94a3b8" font-size="10">Mission zoom; Unauth Cmd trace is RTH.</text>\n')

    parts.append("</svg>\n")
    out_path.write_text("".join(parts), encoding="utf-8")


def render_ek_timeseries_svg(traces: Dict[str, List[Dict[str, Any]]], out_path: Path) -> None:
    """Render position disagreement e(k) over time across scenarios."""
    w, h = 880, 440
    pl, pt, pw, ph = 65, 80, 600, 300
    max_t = 120.0
    max_ek = 10.0
    for pts in traces.values():
        for p in pts:
            max_ek = max(max_ek, float(p["e_k"]))
            max_t = max(max_t, float(p["time_s"]))
    max_ek = min(100.0, max_ek * 1.1)

    def sx(t: float) -> float:
        return pl + (t / max_t) * pw

    def sy(ek: float) -> float:
        return pt + ph - (min(ek, max_ek) / max_ek) * ph

    parts = [_svg_header(w, h, "Position Disagreement e(k) = || p_reported(k) - p_reference(k) ||", "Threshold (4.5 m) triggers navigation inconsistency alert (not proof of attack type)")]
    parts.append(f'  <rect x="{pl}" y="{pt}" width="{pw}" height="{ph}" fill="#111c33" stroke="#334155"/>\n')

    # Threshold line at 4.5 m
    th_y = sy(4.5)
    parts.append(f'  <line x1="{pl}" y1="{th_y:.1f}" x2="{pl + pw}" y2="{th_y:.1f}" stroke="#facc15" stroke-width="1.5" stroke-dasharray="5,4"/>\n')
    parts.append(f'  <text x="{pl + 8}" y="{th_y - 6:.1f}" fill="#facc15" font-size="11">Inconsistency Threshold (4.5 m)</text>\n')

    for key, pts in traces.items():
        if not pts:
            continue
        color = SCENARIO_COLORS.get(key, "#e2e8f0")
        poly = " ".join(f'{sx(p["time_s"]):.1f},{sy(p["e_k"]):.1f}' for p in pts[::2])
        parts.append(f'  <polyline fill="none" stroke="{color}" stroke-width="2.2" points="{poly}"/>\n')

    # Axes labels
    for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
        val = max_ek * frac
        yy = sy(val)
        parts.append(f'  <text x="{pl - 8}" y="{yy + 4:.1f}" text-anchor="end" fill="#94a3b8" font-size="11">{val:.0f} m</text>\n')
        tval = max_t * frac
        xx = sx(tval)
        parts.append(f'  <text x="{xx:.1f}" y="{pt + ph + 18}" text-anchor="middle" fill="#94a3b8" font-size="11">{tval:.0f}s</text>\n')

    lx, ly = 685, 88
    parts.append(f'  <rect x="{lx}" y="{ly}" width="175" height="210" rx="8" fill="#1e293b" stroke="#334155"/>\n')
    ry = ly + 28
    for key in traces:
        color = SCENARIO_COLORS.get(key, "#e2e8f0")
        lbl = SCENARIO_LABELS.get(key, key)
        parts.append(f'  <line x1="{lx + 12}" y1="{ry - 4}" x2="{lx + 32}" y2="{ry - 4}" stroke="{color}" stroke-width="3"/>\n')
        parts.append(f'  <text x="{lx + 40}" y="{ry}" fill="#e2e8f0" font-size="11">{html.escape(lbl)}</text>\n')
        ry += 26

    parts.append("</svg>\n")
    out_path.write_text("".join(parts), encoding="utf-8")


def render_outcome_metrics_svg(summary: Dict[str, Any], out_path: Path) -> None:
    """Render grouped bar chart comparing completion, total/safe disruption, and safety breach rates."""
    scenarios = summary.get("scenarios", {})
    keys = list(scenarios.keys())
    w, h = 880, 440
    pl, pt, pw, ph = 65, 85, 770, 270
    parts = [_svg_header(w, h, "Quantitative Comparison Across Simulated Scenarios", f'Monte Carlo Evaluation (total={summary.get("total_trials", 0)} simulated trials)')]
    parts.append(f'  <rect x="{pl}" y="{pt}" width="{pw}" height="{ph}" fill="#111c33" stroke="#334155"/>\n')

    for pct in (0, 25, 50, 75, 100):
        yy = pt + ph - (pct / 100.0) * ph
        parts.append(f'  <line x1="{pl}" y1="{yy:.1f}" x2="{pl + pw}" y2="{yy:.1f}" stroke="#1e293b"/>\n')
        parts.append(f'  <text x="{pl - 8}" y="{yy + 4:.1f}" text-anchor="end" fill="#94a3b8" font-size="11">{pct}%</text>\n')

    n = max(1, len(keys))
    group_w = pw / n
    bar_gap = 4.0
    bar_w = min(22.0, (group_w * 0.78 - 3 * bar_gap) / 4.0)
    group_bars_w = 4 * bar_w + 3 * bar_gap

    for idx, k in enumerate(keys):
        st = scenarios[k]
        total_disr = st.get("total_disruption_rate", max(0.0, 1.0 - st["mission_completion_rate"]))
        gx = pl + idx * group_w + (group_w - group_bars_w) / 2.0
        metrics: List[Tuple[str, float, str]] = [
            ("Completion", st["mission_completion_rate"], "#3b82f6"),
            ("Total Disruption", total_disr, "#f59e0b"),
            ("Safe Disruption", st["safe_disruption_rate"], "#22c55e"),
            ("Safety Breach", st["safety_breach_rate"], "#ef4444"),
        ]
        for b_i, (_, val, col) in enumerate(metrics):
            bh = val * ph
            bx = gx + b_i * (bar_w + bar_gap)
            by = pt + ph - bh
            parts.append(f'  <rect x="{bx:.1f}" y="{by:.1f}" width="{bar_w:.1f}" height="{bh:.1f}" fill="{col}" rx="2"/>\n')
            parts.append(f'  <text x="{bx + bar_w / 2:.1f}" y="{by - 5:.1f}" text-anchor="middle" fill="#cbd5e1" font-size="9.5">{val * 100:.0f}%</text>\n')

        lbl = SCENARIO_LABELS.get(k, k)
        parts.append(f'  <text x="{pl + idx * group_w + group_w / 2:.1f}" y="{pt + ph + 22}" text-anchor="middle" fill="#e2e8f0" font-size="11">{html.escape(lbl)}</text>\n')

    # Legend
    ly = pt + ph + 44
    legend_items = [
        ("Mission Completion", "#3b82f6"),
        ("Total Disruption", "#f59e0b"),
        ("Safe Disruption", "#22c55e"),
        ("Safety Breach", "#ef4444"),
    ]
    for i, (name, col) in enumerate(legend_items):
        lx = pl + i * 195
        parts.append(f'  <rect x="{lx}" y="{ly}" width="14" height="14" fill="{col}" rx="2"/>\n')
        parts.append(f'  <text x="{lx + 20}" y="{ly + 11}" fill="#e2e8f0" font-size="12">{name}</text>\n')

    parts.append("</svg>\n")
    out_path.write_text("".join(parts), encoding="utf-8")


def render_confusion_matrix_svg(summary: Dict[str, Any], out_path: Path) -> None:
    """Render 2x2 confusion matrix and derived classifier metrics."""
    cm = summary.get("confusion_matrix", {})
    w, h = 760, 400
    parts = [_svg_header(w, h, "Anomaly / Attack-Effect Detection Confusion Matrix", "Evaluated across simulated attack scenarios vs. baseline & benign-noisy control trials")]

    cells = [
        (160, 120, "True Positive (TP)", cm.get("tp", 0), "#14532d", "#4ade80"),
        (330, 120, "False Negative (FN)", cm.get("fn", 0), "#7f1d1d", "#fca5a5"),
        (160, 225, "False Positive (FP)", cm.get("fp", 0), "#78350f", "#fcd34d"),
        (330, 225, "True Negative (TN)", cm.get("tn", 0), "#1e3a8a", "#93c5fd"),
    ]
    parts.append('  <text x="240" y="106" text-anchor="middle" fill="#cbd5e1" font-size="12" font-weight="700">Predicted: Anomaly</text>\n')
    parts.append('  <text x="410" y="106" text-anchor="middle" fill="#cbd5e1" font-size="12" font-weight="700">Predicted: Nominal</text>\n')
    parts.append('  <text x="145" y="175" text-anchor="end" fill="#cbd5e1" font-size="12" font-weight="700">Actual: Attack</text>\n')
    parts.append('  <text x="145" y="280" text-anchor="end" fill="#cbd5e1" font-size="12" font-weight="700">Actual: Benign</text>\n')

    for x, y, lbl, val, bg, fg in cells:
        parts.append(f'  <rect x="{x}" y="{y}" width="160" height="95" rx="6" fill="{bg}" stroke="#334155"/>\n')
        parts.append(f'  <text x="{x + 80}" y="{y + 42}" text-anchor="middle" fill="#ffffff" font-size="26" font-weight="700">{val}</text>\n')
        parts.append(f'  <text x="{x + 80}" y="{y + 68}" text-anchor="middle" fill="{fg}" font-size="11">{lbl}</text>\n')

    mx, my = 525, 120
    parts.append(f'  <rect x="{mx}" y="{my}" width="205" height="200" rx="8" fill="#1e293b" stroke="#334155"/>\n')
    stats = [
        ("Accuracy", cm.get("accuracy", 0.0)),
        ("Precision", cm.get("precision", 0.0)),
        ("Recall", cm.get("recall", 0.0)),
        ("F1-score", cm.get("f1_score", 0.0)),
        ("False Positive Rate", cm.get("false_positive_rate", 0.0)),
    ]
    ry = my + 34
    for name, v in stats:
        parts.append(f'  <text x="{mx + 16}" y="{ry}" fill="#cbd5e1" font-size="12">{name}</text>\n')
        parts.append(f'  <text x="{mx + 188}" y="{ry}" text-anchor="end" fill="#38bdf8" font-size="13" font-weight="700">{v * 100:.1f}%</text>\n')
        ry += 34

    parts.append("</svg>\n")
    out_path.write_text("".join(parts), encoding="utf-8")
