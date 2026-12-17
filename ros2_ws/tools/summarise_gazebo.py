#!/usr/bin/env python3
"""Aggregate results/gazebo/summary.csv into the paper tables.

Repeated runs are tagged ``<variant>_r<k>`` and different dynamic-obstacle
phases ``<variant>_p<delay>``; both are collapsed back to the controller name
so that every cell reports mean ± std over the repetitions.

Usage:  tools/summarise_gazebo.py [--csv results/gazebo/summary.csv]
"""

from __future__ import annotations

import argparse
import csv
import re
import statistics as stats
from collections import defaultdict
from pathlib import Path

LABELS = {
    "baseline": "Baseline DWA (fixed)",
    "adaptive_horizon": "Adaptive horizon only",
    "adaptive_weight": "Adaptive weight only",
    "proposed": "Proposed (joint adaptive)",
}
ORDER = ["baseline", "adaptive_horizon", "adaptive_weight", "proposed"]
# Preferred publication order; scenarios that only exist in the results are
# appended alphabetically so that a new map does not require editing this file.
KNOWN_SCENARIOS = ["open_hall", "narrow_corridor", "intersection", "dense_obstacles",
                   "intersection_slow", "intersection_fast"]

ROBOT_RADIUS = 0.22

# One or more suffixes: _r<k> for repetitions, _p<delay> for obstacle phases,
# possibly both (proposed_r2_p3).
TAG = re.compile(r"^(?P<variant>[a-z_]+?)(?:_[rp]\d+)+$|^(?P<plain>[a-z_]+)$")


def scenario_order(rows: list[dict]) -> list[str]:
    seen = {row["scenario"] for row in rows}
    ordered = [name for name in KNOWN_SCENARIOS if name in seen]
    return ordered + sorted(seen - set(ordered))


def footprint_gap(row: dict) -> float | None:
    """Footprint clearance C = d - r (rows written before min_gap fell back)."""
    value = row.get("min_gap", "")
    if value not in ("", "inf", None):
        return float(value)
    clearance = row.get("min_clearance", "")
    if clearance in ("", "inf", None):
        return None
    return float(clearance) - ROBOT_RADIUS


def load(path: Path) -> list[dict]:
    rows = []
    with path.open(encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            match = TAG.match(row["label"])
            if not match:
                continue
            row["variant"] = match.group("variant") or match.group("plain")
            rows.append(row)
    return rows


def aggregate(rows: list[dict]) -> dict:
    groups = defaultdict(list)
    for row in rows:
        groups[(row["variant"], row["scenario"])].append(row)

    summary = {}
    for key, group in groups.items():
        durations = [float(r["duration"]) for r in group]
        lengths = [float(r["path_length"]) for r in group]
        gaps = [gap for gap in (footprint_gap(r) for r in group) if gap is not None]
        successes = [r["success"] == "True" for r in group]
        collisions = [r.get("collision") == "True" or
                      (footprint_gap(r) is not None and footprint_gap(r) <= 0.0)
                      for r in group]
        summary[key] = {
            "runs": len(group),
            "success_rate": 100.0 * sum(successes) / len(group),
            "collision_rate": 100.0 * sum(collisions) / len(group),
            "duration": stats.mean(durations),
            "duration_std": stats.pstdev(durations) if len(durations) > 1 else 0.0,
            "length": stats.mean(lengths),
            "length_std": stats.pstdev(lengths) if len(lengths) > 1 else 0.0,
            "gap": stats.mean(gaps) if gaps else float("nan"),
            "gap_std": stats.pstdev(gaps) if len(gaps) > 1 else 0.0,
            "statuses": [r["status"] for r in group],
        }
    return summary


def fmt(value: float, std: float, digits: int = 1) -> str:
    if value != value:  # nan
        return "--"
    if std > 1e-9:
        return f"{value:.{digits}f} ± {std:.{digits}f}"
    return f"{value:.{digits}f}"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", default="results/gazebo/summary.csv")
    args = parser.parse_args()

    path = Path(args.csv)
    rows = load(path)
    if not rows:
        print(f"no rows in {path}")
        return 1
    summary = aggregate(rows)
    scenarios = scenario_order(rows)

    lines = ["# Gazebo results (repeated runs)", ""]
    lines.append("| Controller | Scenario | Runs | Success | Collision | Path length [m] | "
                 "Time [s] | Min. footprint gap C_min = d - r [m] |")
    lines.append("|---|---|---|---|---|---|---|---|")
    for variant in ORDER:
        for scenario in scenarios:
            item = summary.get((variant, scenario))
            if not item:
                continue
            lines.append(
                f"| {LABELS.get(variant, variant)} | {scenario} | {item['runs']} | "
                f"{item['success_rate']:.0f}% | {item['collision_rate']:.0f}% | "
                f"{fmt(item['length'], item['length_std'], 2)} | "
                f"{fmt(item['duration'], item['duration_std'], 1)} | "
                f"{fmt(item['gap'], item['gap_std'], 2)} |")

    lines += ["", "## Status of every run", ""]
    for variant in ORDER:
        for scenario in scenarios:
            item = summary.get((variant, scenario))
            if item:
                lines.append(f"- {variant}/{scenario}: " + ", ".join(item["statuses"]))

    lines += ["", "## LaTeX (time [s] / minimum footprint gap [m])", "", "```latex"]
    lines.append("\\begin{tabular}{l" + "c" * len(scenarios) + "}")
    lines.append("\\toprule")
    lines.append("Controller & " + " & ".join(scenarios) + " \\\\")
    lines.append("\\midrule")
    for variant in ORDER:
        cells = []
        for scenario in scenarios:
            item = summary.get((variant, scenario))
            cells.append("--" if not item else
                         f"{item['duration']:.1f} / {item['gap']:.2f}")
        lines.append(f"{LABELS.get(variant, variant)} & " + " & ".join(cells) + " \\\\")
    lines.append("\\bottomrule")
    lines.append("\\end{tabular}")
    lines.append("```")

    out = path.parent / "table.md"
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    print(f"\nwritten to {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
