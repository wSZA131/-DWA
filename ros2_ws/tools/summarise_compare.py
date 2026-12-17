#!/usr/bin/env python3
"""Aggregate the external-baseline campaign (results/external/summary.csv).

Reports the four paper tables worth of numbers for the stock Nav2 controllers
(DWB, MPPI, RPP) and the proposed controller, all measured with the same
recorder:

  * duration, path length, minimum lidar range d and footprint gap C = d - r
  * success / collision rate
  * per-cycle compute cost: wall clock (mean, p95), process CPU (mean)

Runs whose goal was never executed (``rejected`` / ``no_server``) are dropped:
they carry no navigation information and are re-run by the suite.

Usage:  tools/summarise_compare.py [--csv results/external/summary.csv]
"""

from __future__ import annotations

import argparse
import csv
import re
import statistics as stats
from collections import defaultdict
from pathlib import Path

LABELS = {
    "dwa": "DWA",
    "ra_dwa": "RA-DWA",
    "dwb": "DWB",
    "mppi": "MPPI",
    "rpp": "RPP",
    "proposed": "Proposed (ours)",
}
ORDER = ["dwa", "dwb", "mppi", "ra_dwa", "proposed"]
KNOWN_SCENARIOS = ["open_hall", "narrow_corridor", "intersection", "dense_obstacles",
                   "intersection_slow", "intersection_fast"]
VOID_STATUS = {"rejected", "no_server"}
ROBOT_RADIUS = 0.22

TAG = re.compile(r"^(?P<variant>[a-z_]+?)(?:_[rp]\d+)+$|^(?P<plain>[a-z_]+)$")


def load(path: Path) -> list[dict]:
    rows = []
    with path.open(encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            match = TAG.match(row["label"])
            if not match or row["status"] in VOID_STATUS:
                continue
            row["variant"] = match.group("variant") or match.group("plain")
            rows.append(row)
    return rows


def number(row: dict, key: str) -> float | None:
    value = row.get(key, "")
    if value in ("", "inf", None):
        return None
    try:
        return float(value)
    except ValueError:
        return None


def mean_std(values: list[float]) -> tuple[float, float]:
    if not values:
        return float("nan"), 0.0
    if len(values) == 1:
        return values[0], 0.0
    return stats.mean(values), stats.stdev(values)


def aggregate(rows: list[dict]) -> dict:
    groups = defaultdict(list)
    for row in rows:
        groups[(row["variant"], row["scenario"])].append(row)

    out = {}
    for key, group in groups.items():
        durations = [row["duration"] and float(row["duration"]) for row in group]
        lengths = [row["path_length"] and float(row["path_length"]) for row in group]
        ranges = [d for d in (number(row, "min_clearance") for row in group) if d]
        latencies = [lat for lat in (number(row, "latency_mean_ms") for row in group) if lat]
        p95s = [p for p in (number(row, "latency_p95_ms") for row in group) if p]
        cpu = [c for c in (number(row, "proc_cpu_mean_ms") for row in group) if c]
        successes = [row["success"] == "True" or row["status"] == "succeeded" for row in group]
        collisions = [number(row, "min_clearance") is not None
                      and number(row, "min_clearance") <= ROBOT_RADIUS for row in group]
        out[key] = {
            "runs": len(group),
            "success": 100.0 * sum(successes) / len(group),
            "collision": 100.0 * sum(collisions) / len(group),
            "duration": mean_std([d for d in durations if d is not None]),
            "length": mean_std([l for l in lengths if l is not None]),
            "range": mean_std(ranges),
            "gap": mean_std([r - ROBOT_RADIUS for r in ranges]),
            "latency": mean_std(latencies),
            "latency_p95": mean_std(p95s),
            "cpu": mean_std(cpu),
            "statuses": [row["status"] for row in group],
        }
    return out


def fmt(pair: tuple[float, float], digits: int = 1) -> str:
    value, std = pair
    if value != value:
        return "--"
    return f"{value:.{digits}f} ± {std:.{digits}f}" if std > 1e-9 else f"{value:.{digits}f}"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", default="results/external/summary.csv")
    args = parser.parse_args()

    path = Path(args.csv)
    rows = load(path)
    if not rows:
        print(f"no rows in {path}")
        return 1
    summary = aggregate(rows)
    seen = {row["scenario"] for row in rows}
    scenarios = [s for s in KNOWN_SCENARIOS if s in seen] + sorted(seen - set(KNOWN_SCENARIOS))

    lines = ["# External baseline comparison", ""]
    lines.append("| Scenario | Method | n | Succ. | Coll. | Length [m] | Time [s] | "
                 "d [m] | C = d - r [m] |")
    lines.append("|---|---|---|---|---|---|---|---|---|")
    for scenario in scenarios:
        for variant in ORDER:
            item = summary.get((variant, scenario))
            if not item:
                continue
            lines.append(
                f"| {scenario} | {LABELS[variant]} | {item['runs']} | "
                f"{item['success']:.0f}% | {item['collision']:.0f}% | "
                f"{fmt(item['length'], 2)} | {fmt(item['duration'], 1)} | "
                f"{fmt(item['range'], 2)} | {fmt(item['gap'], 2)} |")

    lines += ["", "## Per-cycle compute cost", "",
              "| Method | wall mean [ms] | wall p95 [ms] | process CPU [ms] | share of 66.7 ms |",
              "|---|---|---|---|---|"]
    for variant in ORDER:
        cells = [summary.get((variant, s)) for s in scenarios]
        walls = [c["latency"][0] for c in cells if c]
        p95s = [c["latency_p95"][0] for c in cells if c]
        cpus = [c["cpu"][0] for c in cells if c]
        if not walls:
            continue
        wall = stats.mean(walls)
        p95 = stats.mean(p95s)
        cpu = stats.mean(cpus)
        lines.append(f"| {LABELS[variant]} | {wall:.2f} | {p95:.2f} | {cpu:.2f} | "
                     f"{100.0 * wall / 66.7:.1f}% |")

    lines += ["", "## Status of every run", ""]
    for variant in ORDER:
        for scenario in scenarios:
            item = summary.get((variant, scenario))
            if item:
                lines.append(f"- {variant}/{scenario} (n={item['runs']}): "
                             + ", ".join(item["statuses"]))

    out = path.parent / "compare.md"
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    print(f"\nwritten to {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
