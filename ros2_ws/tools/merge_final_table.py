#!/usr/bin/env python3
"""Assemble the five-method comparison table from the individual campaigns.

Sources
-------
  dwa      results/gazebo_core_fix/summary.csv   labels baseline*
  dwb      results/external/summary.csv          labels dwb*
  mppi     results/external/summary.csv          labels mppi*
  ra_dwa   results/external_v3/summary.csv       labels ra_dwa*
  proposed results/external_v3/summary.csv       labels proposed*

Rows that never executed (goal rejected / action server absent) are dropped,
the rest are re-labelled as ``<method>_r<k>`` so that the summariser and the
figure scripts see one flat table.

Usage:  tools/merge_final_table.py [--out results/final]
"""

from __future__ import annotations

import argparse
import csv
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

SOURCES = {
    "dwa": (ROOT / "results/gazebo_core_fix/summary.csv", r"^baseline(_[rp]\d+)*$"),
    "dwb": (ROOT / "results/external/summary.csv", r"^dwb(_[rp]\d+)*$"),
    "mppi": (ROOT / "results/external/summary.csv", r"^mppi(_[rp]\d+)*$"),
    "ra_dwa": (ROOT / "results/external_v3/summary.csv", r"^ra_dwa(_[rp]\d+)*$"),
    # the proposed method uses the pre-guard build (closing_aware_stop = false),
    # i.e. exactly the controller of the ablation campaign
    "proposed": (ROOT / "results/gazebo_core_fix/summary.csv", r"^proposed(_[rp]\d+)*$"),
}
VOID = {"rejected", "no_server", "missing"}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default="results/final")
    args = parser.parse_args()
    out = ROOT / args.out
    out.mkdir(parents=True, exist_ok=True)

    rows: list[dict] = []
    fields: list[str] | None = None
    for method, (path, pattern) in SOURCES.items():
        if not path.is_file():
            print(f"warning: {path} missing, skipped")
            continue
        regex = re.compile(pattern)
        for row in csv.DictReader(path.open(encoding="utf-8")):
            if not regex.match(row.get("label", "")) or row.get("status") in VOID:
                continue
            fields = fields or []
            for key in list(row.keys()) + ['method']:
                if key not in fields:
                    fields.append(key)
            row = dict(row)
            row["label"] = f"{method}{row['label'][len(row['label'].split('_r')[0]):]}"
            row["method"] = method
            rows.append(row)

    target = out / "summary.csv"
    with target.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields, restval="")
        writer.writeheader()
        writer.writerows(rows)
    print(f"wrote {target} ({len(rows)} rows)")
    counts: dict[tuple[str, str], int] = {}
    for row in rows:
        key = (row["method"], row["scenario"])
        counts[key] = counts.get(key, 0) + 1
    for key in sorted(counts):
        print(f"  {key[0]:9s} {key[1]:16s} n={counts[key]}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
