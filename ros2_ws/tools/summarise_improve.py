#!/usr/bin/env python3
"""Summarise the staged C-scenario improvement campaign.

Usage:  tools/summarise_improve.py results/improve_s1_arc [...]
Reports success / collision / duration / min-gap over all episodes in each
directory, grouped by scenario.  A footprint gap C = d - 0.22 <= 0 counts as a
collision.
"""
from __future__ import annotations

import glob
import json
import os
import statistics as st
import sys
from collections import defaultdict

R = 0.22


def main(argv: list[str]) -> int:
    for d in argv[1:]:
        rows = []
        for path in sorted(glob.glob(os.path.join(d, "*.json"))):
            if path.endswith("summary.json"):
                continue
            with open(path, encoding="utf-8") as handle:
                row = json.load(handle)
            if row.get("status") not in ("rejected", "no_server"):
                rows.append(row)
        print(f"\n=== {d}  (n={len(rows)}) ===")
        groups = defaultdict(list)
        for row in rows:
            groups[row.get("scenario", "?")].append(row)
        for scenario, group in sorted(groups.items()):
            succ = sum(r["status"] == "succeeded" for r in group)
            coll = sum(float(r["min_clearance"]) <= R for r in group
                       if r.get("min_clearance") not in ("", "inf"))
            times = [float(r["duration"]) for r in group
                     if r.get("duration") not in ("", "inf")]
            gaps = [float(r["min_clearance"]) - R for r in group
                    if r.get("min_clearance") not in ("", "inf")]
            print(f"  {scenario}: succ {succ}/{len(group)} ({100*succ/len(group):.0f}%), "
                  f"collision {coll}, "
                  f"time {st.mean(times):.1f}s, gap {st.mean(gaps):.3f}m")
            for r in group:
                dmin = float(r["min_clearance"]) if r.get("min_clearance") not in ("", "inf") else float("nan")
                dur = r.get("duration", "")
                dur = f"{dur:.1f}" if isinstance(dur, (int, float)) else str(dur)[:6]
                print(f"    {r.get('label','?'):28s} {r['status']:10s} "
                      f"t={dur:6s} d={dmin:.3f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
