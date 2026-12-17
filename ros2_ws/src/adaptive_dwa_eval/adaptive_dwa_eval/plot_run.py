#!/usr/bin/env python3
"""Plot a recorded Gazebo episode (trajectory + adaptation signals).

Usage
-----
  ros2 run adaptive_dwa_eval plot_run <label>_<scenario>.csv [--scenario open_hall]
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import numpy as np


def read_series(path: Path) -> dict[str, np.ndarray]:
    with path.open(encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    series: dict[str, np.ndarray] = {}
    for key in rows[0].keys():
        values = []
        for row in rows:
            try:
                values.append(float(row[key]))
            except (TypeError, ValueError):
                values.append(float("nan"))
        series[key] = np.array(values)
    return series


def load_scenario(name: str) -> dict | None:
    for candidate in (Path("scenarios") / f"{name}.json",
                      Path("../../scenarios") / f"{name}.json"):
        if candidate.is_file():
            import json
            return json.loads(candidate.read_text(encoding="utf-8"))
    return None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", help="recorded episode csv")
    parser.add_argument("--scenario", default=None, help="scenario name for the walls")
    parser.add_argument("--out", default=None, help="output png")
    args = parser.parse_args()

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    path = Path(args.csv)
    data = read_series(path)
    scenario_name = args.scenario or path.stem.split("_", 1)[-1]
    scenario = load_scenario(scenario_name)

    fig = plt.figure(figsize=(11, 7.5))
    grid = fig.add_gridspec(2, 2, width_ratios=[1.15, 1.0])
    axis = fig.add_subplot(grid[:, 0])

    if scenario:
        for x, y, width, height in scenario["walls"]:
            axis.add_patch(plt.Rectangle((x, y), width, height, color="0.25"))
        axis.plot(*scenario["goal"], "r*", markersize=14, label="goal")
        axis.plot(*scenario["start"][:2], "go", markersize=6, label="start")
    # Prefer the AMCL pose (map frame): /odom lives in the odometry frame,
    # which is rotated by the spawn yaw and would not align with the walls.
    if "map_x" in data and np.isfinite(data["map_x"]).any():
        axis.plot(data["map_x"], data["map_y"], color="tab:blue", linewidth=1.6,
                  label="trajectory (map)")
    else:
        axis.plot(data["x"], data["y"], color="tab:blue", linewidth=1.6, label="trajectory")
    if "gt_x" in data and np.isfinite(data["gt_x"]).any():
        axis.plot(data["gt_x"], data["gt_y"], color="tab:orange", linestyle="--",
                  linewidth=1.0, label="ground truth")
    axis.set_aspect("equal")
    axis.set_xlabel("x [m]")
    axis.set_ylabel("y [m]")
    axis.set_title(path.stem)
    axis.legend(fontsize=8)
    axis.grid(alpha=0.3)

    axes = [fig.add_subplot(grid[0, 1]), fig.add_subplot(grid[1, 1])]
    axes[0].plot(data["t"], data["horizon"], color="tab:green", label="T_t [s]")
    axes[0].plot(data["t"], data["risk"], color="tab:red", linestyle="--", label="R_t")
    axes[0].plot(data["t"], data["free_ratio"], color="tab:blue", linestyle=":", label="F_t")
    axes[0].set_ylabel("value")
    axes[0].legend(fontsize=8)
    axes[0].grid(alpha=0.3)
    axes[0].set_title("adaptation signals")

    axes[1].plot(data["t"], data["weight"], color="tab:purple", label="w_obs(t)")
    axes[1].plot(data["t"], data["min_scan"], color="tab:brown", label="min range [m]")
    axes[1].plot(data["t"], data["v"], color="tab:olive", label="v [m/s]")
    axes[1].set_xlabel("t [s]")
    axes[1].set_ylabel("value")
    axes[1].legend(fontsize=8)
    axes[1].grid(alpha=0.3)
    axes[1].set_title("safety / speed")

    fig.tight_layout()
    out = Path(args.out) if args.out else path.with_suffix(".png")
    fig.savefig(out, dpi=170)
    print(f"saved {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
