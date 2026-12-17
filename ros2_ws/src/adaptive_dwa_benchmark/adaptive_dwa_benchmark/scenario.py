"""Scenario description, occupancy grid and simulated 2D lidar.

The offline benchmark re-uses the very same scenario JSON files that drive the
Gazebo worlds (``scenarios/*.json``), so the closed-loop evaluation in
simulation and the exhaustive evaluation on the grid describe the same geometry
and the same dynamic obstacle.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

ROBOT_RADIUS = 0.22

try:  # scipy is available in the target environment, the fallback keeps the tool usable without it
    from scipy import ndimage

    def _distance_transform(occupied: np.ndarray, resolution: float) -> np.ndarray:
        return ndimage.distance_transform_edt(~occupied) * resolution
except Exception:  # pragma: no cover - fallback path
    def _distance_transform(occupied: np.ndarray, resolution: float) -> np.ndarray:
        inf = 1e9
        dist = np.where(occupied, 0.0, inf)
        for _ in range(2):
            for iy in range(dist.shape[0]):
                for ix in range(dist.shape[1]):
                    d = dist[iy, ix]
                    if d == 0.0:
                        continue
                    for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                        y, x = iy + dy, ix + dx
                        if 0 <= y < dist.shape[0] and 0 <= x < dist.shape[1]:
                            d = min(d, dist[y, x] + 1.0)
                    dist[iy, ix] = d
        return dist * resolution


@dataclass
class DynamicObstacle:
    """Patrolling circular obstacle (the Gazebo ``dynamic_obstacle`` model)."""

    x: float
    y_start: float
    y_min: float
    y_max: float
    speed: float
    radius: float = 0.28

    @property
    def period(self) -> float:
        """Time needed for one full patrol (up and down)."""
        return 2.0 * max(self.y_max - self.y_min, 1e-6) / max(self.speed, 1e-6)

    def position(self, t: float) -> tuple[float, float]:
        span = max(self.y_max - self.y_min, 1e-6)
        travel = (self.y_start - self.y_min + self.speed * t) % (2.0 * span)
        y = self.y_min + (travel if travel <= span else 2.0 * span - travel)
        return self.x, y

    def ray_range(self, origin: np.ndarray, angles: np.ndarray, t: float) -> np.ndarray:
        """Distance from ``origin`` to the circle along each ray (inf when missed)."""
        centre = np.array(self.position(t))
        relative = centre - origin
        projection = relative[0] * np.cos(angles) + relative[1] * np.sin(angles)
        closest = np.hypot(relative[0] - projection * np.cos(angles),
                           relative[1] - projection * np.sin(angles))
        hit = closest <= self.radius
        offset = np.sqrt(np.maximum(self.radius ** 2 - closest ** 2, 0.0))
        distance = projection - offset
        distance = np.where(hit & (distance > 0.0), distance, np.inf)
        return distance


@dataclass
class Scenario:
    name: str
    bounds: tuple[float, float, float, float]
    start: tuple[float, float, float]
    goal: tuple[float, float]
    timeout: float
    walls: list[tuple[float, float, float, float]]
    resolution: float = 0.05
    goal_tolerance: float = 0.20
    obstacle: DynamicObstacle | None = None
    description: str = ""

    @classmethod
    def load(cls, path: str | Path) -> "Scenario":
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
        obstacle = payload.get("obstacle")
        return cls(
            name=payload.get("name", Path(path).stem),
            bounds=tuple(payload["bounds"]),
            start=tuple(payload["start"]),
            goal=tuple(payload["goal"]),
            timeout=float(payload.get("timeout", 150.0)),
            walls=[tuple(wall) for wall in payload["walls"]],
            resolution=float(payload.get("resolution", 0.05)),
            goal_tolerance=float(payload.get("goal_tolerance", 0.20)),
            obstacle=DynamicObstacle(
                x=float(obstacle["x"]),
                y_start=float(obstacle.get("y", obstacle.get("y_min", 0.0))),
                y_min=float(obstacle["y_min"]),
                y_max=float(obstacle["y_max"]),
                speed=float(obstacle["speed"]),
                radius=float(obstacle.get("radius", 0.28)),
            ) if obstacle else None,
            description=payload.get("description", ""),
        )


class Grid:
    """Occupancy grid + clearance field + analytic ray caster."""

    def __init__(self, scenario: Scenario):
        self.scenario = scenario
        self.resolution = scenario.resolution
        min_x, min_y, max_x, max_y = scenario.bounds
        self.min_x, self.min_y = min_x, min_y
        self.nx = int(round((max_x - min_x) / self.resolution))
        self.ny = int(round((max_y - min_y) / self.resolution))

        xs = min_x + (np.arange(self.nx) + 0.5) * self.resolution
        ys = min_y + (np.arange(self.ny) + 0.5) * self.resolution
        self.xs, self.ys = xs, ys
        grid_x, grid_y = np.meshgrid(xs, ys)

        occupied = np.zeros((self.ny, self.nx), dtype=bool)
        for wall_x, wall_y, width, height in scenario.walls:
            occupied |= (
                (grid_x >= wall_x) & (grid_x <= wall_x + width) &
                (grid_y >= wall_y) & (grid_y <= wall_y + height))

        # NOTE: the benchmark uses the raw wall geometry. The real plugin sees
        # the *inflated* costmap, so the corridor is effectively tighter there
        # than here; this proxy is meant for quick ablation iterations and for
        # the adaptation figures, not as a substitute for the Gazebo numbers.
        self.occupied = occupied
        self.blocked = occupied
        self.wall_distance = _distance_transform(occupied, self.resolution)
        self.distance = self.wall_distance

    # ------------------------------------------------------------------ queries
    def clearance(self, x: float, y: float) -> float:
        ix = int((x - self.min_x) / self.resolution)
        iy = int((y - self.min_y) / self.resolution)
        if ix < 0 or iy < 0 or ix >= self.nx or iy >= self.ny:
            return 0.0
        return float(self.distance[iy, ix])

    def is_free(self, x: float, y: float) -> bool:
        ix = int((x - self.min_x) / self.resolution)
        iy = int((y - self.min_y) / self.resolution)
        if ix < 0 or iy < 0 or ix >= self.nx or iy >= self.ny:
            return False
        return not bool(self.blocked[iy, ix])

    def raycast(
        self,
        x: float,
        y: float,
        yaw: float,
        angles: np.ndarray,
        range_max: float,
        time: float = 0.0,
        step: float = 0.04,
    ) -> np.ndarray:
        """Ranges of a 2D lidar with ``len(angles)`` beams."""
        steps = np.arange(step, range_max + step, step)
        world_angles = yaw + angles
        px = x + np.outer(np.cos(world_angles), steps)
        py = y + np.outer(np.sin(world_angles), steps)

        ix = ((px - self.min_x) / self.resolution).astype(np.int32)
        iy = ((py - self.min_y) / self.resolution).astype(np.int32)
        inside = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)

        hits = np.zeros(px.shape, dtype=bool)
        hits[inside] = self.occupied[iy[inside], ix[inside]]
        any_hit = hits.any(axis=1)
        ranges = np.where(any_hit, steps[np.argmax(hits, axis=1)], np.inf)

        if self.scenario.obstacle is not None:
            obstacle = self.scenario.obstacle.ray_range(
                np.array([x, y]), world_angles, time)
            ranges = np.minimum(ranges, obstacle)
        return np.minimum(ranges, range_max)
