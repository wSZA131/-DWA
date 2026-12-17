"""Closed-loop episode runner for the offline benchmark."""

from __future__ import annotations

import math
import time as wall_time
from dataclasses import dataclass, field

import numpy as np

from .controller import AdaptiveDwa, DwaConfig
from .planner import astar
from .scenario import Grid, Scenario

ROBOT_RADIUS = 0.22


@dataclass
class Episode:
    scenario: str
    variant: str
    success: bool = False
    collision: bool = False
    timeout: bool = False
    duration: float = 0.0
    path_length: float = 0.0
    min_clearance: float = float("inf")
    mean_speed: float = 0.0
    mean_abs_accel: float = 0.0
    mean_abs_jerk: float = 0.0
    mean_horizon: float = 0.0
    min_horizon: float = float("inf")
    max_horizon: float = 0.0
    mean_weight: float = 0.0
    max_weight: float = 0.0
    goal_error: float = 0.0
    steps: int = 0
    compute_ms: float = 0.0
    trajectory: list[tuple[float, float]] = field(default_factory=list)
    horizon_series: list[float] = field(default_factory=list)
    weight_series: list[float] = field(default_factory=list)


def run_episode(
    scenario: Scenario,
    config: DwaConfig,
    variant: str,
    lidar_noise: float = 0.0,
    seed: int = 0,
    time_offset: float = 0.0,
) -> Episode:
    rng = np.random.default_rng(seed)
    grid = Grid(scenario)
    path = astar(grid, scenario.start[:2], scenario.goal)
    controller = AdaptiveDwa(config, grid, scenario, path)

    x, y, yaw = scenario.start
    v = w = 0.0
    t = 0.0
    dt = config.control_period

    result = Episode(scenario=scenario.name, variant=variant, trajectory=[(x, y)])
    horizons: list[float] = []
    weights: list[float] = []
    speeds: list[float] = []
    accels: list[float] = []
    jerks: list[float] = []
    previous_accel = 0.0
    compute_total = 0.0
    cycles = 0

    while t < scenario.timeout:
        started = wall_time.perf_counter()
        # ``time_offset`` shifts the dynamic obstacle phase so that repeated
        # runs sample different encounter geometries.
        info = controller.step(x, y, yaw, v, w, t + time_offset)
        compute_total += (wall_time.perf_counter() - started) * 1000.0
        cycles += 1

        v_cmd, w_cmd = info.command
        if lidar_noise > 0.0:
            v_cmd += float(rng.normal(0.0, 0.01 * lidar_noise))
        previous_x, previous_y = x, y
        if abs(w_cmd) < 1e-6:
            x += v_cmd * dt * math.cos(yaw)
            y += v_cmd * dt * math.sin(yaw)
        else:
            x += v_cmd / w_cmd * (math.sin(yaw + w_cmd * dt) - math.sin(yaw))
            y -= v_cmd / w_cmd * (math.cos(yaw + w_cmd * dt) - math.cos(yaw))
        yaw = (yaw + w_cmd * dt + math.pi) % (2.0 * math.pi) - math.pi
        t += dt

        clearance = grid.clearance(x, y)
        if scenario.obstacle is not None:
            ox_now, oy_now = scenario.obstacle.position(t + time_offset)
            clearance = min(
                clearance,
                max(math.hypot(ox_now - x, oy_now - y) - scenario.obstacle.radius, 0.0))
        result.min_clearance = min(result.min_clearance, clearance)
        result.path_length += math.hypot(x - previous_x, y - previous_y)
        result.trajectory.append((x, y))
        result.horizon_series.append(info.adaptation.horizon)
        result.weight_series.append(info.adaptation.obstacle_weight)
        speeds.append(abs(v_cmd))
        accel = (v_cmd - v) / dt
        accels.append(abs(accel))
        jerks.append(abs((accel - previous_accel) / dt))
        previous_accel = accel
        v, w = v_cmd, w_cmd

        horizons.append(info.adaptation.horizon)
        weights.append(info.adaptation.obstacle_weight)
        result.max_horizon = max(result.max_horizon, info.adaptation.horizon)
        result.min_horizon = min(result.min_horizon, info.adaptation.horizon)
        result.max_weight = max(result.max_weight, info.adaptation.obstacle_weight)

        if not grid.is_free(x, y):
            result.collision = True
            break

        if scenario.obstacle is not None:
            ox, oy = scenario.obstacle.position(t + time_offset)
            if math.hypot(ox - x, oy - y) < scenario.obstacle.radius + ROBOT_RADIUS:
                result.collision = True
                break

        result.goal_error = math.hypot(scenario.goal[0] - x, scenario.goal[1] - y)
        if result.goal_error <= scenario.goal_tolerance:
            result.success = True
            break

    result.timeout = not result.success and not result.collision
    result.duration = t
    result.steps = cycles
    result.compute_ms = compute_total / max(cycles, 1)
    result.mean_speed = float(np.mean(speeds)) if speeds else 0.0
    result.mean_abs_accel = float(np.mean(accels)) if accels else 0.0
    result.mean_abs_jerk = float(np.mean(jerks)) if jerks else 0.0
    result.mean_horizon = float(np.mean(horizons)) if horizons else 0.0
    result.mean_weight = float(np.mean(weights)) if weights else 0.0
    if result.min_horizon == float("inf"):
        result.min_horizon = 0.0
    return result
