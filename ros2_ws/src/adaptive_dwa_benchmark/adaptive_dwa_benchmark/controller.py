"""Python re-implementation of the adaptive DWA plugin (same equations).

Keeping this file numerically identical to ``adaptation_core.hpp`` lets the
benchmark pre-screen the parameter sets that are later validated in Gazebo.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .scenario import Grid, Scenario


@dataclass
class DwaConfig:
    # --- adaptation law -----------------------------------------------------
    horizon_nominal: float = 1.5
    horizon_min: float = 1.0
    horizon_max: float = 4.5
    k_free: float = 2.0
    k_risk: float = 1.6
    weight_base: float = 0.35
    k_weight: float = 1.4
    risk_distance_gain: float = 0.15
    risk_closing_gain: float = 0.80
    risk_reference: float = 0.90
    risk_distance_eps: float = 0.05
    risk_safe_distance: float = 1.20
    closing_filter_alpha: float = 0.5
    closing_saturation: float = 3.0
    ego_motion_compensation: bool = True
    # Nearest-neighbour tracking (mirrors AdaptationConfig in C++): the range
    # differencing is reset when the tracked bearing jumps, and the tracked
    # distance is the low percentile of the frontal beams instead of the single
    # closest one.
    risk_bearing_gate: float = 0.35
    threat_percentile: float = 0.10
    free_space_threshold: float = 1.5
    scan_range_max: float = 3.5
    fov_deg: float = 180.0
    enable_horizon_adaptation: bool = True
    enable_weight_adaptation: bool = True
    # Safety envelope: above ``risk_gate_threshold`` the allowed speed is
    # throttled down to zero at R = 1 (dynamic obstacle about to hit us).
    risk_gate_enabled: bool = True
    risk_gate_threshold: float = 0.60
    # --- kinematics ---------------------------------------------------------
    max_vel_x: float = 0.45
    min_vel_x: float = 0.0
    max_vel_theta: float = 1.6
    acc_lim_x: float = 1.2
    acc_lim_theta: float = 3.0
    control_period: float = 0.1
    sim_time_step: float = 0.1
    vx_samples: int = 15
    vth_samples: int = 31
    command_accel_limit: bool = True
    # --- critics ------------------------------------------------------------
    heading_weight: float = 1.0
    progress_weight: float = 1.0
    velocity_weight: float = 0.35
    clearance_cap: float = 2.0
    clearance_horizon: float = 1.5
    lookahead_dist: float = 1.2
    collision_margin: float = 0.02
    safety_stop_constraint: bool = True


@dataclass
class Adaptation:
    horizon: float = 0.0
    obstacle_weight: float = 0.0
    min_horizon: float = 0.0
    free_ratio: float = 0.0
    risk: float = 0.0
    dynamic_risk: float = 0.0


@dataclass
class StepInfo:
    adaptation: Adaptation
    feasible: int
    candidates: int
    min_clearance: float
    command: tuple[float, float]
    latency_ms: float = 0.0


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class RiskEstimator:
    """Range-closing-rate risk, identical to ``RiskEstimator`` in C++."""

    def __init__(self, config: DwaConfig):
        self.config = config
        self.has_previous = False
        self.previous_range = 0.0
        self.previous_bearing = 0.0
        self.closing_filtered = 0.0
        self.normalized = 0.0
        self.range_rate = 0.0

    @property
    def normalized_closing(self) -> float:
        """Dynamic (closing-rate) part of the risk; used by the speed gate."""
        return _clamp(
            self.config.risk_closing_gain * self.closing_filtered /
            max(self.config.risk_reference, 1e-3), 0.0, 1.0)

    def update(self, valid: bool, min_range: float, bearing: float,
               linear_speed: float, dt: float,
               threat_range: float | None = None,
               threat_bearing: float | None = None) -> float:
        # Prefer the low-percentile threat range; fall back to the single
        # closest beam when it is not supplied (unit tests, older callers).
        if threat_range is not None and math.isfinite(threat_range):
            tracked_range = threat_range
            tracked_bearing = 0.0 if threat_bearing is None else threat_bearing
        else:
            tracked_range, tracked_bearing = min_range, bearing

        if not valid or not math.isfinite(tracked_range):
            self.normalized *= 0.85
            return self.normalized
        distance = max(tracked_range, 1e-3)
        rate = 0.0
        if self.has_previous and dt > 1e-3:
            if abs(tracked_bearing - self.previous_bearing) <= self.config.risk_bearing_gate:
                rate = (distance - self.previous_range) / dt
        self.has_previous = True
        self.previous_range = distance
        self.previous_bearing = tracked_bearing
        self.range_rate = rate

        closing = -rate
        if self.config.ego_motion_compensation:
            closing -= linear_speed * math.cos(tracked_bearing)
        closing = _clamp(closing, 0.0, self.config.closing_saturation)
        self.closing_filtered = (
            self.config.closing_filter_alpha * closing +
            (1.0 - self.config.closing_filter_alpha) * self.closing_filtered)

        eps = self.config.risk_distance_eps
        proximity = max(0.0, 1.0 / (distance + eps) -
                        1.0 / (self.config.risk_safe_distance + eps))
        raw = (self.config.risk_distance_gain * proximity +
               self.config.risk_closing_gain * self.closing_filtered)
        self.normalized = _clamp(raw / max(self.config.risk_reference, 1e-3), 0.0, 1.0)
        return self.normalized


class AdaptiveDwa:
    """Local planner: dynamic window + adaptive horizon/weight."""

    def __init__(self, config: DwaConfig, grid: Grid, scenario: Scenario,
                 path: list[tuple[float, float]]):
        self.config = config
        self.grid = grid
        self.scenario = scenario
        self.path = path
        self.risk = RiskEstimator(config)
        self.adaptation = Adaptation()
        self.last_command = (0.0, 0.0)
        self.has_last_command = False
        self.effective_lookahead = config.lookahead_dist
        self._angles = np.deg2rad(np.arange(-config.fov_deg / 2.0, config.fov_deg / 2.0 + 1e-9, 1.0))

    # ------------------------------------------------------------------ helpers
    def _scan_summary(self, x: float, y: float, yaw: float, time: float):
        ranges = self.grid.raycast(x, y, yaw, self._angles, self.config.scan_range_max, time)
        has_return = np.isfinite(ranges)
        clipped = np.where(has_return, ranges, self.config.scan_range_max)
        free = (~has_return) | (clipped >= self.config.free_space_threshold)
        free_ratio = float(free.mean()) if ranges.size else 0.0
        nearest = float(clipped.min()) if ranges.size else self.config.scan_range_max
        bearing = float(self._angles[int(np.argmin(clipped))]) if ranges.size else 0.0
        # Robust threat distance: same quantile as the C++ summarizeScan(), so a
        # single stray beam or a nearest-beam switch cannot drive the risk.
        if ranges.size:
            order = np.argsort(clipped, kind="stable")
            q_index = int(self.config.threat_percentile * (clipped.size - 1))
            threat = float(clipped[order[q_index]])
            threat_bearing = float(self._angles[order[q_index]])
        else:
            threat, threat_bearing = float("inf"), 0.0
        return free_ratio, nearest, bearing, threat, threat_bearing

    def _local_goal(self, x: float, y: float):
        # look-ahead grows with the horizon (see the C++ implementation)
        lookahead = max(self.config.lookahead_dist,
                        self.config.max_vel_x * self.adaptation.horizon)
        self.effective_lookahead = lookahead
        # Index of the closest path point first, otherwise points *behind* the
        # robot satisfy the lookahead test and the goal jumps backwards.
        distances = [math.hypot(point[0] - x, point[1] - y) for point in self.path]
        closest = int(np.argmin(distances))
        target = self.path[-1]
        for index in range(closest, len(self.path)):
            if distances[index] >= lookahead:
                target = self.path[index]
                break
        return target

    def _adapt(self, free_ratio: float, risk: float, dynamic_risk: float) -> Adaptation:
        cfg = self.config
        out = Adaptation(free_ratio=free_ratio, risk=risk, dynamic_risk=dynamic_risk)
        out.min_horizon = max(
            cfg.horizon_min,
            cfg.max_vel_x / max(cfg.acc_lim_x, 1e-3) + cfg.control_period)
        horizon = cfg.horizon_nominal + cfg.k_free * free_ratio - cfg.k_risk * risk
        out.horizon = _clamp(horizon, out.min_horizon, max(cfg.horizon_max, out.min_horizon))
        out.obstacle_weight = cfg.weight_base + cfg.k_weight * risk
        if not cfg.enable_horizon_adaptation:
            out.horizon = cfg.horizon_nominal
        if not cfg.enable_weight_adaptation:
            out.obstacle_weight = cfg.weight_base
        return out

    # -------------------------------------------------------------------- step
    def step(self, x: float, y: float, yaw: float, v: float, w: float,
             time: float) -> StepInfo:
        cfg = self.config
        free_ratio, nearest, bearing, threat, threat_bearing = self._scan_summary(
            x, y, yaw, time)
        risk = self.risk.update(True, nearest, bearing, v, cfg.control_period,
                                threat_range=threat, threat_bearing=threat_bearing)
        self.adaptation = self._adapt(free_ratio, risk, self.risk.normalized_closing)

        target = self._local_goal(x, y)
        bearing_goal = _wrap(math.atan2(target[1] - y, target[0] - x) - yaw)

        speed_upper = cfg.max_vel_x
        if cfg.risk_gate_enabled and self.adaptation.dynamic_risk > cfg.risk_gate_threshold:
            scale = ((1.0 - self.adaptation.dynamic_risk) /
                     max(1.0 - cfg.risk_gate_threshold, 1e-3))
            speed_upper = cfg.max_vel_x * _clamp(scale, 0.0, 1.0)

        v_lo = max(min(cfg.min_vel_x, speed_upper), v - cfg.acc_lim_x * cfg.control_period)
        v_hi = min(speed_upper, v + cfg.acc_lim_x * cfg.control_period)
        if v_hi < v_lo:
            v_lo = v_hi
        w_lo = max(-cfg.max_vel_theta, w - cfg.acc_lim_theta * cfg.control_period)
        w_hi = min(cfg.max_vel_theta, w + cfg.acc_lim_theta * cfg.control_period)
        vs = np.linspace(v_lo, v_hi, cfg.vx_samples)
        ws = np.linspace(w_lo, w_hi, cfg.vth_samples)

        steps = max(1, int(round(self.adaptation.horizon / cfg.sim_time_step)))
        times = (np.arange(1, steps + 1)) * cfg.sim_time_step

        heading_scores, velocity_scores, clearance_scores, progress_scores = [], [], [], []
        progress_scale = max(2.0 * getattr(self, 'effective_lookahead', cfg.lookahead_dist), 1e-3)
        feasible_points: list[np.ndarray] = []
        min_clearances: list[float] = []

        for vv in vs:
            for ww in ws:
                if abs(ww) < 1e-6:
                    px = x + vv * times * math.cos(yaw)
                    py = y + vv * times * math.sin(yaw)
                else:
                    px = x + vv / ww * (np.sin(yaw + ww * times) - math.sin(yaw))
                    py = y - vv / ww * (np.cos(yaw + ww * times) - math.cos(yaw))
                clearances = self._clearances(px, py)
                min_clearance = float(clearances.min())
                # score only the near part of the rollout (arc-length based) so
                # that a longer horizon does not bias the clearance critic
                segment = np.hypot(np.diff(px, prepend=x), np.diff(py, prepend=y))
                arc = np.cumsum(segment)
                near = clearances[arc <= cfg.clearance_horizon]
                score_clearance = float(near.min()) if near.size else min_clearance
                if min_clearance <= cfg.collision_margin:
                    continue
                if cfg.safety_stop_constraint:
                    stopping = vv * vv / (2.0 * max(cfg.acc_lim_x, 1e-3)) + abs(vv) * cfg.control_period
                    if min_clearance < stopping:
                        continue
                final_yaw = yaw + ww * (steps * cfg.sim_time_step)
                end_distance = math.hypot(target[0] - px[-1], target[1] - py[-1])
                progress_scores.append(
                    1.0 - min(end_distance, progress_scale) / progress_scale)
                heading_scores.append(0.5 * (1.0 + math.cos(_wrap(final_yaw - bearing_goal))))
                velocity_scores.append(abs(vv) / max(cfg.max_vel_x, 1e-3))
                clearance_scores.append(min(score_clearance, cfg.clearance_cap) /
                                        max(cfg.clearance_cap, 1e-3))
                feasible_points.append(np.stack([px, py], axis=1))
                min_clearances.append(min_clearance)

        n_candidates = len(vs) * len(ws)
        if not heading_scores:
            self.last_command = (0.0, 0.0)
            self.has_last_command = True
            return StepInfo(self.adaptation, 0, n_candidates, 0.0, (0.0, 0.0))

        def _norm(values, min_span):
            arr = np.asarray(values, dtype=float)
            span = arr.max() - arr.min()
            if span < max(min_span, 1e-9):
                return np.full(arr.shape, 0.5)
            return (arr - arr.min()) / span

        h = _norm(heading_scores, 0.05)
        pp = _norm(progress_scores, 0.10 / progress_scale)
        vv_arr = _norm(velocity_scores, 0.05)
        d = _norm(clearance_scores, 0.15 / max(cfg.clearance_cap, 1e-3))

        scores = (cfg.progress_weight * pp + cfg.heading_weight * h +
                  cfg.velocity_weight * vv_arr + self.adaptation.obstacle_weight * d)
        best = int(np.argmax(scores))

        cmd_v = float(vs[best // len(ws)])
        cmd_w = float(ws[best % len(ws)])
        if cfg.command_accel_limit and self.has_last_command:
            cmd_v = self.last_command[0] + _clamp(
                cmd_v - self.last_command[0], -cfg.acc_lim_x * cfg.control_period,
                cfg.acc_lim_x * cfg.control_period)
            cmd_w = self.last_command[1] + _clamp(
                cmd_w - self.last_command[1], -cfg.acc_lim_theta * cfg.control_period,
                cfg.acc_lim_theta * cfg.control_period)
        self.last_command = (cmd_v, cmd_w)
        self.has_last_command = True

        return StepInfo(self.adaptation, len(heading_scores), n_candidates,
                        min_clearances[best], (cmd_v, cmd_w))

    def _clearances(self, px: np.ndarray, py: np.ndarray) -> np.ndarray:
        ix = ((px - self.grid.min_x) / self.grid.resolution).astype(np.int32)
        iy = ((py - self.grid.min_y) / self.grid.resolution).astype(np.int32)
        ix = np.clip(ix, 0, self.grid.nx - 1)
        iy = np.clip(iy, 0, self.grid.ny - 1)
        return self.grid.distance[iy, ix]
