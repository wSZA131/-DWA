#!/usr/bin/env python3
"""Generate Nav2 parameter files for the *external* baselines.

The ablation variants (tools/make_variant_params.py) all run the proposed
plugin with one of the two laws frozen. The external baselines are the stock
controllers shipped with Nav2, i.e. a different implementation entirely:

  dwb   dwb_core::DWBLocalPlanner                                  (classic DWA)
  mppi  nav2_mppi_controller::MPPIController                       (sampling MPC)
  rpp   nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController

Every baseline is loaded through adaptive_dwa_controller/ProfiledController so
that its per-cycle compute time is measured with the same instrumentation as
the proposed controller. Kinematic limits, costmaps, goal checker, planner and
control frequency are inherited unchanged from nav2_params.yaml, so the only
difference between the four methods is the local controller itself.

Usage
-----
  tools/make_external_params.py dwb  /tmp/external/dwb.yaml
  tools/make_external_params.py mppi /tmp/external/mppi.yaml
  tools/make_external_params.py rpp  /tmp/external/rpp.yaml
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

HEADER = """\
      # --- external baseline: stock Nav2 controller behind the timing proxy ---
      plugin: "adaptive_dwa_controller/ProfiledController"
      inner_plugin: "{inner}"
      metrics_topic: "adaptation_metrics"
      publish_metrics: true
"""

# dwb_core::DWBLocalPlanner with the seven critics of the classical DWA
# implementation. sim_time is left at the Nav2 default (1.7 s): a fixed,
# offline-tuned prediction horizon is exactly the limitation the paper targets.
# Sampling is 15 x 1 x 31, identical to the proposed controller's (v, w) grid.
DWB = """
      debug_trajectory_details: false
      prune_plan: true
      prune_distance: 1.0
      forward_prune_distance: 2.0
      shorten_to_goal: 5.0
      short_circuit_trajectory_evaluation: true
      stateful: true
      trans_stopped_velocity: 0.05
      xy_goal_tolerance: 0.20

      # --- kinematics (same as the proposed controller / URDF) ---
      min_vel_x: 0.0
      min_vel_y: 0.0
      max_vel_x: 0.45
      max_vel_y: 0.0
      max_vel_theta: 1.6
      min_speed_xy: 0.0
      max_speed_xy: 0.45
      min_speed_theta: 0.0
      acc_lim_x: 1.2
      acc_lim_y: 0.0
      acc_lim_theta: 3.0
      decel_lim_x: -1.2
      decel_lim_y: 0.0
      decel_lim_theta: -3.0

      # --- trajectory generator ---
      vx_samples: 15
      vy_samples: 1
      vtheta_samples: 31
      sim_time: 1.7
      linear_granularity: 0.05
      angular_granularity: 0.025
      transform_tolerance: 0.2

      # --- critics (DWB/DWA defaults, scales as in the Nav2 reference setup) ---
      critics: ["RotateToGoal", "Oscillation", "BaseObstacle", "GoalAlign",
                "PathAlign", "PathDist", "GoalDist"]
      BaseObstacle.scale: 0.02
      PathAlign.scale: 32.0
      PathAlign.forward_point_distance: 0.1
      GoalAlign.scale: 24.0
      GoalAlign.forward_point_distance: 0.1
      PathDist.scale: 32.0
      GoalDist.scale: 24.0
      RotateToGoal.scale: 32.0
      RotateToGoal.slowing_factor: 5.0
      RotateToGoal.lookahead_time: -1.0
"""

# nav2_mppi_controller::MPPIController with the reference critic set,
# 2000 rollouts, 56 steps of 50 ms (2.8 s horizon) and 1 iteration.
MPPI = """
      # MPPI requires model_dt >= controller period; at 15 Hz the reference
      # 56 x 0.05 s rollout (2.8 s) is re-timed to 40 x 0.07 s so that the
      # 2.8 s prediction horizon of the Nav2 reference setup is preserved while
      # keeping the default 2000 samples.
      time_steps: 40
      model_dt: 0.07
      batch_size: 2000
      iteration_count: 1
      temperature: 0.3
      gamma: 0.015
      motion_model: "DiffDrive"
      visualize: false
      regenerate_noises: true
      prune_distance: 1.7
      transform_tolerance: 0.1

      # --- kinematics (same as the proposed controller / URDF) ---
      vx_max: 0.45
      vx_min: 0.0
      vy_max: 0.0
      wz_max: 1.6
      ax_max: 1.2
      ax_min: -1.2
      ay_max: 0.0
      ay_min: 0.0
      az_max: 3.0
      vx_std: 0.2
      vy_std: 0.0
      wz_std: 0.4

      TrajectoryVisualizer:
        trajectory_step: 5
        time_step: 3
      AckermannConstraints:
        min_turning_r: 0.2

      critics: ["ConstraintCritic", "CostCritic", "GoalCritic",
                "GoalAngleCritic", "PathAlignCritic", "PathFollowCritic",
                "PathAngleCritic", "PreferForwardCritic"]
      ConstraintCritic:
        enabled: true
        cost_power: 1
        cost_weight: 4.0
      GoalCritic:
        enabled: true
        cost_power: 1
        cost_weight: 5.0
        threshold_to_consider: 1.4
      GoalAngleCritic:
        enabled: true
        cost_power: 1
        cost_weight: 3.0
        threshold_to_consider: 0.5
      PreferForwardCritic:
        enabled: true
        cost_power: 1
        cost_weight: 5.0
        threshold_to_consider: 0.5
      CostCritic:
        enabled: true
        cost_power: 1
        cost_weight: 3.81
        near_collision_cost: 253
        critical_cost: 300.0
        # the costmaps describe the robot by robot_radius: 0.22 m, so the
        # footprint based check is not available (MPPI aborts otherwise)
        consider_footprint: false
        collision_cost: 1000000.0
        near_goal_distance: 1.0
        trajectory_point_step: 2
      PathAlignCritic:
        enabled: true
        cost_power: 1
        cost_weight: 14.0
        max_path_occupancy_ratio: 0.05
        trajectory_point_step: 4
        threshold_to_consider: 0.5
        offset_from_furthest: 20
        use_path_orientations: false
      PathFollowCritic:
        enabled: true
        cost_power: 1
        cost_weight: 5.0
        offset_from_furthest: 5
        threshold_to_consider: 1.4
      PathAngleCritic:
        enabled: true
        cost_power: 1
        cost_weight: 2.0
        offset_from_furthest: 4
        threshold_to_consider: 0.5
        max_angle_to_furthest: 1.0
        mode: 0
"""

# nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController: pure
# path tracking with curvature/cost regulated slowdown and a time-to-collision
# stop. No lateral detour is possible by construction.
RPP = """
      desired_linear_vel: 0.45
      lookahead_dist: 0.60
      min_lookahead_dist: 0.30
      max_lookahead_dist: 0.90
      lookahead_time: 1.5
      use_velocity_scaled_lookahead_dist: false
      rotate_to_heading_angular_vel: 1.6
      rotate_to_heading_min_angle: 0.785
      max_angular_accel: 3.0
      transform_tolerance: 0.1
      max_robot_pose_search_dist: 5.0
      allow_reversing: false

      # --- collision handling: stop / slow down, never steer around ---
      use_collision_detection: true
      max_allowed_time_to_collision_up_to_carrot: 1.0
      use_regulated_linear_velocity_scaling: true
      regulated_linear_scaling_min_radius: 0.90
      regulated_linear_scaling_min_speed: 0.25
      use_cost_regulated_linear_velocity_scaling: true
      inflation_cost_scaling_factor: 3.0
      cost_scaling_dist: 0.60
      cost_scaling_gain: 1.0
      min_approach_linear_velocity: 0.05
      approach_velocity_scaling_dist: 0.60
      use_cancel_algorithm: false
"""

BLOCKS = {
    "dwb": ("dwb_core::DWBLocalPlanner", DWB),
    "mppi": ("nav2_mppi_controller::MPPIController", MPPI),
    "rpp": ("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController", RPP),
}

# RA-DWA (risk-adaptive weight DWA): the weight is scaled proportionally by the
# perceived risk while the prediction horizon stays at its offline value. It is
# the closest non-learning relative of the proposed method, so it runs on the
# same plugin, the same sampling grid and the same critic terms -- only the two
# adaptation laws differ.
RA_DWA = {
    "enable_horizon_adaptation": "false",
    "enable_weight_adaptation": "true",
    "weight_law": "scaled",
    "closing_aware_stop": "false",
}


def main(argv: list[str]) -> int:
    if len(argv) == 3 and argv[1] == "ra_dwa":
        out_path = Path(argv[2]).expanduser()
        root = Path(__file__).resolve().parent.parent
        text = (root / "src" / "adaptive_dwa_bringup" / "config" / "nav2_params.yaml").read_text(
            encoding="utf-8")
        for key, value in RA_DWA.items():
            pattern = re.compile(rf"^(\s*){key}:\s*\S+\s*$", re.MULTILINE)
            if not pattern.search(text):
                print(f"warning: '{key}' not found", file=sys.stderr)
            text = pattern.sub(rf"\g<1>{key}: {value}", text)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text("# generated by tools/make_external_params.py (baseline: ra_dwa)\n" + text,
                            encoding="utf-8")
        print(f"wrote {out_path} (baseline=ra_dwa)")
        return 0
    if len(argv) != 3 or argv[1] not in BLOCKS:
        print(__doc__)
        print("baselines:", ", ".join(BLOCKS))
        return 1

    name, out_path = argv[1], Path(argv[2]).expanduser()
    root = Path(__file__).resolve().parent.parent
    source = root / "src" / "adaptive_dwa_bringup" / "config" / "nav2_params.yaml"
    text = source.read_text(encoding="utf-8")

    inner, block = BLOCKS[name]
    replacement = HEADER.format(inner=inner) + block
    pattern = re.compile(r"^ {4}FollowPath:\n(?:.*\n)*?(?=^[a-z_]+:)", re.MULTILINE)
    text, count = pattern.subn("    FollowPath:\n" + replacement, text)
    if count != 1:
        print(f"error: FollowPath block not found exactly once ({count})", file=sys.stderr)
        return 2

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(
        f"# generated by tools/make_external_params.py (baseline: {name})\n" + text,
        encoding="utf-8")
    print(f"wrote {out_path} (baseline={name}, inner={inner})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
