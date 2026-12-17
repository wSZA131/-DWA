#!/usr/bin/env python3
"""Drive one Nav2 navigation episode and record the metrics used in the paper.

The node sends a NavigateToPose goal, samples odometry / lidar / velocity
commands / controller telemetry at 20 Hz and writes

  * ``<label>_<scenario>.csv``   - time series (trajectory, T_t, w_obs, latency...)
  * ``<label>_<scenario>.json``  - episode summary
  * ``summary.csv``              - one row per episode (appended)

Example
-------
  ros2 run adaptive_dwa_eval nav_experiment --ros-args \
      -p scenario:=intersection -p label:=adaptive -p output_dir:=results/gazebo
"""

from __future__ import annotations

import csv
import json
import math
import os
from dataclasses import dataclass
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray
from tf2_msgs.msg import TFMessage

ROBOT_RADIUS = 0.22
SAMPLE_PERIOD = 0.05


def _yaw(quaternion) -> float:
    return 2.0 * math.atan2(quaternion.z, quaternion.w)


@dataclass
class Sample:
    t: float
    x: float
    y: float
    yaw: float
    v: float
    w: float
    min_scan: float
    horizon: float
    weight: float
    free_ratio: float
    risk: float
    latency_ms: float
    cpu_ms: float = float("nan")
    proc_cpu_ms: float = float("nan")
    gt_x: float = float("nan")
    gt_y: float = float("nan")
    map_x: float = float("nan")
    map_y: float = float("nan")


class Recorder(Node):

    def __init__(self) -> None:
        super().__init__("nav_experiment")
        self.declare_parameter("scenario_file", "open_hall")
        self.declare_parameter("label", "adaptive")
        self.declare_parameter("output_dir", "results/gazebo")
        self.declare_parameter("metrics_topic", "/adaptation_metrics")
        self.declare_parameter("ground_truth_topic", "")
        # Delay before the goal is sent. Used to sample different dynamic
        # obstacle phases in scenario C (the obstacle keeps patrolling).
        self.declare_parameter("start_delay", 0.0)

        self.scenario = self._load_scenario(self.get_parameter("scenario_file").value)
        self.label = self.get_parameter("label").value
        self.output_dir = Path(self.get_parameter("output_dir").value).expanduser()

        self.samples: list[Sample] = []
        self.goal = tuple(self.scenario["goal"])
        self.timeout = float(self.scenario.get("timeout", 150.0))

        self.odom = None
        self.scan_min = float("inf")
        self.telemetry: list[float] = []
        self.ground_truth = (float("nan"), float("nan"))
        self.map_pose = (float("nan"), float("nan"))
        self.goal_handle = None
        self.zero_stamp = None
        self.armed = False
        self.finished = False
        self.previous_sample = None

        sensor_qos = QoSProfile(
            depth=5, history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT)
        group = ReentrantCallbackGroup()
        self.create_subscription(Odometry, "/odom", self._on_odom, 20, callback_group=group)
        self.create_subscription(LaserScan, "/scan", self._on_scan, sensor_qos,
                                 callback_group=group)
        self.create_subscription(
            Float64MultiArray, self.get_parameter("metrics_topic").value,
            self._on_telemetry, 10, callback_group=group)
        # AMCL pose in the map frame: the goal is expressed in map, while /odom
        # lives in the odometry frame (rotated by the spawn yaw).
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, 10, callback_group=group)
        ground_truth_topic = self.get_parameter("ground_truth_topic").value
        if ground_truth_topic:
            self.create_subscription(TFMessage, ground_truth_topic,
                                     self._on_ground_truth, 10, callback_group=group)
        self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose",
                                   callback_group=group)
        self.create_timer(SAMPLE_PERIOD, self._sample, callback_group=group)
        self.get_logger().info(
            f"[{self.label}] scenario={self.scenario.get('name')} goal={self.goal} "
            f"timeout={self.timeout:.0f}s")

    # ------------------------------------------------------------------ helpers
    def _load_scenario(self, path: str) -> dict:
        if path and os.path.isfile(path):
            return json.loads(Path(path).read_text(encoding="utf-8"))
        share = Path(get_package_share_directory("adaptive_dwa_bringup"))
        candidate = share / "config" / "scenarios" / f"{path or 'open_hall'}.json"
        if candidate.is_file():
            return json.loads(candidate.read_text(encoding="utf-8"))
        raise RuntimeError(f"scenario '{path}' not found")

    # --------------------------------------------------------------- callbacks
    def _on_odom(self, msg: Odometry) -> None:
        self.odom = msg

    def _on_scan(self, msg: LaserScan) -> None:
        finite = [r for r in msg.ranges if math.isfinite(r) and r > 0.05]
        self.scan_min = min(finite) if finite else float("inf")

    def _on_telemetry(self, msg: Float64MultiArray) -> None:
        self.telemetry = list(msg.data)

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        self.map_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _on_ground_truth(self, msg: TFMessage) -> None:
        for transform in msg.transforms:
            if "adaptive_dwa_bot" in transform.child_frame_id:
                self.ground_truth = (transform.transform.translation.x,
                                     transform.transform.translation.y)

    def _sample(self) -> None:
        if self.finished or not self.armed or self.odom is None:
            return
        stamp = self.get_clock().now().nanoseconds * 1e-9
        if self.zero_stamp is None:
            self.zero_stamp = stamp
        position = self.odom.pose.pose.position
        if len(self.telemetry) >= 13:
            free_ratio = self.telemetry[0]
            risk = self.telemetry[3]
            horizon = self.telemetry[4]
            weight = self.telemetry[5]
            latency = self.telemetry[11]
        else:
            free_ratio = risk = horizon = weight = latency = float("nan")
        # Slot 13/14 carry the thread and process CPU time of the same cycle
        # (published by both the proposed controller and the baseline proxy).
        cpu_ms = self.telemetry[13] if len(self.telemetry) >= 14 else float("nan")
        proc_cpu_ms = self.telemetry[14] if len(self.telemetry) >= 15 else float("nan")

        self.samples.append(Sample(
            t=stamp - self.zero_stamp,
            x=position.x, y=position.y, yaw=_yaw(self.odom.pose.pose.orientation),
            v=self.odom.twist.twist.linear.x, w=self.odom.twist.twist.angular.z,
            min_scan=self.scan_min, horizon=horizon, weight=weight,
            free_ratio=free_ratio, risk=risk, latency_ms=latency, cpu_ms=cpu_ms,
            proc_cpu_ms=proc_cpu_ms,
            gt_x=self.ground_truth[0], gt_y=self.ground_truth[1],
            map_x=self.map_pose[0], map_y=self.map_pose[1]))

        if (stamp - self.zero_stamp) > self.timeout:
            self.get_logger().warn("episode timeout, cancelling the navigation goal")
            self._finish("timeout")
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()

    # ---------------------------------------------------------------- episode
    def start(self) -> None:
        self.get_logger().info("waiting for /navigate_to_pose ...")
        # The stack is brought up ~25 s before this node starts; on a loaded
        # machine the BT navigator can still be activating, which shows up as a
        # missing action server or a rejected goal. Both are retried instead of
        # being recorded as a navigation failure.
        for attempt in range(1, 4):
            if self.client.wait_for_server(timeout_sec=60.0):
                break
            self.get_logger().warn(
                f"navigation action server not available (attempt {attempt}/3)")
        else:
            self.get_logger().error("navigation action server not available")
            self._finish("no_server")
            return

        self.rejections = 0
        delay = float(self.get_parameter("start_delay").value)
        if delay > 0.0:
            self.get_logger().info(f"delaying the goal by {delay:.1f} s (obstacle phase)")
            self._delay_timer = self.create_timer(delay, self._send_goal)
        else:
            self._send_goal()

    def _send_goal(self) -> None:
        if getattr(self, "_delay_timer", None) is not None:
            self._delay_timer.cancel()
            self._delay_timer = None
        # Only start the timer/odometry baseline once the goal is accepted:
        # a rejected goal must not leave an armed but idle recorder behind.
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(self.goal[0])
        goal.pose.pose.position.y = float(self.goal[1])
        goal.pose.pose.orientation.w = 1.0
        self.get_logger().info(f"sending goal ({self.goal[0]:.2f}, {self.goal[1]:.2f})")
        self.client.send_goal_async(goal).add_done_callback(self._goal_response)

    def _goal_response(self, future) -> None:
        handle = future.result()
        if not handle.accepted:
            self.rejections += 1
            if self.rejections <= 5:
                self.get_logger().warn(
                    f"goal rejected, retrying in 8 s ({self.rejections}/5)")
                self._retry_timer = self.create_timer(8.0, self._retry_send_goal)
                return
            self.get_logger().error("goal rejected by the navigator")
            self._finish("rejected")
            return
        self.goal_handle = handle
        self.zero_stamp = None
        self.armed = True
        handle.get_result_async().add_done_callback(self._result)

    def _retry_send_goal(self) -> None:
        if getattr(self, "_retry_timer", None) is not None:
            self._retry_timer.cancel()
            self._retry_timer = None
        self._send_goal()

    def _result(self, future) -> None:
        status = int(future.result().status)
        self._finish({4: "succeeded", 5: "cancelled", 6: "aborted"}.get(
            status, f"status_{status}"))

    # --------------------------------------------------------------- reporting
    def _finish(self, status: str) -> None:
        if self.finished:
            return
        self.finished = True
        summary = self._summarise(status)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        stem = f"{summary['label']}_{summary['scenario']}"
        self._write_series(self.output_dir / f"{stem}.csv")
        (self.output_dir / f"{stem}.json").write_text(
            json.dumps(summary, indent=2), encoding="utf-8")
        self._append_summary(summary)
        self.get_logger().info(
            f"{status}: time={summary['duration']:.1f}s "
            f"length={summary['path_length']:.2f}m "
            f"min_clearance={summary['min_clearance']:.2f}m "
            f"latency={summary['latency_mean_ms']:.2f}ms")
        rclpy.shutdown()

    def _summarise(self, status: str) -> dict:
        xs = [s.x for s in self.samples]
        ys = [s.y for s in self.samples]
        length = sum(math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1])
                     for i in range(1, len(xs)))
        speeds = [abs(s.v) for s in self.samples]
        accelerations = []
        for index in range(1, len(self.samples)):
            dt = max(self.samples[index].t - self.samples[index - 1].t, 1e-3)
            accelerations.append(abs(self.samples[index].v - self.samples[index - 1].v) / dt)
        jerks = [abs(accelerations[i] - accelerations[i - 1]) / SAMPLE_PERIOD
                 for i in range(1, len(accelerations))]
        horizons = [s.horizon for s in self.samples if not math.isnan(s.horizon)]
        weights = [s.weight for s in self.samples if not math.isnan(s.weight)]
        latencies = sorted(s.latency_ms for s in self.samples if not math.isnan(s.latency_ms))
        cpu_times = sorted(s.cpu_ms for s in self.samples if not math.isnan(s.cpu_ms))
        proc_cpu_times = sorted(
            s.proc_cpu_ms for s in self.samples if not math.isnan(s.proc_cpu_ms))
        # ``min_scan`` is the raw lidar range, i.e. the distance from the sensor
        # to the nearest obstacle. The paper reports the *footprint* gap
        # C = d - r, so both quantities are stored: ``min_clearance`` keeps the
        # raw range (comparable with the 0.22 m collision threshold) and
        # ``min_gap`` is the non-negative margin used in the tables.
        ranges = [s.min_scan for s in self.samples if math.isfinite(s.min_scan)]
        clearance = min(ranges) if ranges else float("inf")
        mean_clearance = sum(ranges) / len(ranges) if ranges else float("nan")
        map_xs = [s.map_x for s in self.samples if not math.isnan(s.map_x)]
        map_ys = [s.map_y for s in self.samples if not math.isnan(s.map_y)]
        if map_xs:
            final_error = math.hypot(map_xs[-1] - self.goal[0], map_ys[-1] - self.goal[1])
        elif xs:
            final_error = math.hypot(xs[-1] - self.goal[0], ys[-1] - self.goal[1])
        else:
            final_error = float("nan")
        straight = math.hypot(self.goal[0] - self.scenario["start"][0],
                              self.goal[1] - self.scenario["start"][1])

        return {
            "scenario": self.scenario.get("name", "unknown"),
            "label": self.label,
            "status": status,
            "success": status == "succeeded",
            "duration": self.samples[-1].t if self.samples else 0.0,
            "path_length": length,
            "straight_line": straight,
            "path_efficiency": straight / length if length > 1e-6 else 0.0,
            "final_goal_error": final_error,
            "min_clearance": clearance,
            "mean_clearance": mean_clearance,
            "min_gap": clearance - ROBOT_RADIUS if math.isfinite(clearance) else float("inf"),
            "mean_gap": mean_clearance - ROBOT_RADIUS if math.isfinite(mean_clearance) else float("nan"),
            "collision": bool(clearance < ROBOT_RADIUS),
            "mean_speed": float(sum(speeds) / len(speeds)) if speeds else 0.0,
            "mean_abs_accel": float(sum(accelerations) / len(accelerations)) if accelerations else 0.0,
            "mean_abs_jerk": float(sum(jerks) / len(jerks)) if jerks else 0.0,
            "horizon_mean": float(sum(horizons) / len(horizons)) if horizons else 0.0,
            "horizon_min": float(min(horizons)) if horizons else 0.0,
            "horizon_max": float(max(horizons)) if horizons else 0.0,
            "weight_mean": float(sum(weights) / len(weights)) if weights else 0.0,
            "weight_max": float(max(weights)) if weights else 0.0,
            "latency_mean_ms": float(sum(latencies) / len(latencies)) if latencies else 0.0,
            "latency_p95_ms": float(latencies[int(0.95 * (len(latencies) - 1))]) if latencies else 0.0,
            "latency_max_ms": float(latencies[-1]) if latencies else 0.0,
            "cpu_mean_ms": float(sum(cpu_times) / len(cpu_times)) if cpu_times else 0.0,
            "cpu_p95_ms": float(cpu_times[int(0.95 * (len(cpu_times) - 1))])
            if cpu_times else 0.0,
            "proc_cpu_mean_ms": float(sum(proc_cpu_times) / len(proc_cpu_times))
            if proc_cpu_times else 0.0,
            "proc_cpu_p95_ms":
            float(proc_cpu_times[int(0.95 * (len(proc_cpu_times) - 1))])
            if proc_cpu_times else 0.0,
            "samples": len(self.samples),
        }

    def _write_series(self, path: Path) -> None:
        fields = ["t", "x", "y", "yaw", "v", "w", "min_scan", "horizon", "weight",
                  "free_ratio", "risk", "latency_ms", "cpu_ms", "proc_cpu_ms", "map_x", "map_y",
                  "gt_x", "gt_y"]
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            for sample in self.samples:
                writer.writerow({key: getattr(sample, key) for key in fields})

    def _append_summary(self, summary: dict) -> None:
        path = self.output_dir / "summary.csv"
        fields = list(summary.keys())
        if path.is_file():
            with path.open(encoding="utf-8") as handle:
                reader = csv.DictReader(handle)
                header = list(reader.fieldnames or [])
                previous = list(reader)
            if header != fields:
                # The metric set changed (e.g. min_gap was added). Appending
                # under the old header would silently shift every column, so
                # the file is migrated once to the new header instead.
                with path.open("w", newline="", encoding="utf-8") as handle:
                    writer = csv.DictWriter(handle, fieldnames=fields)
                    writer.writeheader()
                    for row in previous:
                        writer.writerow({key: row.get(key, "") for key in fields})
                self.get_logger().warn(
                    f"summary columns changed, migrated {len(previous)} existing rows")
        write_header = not path.is_file() or path.stat().st_size == 0
        with path.open("a", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            if write_header:
                writer.writeheader()
            writer.writerow(summary)


def main(args=None) -> None:
    rclpy.init(args=args)
    recorder = Recorder()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(recorder)
    recorder.start()
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
