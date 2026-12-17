#!/usr/bin/env python3
"""Generate the three evaluation scenarios used by both the Gazebo simulation
and the offline benchmark.

Single source of truth
----------------------
Every scenario is described once as axis-aligned wall rectangles plus a start /
goal pose. From that description we generate

  * ``scenarios/<name>.json``                     geometry for the offline benchmark
  * ``src/adaptive_dwa_bringup/worlds/<name>.sdf`` Gazebo Harmonic world
  * ``src/adaptive_dwa_bringup/maps/<name>.pgm``   occupancy grid for map_server
  * ``src/adaptive_dwa_bringup/maps/<name>.yaml``  map metadata

so that the simulated world and the benchmark world are identical.

Usage:  python3 tools/generate_assets.py
"""

from __future__ import annotations

import json
import math
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORLD_DIR = ROOT / "src" / "adaptive_dwa_bringup" / "worlds"
MAP_DIR = ROOT / "src" / "adaptive_dwa_bringup" / "maps"
SCENARIO_DIR = ROOT / "scenarios"
BRINGUP_SCENARIO_DIR = ROOT / "src" / "adaptive_dwa_bringup" / "config" / "scenarios"

RESOLUTION = 0.05
WALL_HEIGHT = 1.0
MAP_PADDING = 1.0

# (x, y, width, height) axis aligned rectangles, meters
SCENARIOS = {
    "open_hall": {
        # Scenario A: the straight corridor between start and goal is free for
        # at least 1.8 m on both sides, so the horizon (and not the obstacle
        # avoidance) is what limits the motion.
        "description": "12 x 10 m hall, six pillars kept >= 1.8 m off the start-goal line.",
        "bounds": (0.0, 0.0, 12.0, 10.0),
        "walls": [
            # outer walls
            (0.0, 0.0, 0.2, 10.0),
            (11.8, 0.0, 0.2, 10.0),
            (0.0, 0.0, 12.0, 0.2),
            (0.0, 9.8, 12.0, 0.2),
            # pillars (all >= 1.8 m away from the start -> goal diagonal)
            (2.8, 5.6, 0.6, 0.6),
            (2.8, 7.6, 0.6, 0.6),
            (5.2, 2.0, 0.6, 0.6),
            (6.5, 7.9, 0.6, 0.6),
            (8.2, 2.4, 0.6, 0.6),
            (9.6, 5.2, 0.6, 0.6),
        ],
        "start": (0.9, 0.9, 0.6),
        "goal": (10.8, 8.9),
        "obstacle": None,
        "timeout": 120.0,
    },
    "narrow_corridor": {
        "description": "1.2 m wide, 11.6 m long corridor with alternating bump-outs.",
        "bounds": (0.0, 0.0, 12.0, 10.0),
        "walls": [
            (0.0, 0.0, 0.2, 10.0),
            (11.8, 0.0, 0.2, 10.0),
            (0.0, 0.0, 12.0, 0.2),
            (0.0, 9.8, 12.0, 0.2),
            # corridor walls (interior width 1.2 m, y in [4.4, 5.6])
            (0.2, 3.9, 11.6, 0.5),
            (0.2, 5.6, 11.6, 0.5),
            # bump-outs, alternating sides: keep 0.95 m free
            (2.9, 4.4, 0.5, 0.25),
            (5.6, 5.35, 0.5, 0.25),
            (8.4, 4.4, 0.5, 0.25),
        ],
        "start": (0.9, 5.0, 0.0),
        "goal": (11.0, 5.0),
        "obstacle": None,
        "timeout": 150.0,
    },
    "intersection": {
        # Scenario C: the obstacle crosses the junction centre (x = 6.0) at
        # 0.6 m/s and reaches the robot corridor right when the robot arrives
        # (~13 s after the start), so the encounter is reproducible.
        "description": "Cross junction with a patrolling dynamic obstacle (0.6 m/s).",
        "bounds": (0.0, 0.0, 12.0, 10.0),
        "walls": [
            (0.0, 0.0, 0.2, 10.0),
            (11.8, 0.0, 0.2, 10.0),
            (0.0, 0.0, 12.0, 0.2),
            (0.0, 9.8, 12.0, 0.2),
            # horizontal corridor (y in [4.4, 5.6]) interrupted by the junction
            (0.2, 3.9, 4.6, 0.5),
            (7.2, 3.9, 4.6, 0.5),
            (0.2, 5.6, 4.6, 0.5),
            (7.2, 5.6, 4.6, 0.5),
            # vertical corridor (x in [4.8, 7.2])
            (4.8, 0.2, 0.4, 3.7),
            (7.2, 0.2, 0.4, 3.7),
            (4.8, 6.1, 0.4, 3.7),
            (7.2, 6.1, 0.4, 3.7),
        ],
        "start": (0.9, 5.0, 0.0),
        "goal": (11.0, 5.0),
        "obstacle": {
            "name": "dynamic_obstacle",
            "x": 6.0,
            "y": 2.6,
            "radius": 0.28,
            "height": 0.8,
            "speed": 0.60,
            "y_min": 2.2,
            "y_max": 7.8,
        },
        "timeout": 150.0,
    },
    "dense_obstacles": {
        # Scenario D: cluttered field in the spirit of the BARN benchmark. The
        # 0.9 m blocks sit on a 2.0 m staggered grid, so the free gaps are
        # 1.1 m horizontally and 1.2 m vertically: above the 0.44 m footprint
        # but below what a single fixed lookahead handles comfortably.
        "description": "Cluttered 12 x 10 m field, 0.9 m blocks on a staggered grid "
                       "(1.1 m gaps), forcing a zig-zag route to the goal.",
        "bounds": (0.0, 0.0, 12.0, 10.0),
        "walls": [
            # outer walls
            (0.0, 0.0, 0.2, 10.0),
            (11.8, 0.0, 0.2, 10.0),
            (0.0, 0.0, 12.0, 0.2),
            (0.0, 9.8, 12.0, 0.2),
        ] + [
            (cx - 0.45, cy - 0.45, 0.9, 0.9)
            for row, cy in enumerate((2.6, 4.7, 6.8))
            for cx in ((2.5, 4.5, 6.5, 8.5) if row % 2 == 0
                       else (3.5, 5.5, 7.5))
        ],
        "start": (0.9, 0.9, 0.6),
        "goal": (10.8, 8.9),
        "obstacle": None,
        "timeout": 120.0,
    },
}

# Dynamic-obstacle speed ladder for scenario C: the geometry, the start/goal and
# the obstacle model are identical, only the patrol speed changes, so the
# encounter intensity is the single independent variable (the difficulty axis
# used by DynaBARN).
# The upper rung is capped at 0.70 m/s: a 0.9 m/s crossing was measured to be
# physically unavoidable for a 0.45 m/s robot in most phases (every controller
# collided, the condition no longer discriminated between the methods).
for _name, _speed in (("intersection_slow", 0.40), ("intersection_fast", 0.70)):
    _variant = json.loads(json.dumps(SCENARIOS["intersection"]))
    _variant["description"] = (
        "Cross junction with a patrolling dynamic obstacle "
        f"({_speed:.2f} m/s instead of 0.60 m/s).")
    _variant["obstacle"]["speed"] = _speed
    SCENARIOS[_name] = _variant


# --------------------------------------------------------------------------- #
# Gazebo world
# --------------------------------------------------------------------------- #
def wall_links(walls) -> str:
    parts = []
    for index, (x, y, w, h) in enumerate(walls):
        cx, cy = x + w / 2.0, y + h / 2.0
        parts.append(
            f"""
      <link name="wall_{index}">
        <pose>{cx:.3f} {cy:.3f} {WALL_HEIGHT / 2.0:.3f} 0 0 0</pose>
        <collision name="collision">
          <geometry><box><size>{w:.3f} {h:.3f} {WALL_HEIGHT:.3f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{w:.3f} {h:.3f} {WALL_HEIGHT:.3f}</size></box></geometry>
          <material>
            <ambient>0.55 0.57 0.60 1</ambient>
            <diffuse>0.70 0.72 0.75 1</diffuse>
            <specular>0.10 0.10 0.10 1</specular>
          </material>
        </visual>
      </link>"""
        )
    return "".join(parts)


def dynamic_obstacle_model(obstacle) -> str:
    if not obstacle:
        return ""
    r = obstacle["radius"]
    h = obstacle["height"]
    return f"""
    <model name="{obstacle['name']}">
      <pose>{obstacle['x']:.3f} {obstacle['y']:.3f} {h / 2.0:.3f} 0 0 0</pose>
      <link name="body">
        <gravity>false</gravity>
        <inertial>
          <mass>5.0</mass>
          <inertia>
            <ixx>0.2</ixx><ixy>0.0</ixy><ixz>0.0</ixz>
            <iyy>0.2</iyy><iyz>0.0</iyz><izz>0.2</izz>
          </inertia>
        </inertial>
        <collision name="collision">
          <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>
          <material>
            <ambient>0.75 0.15 0.15 1</ambient>
            <diffuse>0.85 0.20 0.20 1</diffuse>
          </material>
        </visual>
      </link>
      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
        <topic>/dynamic_obstacle/cmd_vel</topic>
        <link_name>body</link_name>
      </plugin>
      <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
        <publish_link_pose>false</publish_link_pose>
        <publish_visual_pose>false</publish_visual_pose>
        <publish_collision_pose>false</publish_collision_pose>
        <publish_sensor_pose>false</publish_sensor_pose>
        <publish_model_pose>true</publish_model_pose>
        <publish_nested_model_pose>false</publish_nested_model_pose>
        <use_pose_vector_msg>false</use_pose_vector_msg>
        <update_frequency>30</update_frequency>
      </plugin>
    </model>"""


def world_sdf(name: str, scenario: dict) -> str:
    width = scenario["bounds"][2] - scenario["bounds"][0]
    height = scenario["bounds"][3] - scenario["bounds"][1]
    # 1.45 rad horizontal FOV -> the whole arena fits with a small margin
    camera_height = 0.52 * max(width, height)
    cx = scenario["bounds"][0] + width / 2.0
    cy = scenario["bounds"][1] + height / 2.0
    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="{name}">
    <physics name="1ms" type="dartsim">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <scene>
      <ambient>0.55 0.55 0.55 1</ambient>
      <background>0.75 0.78 0.82 1</background>
      <shadows>true</shadows>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 12 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material>
            <ambient>0.35 0.35 0.35 1</ambient>
            <diffuse>0.45 0.45 0.45 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <model name="walls">
      <static>true</static>{wall_links(scenario["walls"])}
    </model>
    <!-- Overhead observer camera: renders the real Gazebo scene so that the
         experiment figures can show what the simulator actually looks like. -->
    <model name="observer_camera">
      <static>true</static>
      <pose>{cx:.2f} {cy - 0.55 * camera_height:.2f} {camera_height:.2f} 0 0.93 1.5707963</pose>
      <link name="link">
        <sensor name="camera" type="camera">
          <topic>/observer/image</topic>
          <camera>
            <horizontal_fov>1.10</horizontal_fov>
            <image><width>960</width><height>720</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>80</far></clip>
          </camera>
          <always_on>1</always_on>
          <update_rate>5</update_rate>
          <visualize>false</visualize>
        </sensor>
      </link>
    </model>
{dynamic_obstacle_model(scenario["obstacle"])}
  </world>
</sdf>
"""


# --------------------------------------------------------------------------- #
# Occupancy grid
# --------------------------------------------------------------------------- #
def point_in_walls(x: float, y: float, walls) -> bool:
    for (wx, wy, ww, wh) in walls:
        if wx <= x <= wx + ww and wy <= y <= wy + wh:
            return True
    return False


def build_grid(scenario: dict):
    """Rasterise the walls into an occupancy grid, without touching the disk."""
    x0, y0, x1, y1 = scenario["bounds"]
    ox, oy = x0 - MAP_PADDING, y0 - MAP_PADDING
    width = int(round((x1 - x0 + 2 * MAP_PADDING) / RESOLUTION))
    height = int(round((y1 - y0 + 2 * MAP_PADDING) / RESOLUTION))

    rows = []
    for row in range(height):  # row 0 is the top of the image (max y)
        y = oy + (height - row - 0.5) * RESOLUTION
        line = bytearray()
        for col in range(width):
            x = ox + (col + 0.5) * RESOLUTION
            if point_in_walls(x, y, scenario["walls"]):
                line.append(0)          # occupied
            elif x0 <= x <= x1 and y0 <= y <= y1:
                line.append(254)        # free
            else:
                line.append(205)        # unknown
        rows.append(bytes(line))
    return width, height, ox, oy, rows


def write_map(name: str, scenario: dict) -> None:
    width, height, ox, oy, rows = build_grid(scenario)

    pgm_path = MAP_DIR / f"{name}.pgm"
    with open(pgm_path, "wb") as handle:
        handle.write(f"P5\n{width} {height}\n255\n".encode("ascii"))
        for line in rows:
            handle.write(line)

    yaml_path = MAP_DIR / f"{name}.yaml"
    yaml_path.write_text(
        f"image: {name}.pgm\n"
        f"resolution: {RESOLUTION}\n"
        f"origin: [{ox:.3f}, {oy:.3f}, 0.000000]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.196\n",
        encoding="utf-8",
    )
    print(f"  map    -> {pgm_path.relative_to(ROOT)} ({width}x{height})")


# Matches the local costmap inflation radius in config/nav2_params.yaml. A
# scenario that is reachable on the raw grid but not after inflation cannot be
# planned by NavFn and would silently produce a failed episode.
INFLATION = 0.35


def check_connectivity(name: str, scenario: dict) -> tuple[bool, float]:
    """BFS from start to goal over the inflated grid.

    Returns (reachable, inflated path length in metres). The length is a lower
    bound on the detour the planner has to accept in that layout.
    """
    width, height, ox, oy, rows = build_grid(scenario)
    radius = int(math.ceil(INFLATION / RESOLUTION))
    blocked = bytearray(width * height)
    occupied = []
    for row in range(height):
        base = row * width
        line = rows[row]
        for col in range(width):
            if line[col] != 254:
                blocked[base + col] = 1
                if line[col] == 0:
                    occupied.append((col, row))

    for col, row in occupied:
        for dr in range(-radius, radius + 1):
            for dc in range(-radius, radius + 1):
                if dc * dc + dr * dr > radius * radius:
                    continue
                rr, cc = row + dr, col + dc
                if 0 <= rr < height and 0 <= cc < width:
                    blocked[rr * width + cc] = 1

    def cell_of(x: float, y: float) -> tuple[int, int]:
        return (height - 1 - int((y - oy) / RESOLUTION), int((x - ox) / RESOLUTION))

    start = cell_of(scenario["start"][0], scenario["start"][1])
    goal = cell_of(scenario["goal"][0], scenario["goal"][1])
    for cell, label in ((start, "start"), (goal, "goal")):
        row, col = cell
        if not (0 <= row < height and 0 <= col < width):
            print(f"  check  -> {label} is outside the map")
            return False, 0.0
        if blocked[row * width + col]:
            print(f"  check  -> {label} lies inside the inflated obstacle set")
            return False, 0.0

    distance = {start: 0}
    queue = deque([start])
    while queue:
        row, col = queue.popleft()
        if (row, col) == goal:
            return True, distance[(row, col)] * RESOLUTION
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                rr, cc = row + dr, col + dc
                if not (0 <= rr < height and 0 <= cc < width):
                    continue
                if (rr, cc) in distance or blocked[rr * width + cc]:
                    continue
                distance[(rr, cc)] = distance[(row, col)] + 1
                queue.append((rr, cc))
    return False, 0.0


def write_scenario_json(name: str, scenario: dict) -> None:
    payload = dict(scenario)
    payload["name"] = name
    text = json.dumps(payload, indent=2)
    for directory in (SCENARIO_DIR, BRINGUP_SCENARIO_DIR):
        path = directory / f"{name}.json"
        path.write_text(text, encoding="utf-8")
        print(f"  json   -> {path.relative_to(ROOT)}")


def main() -> None:
    WORLD_DIR.mkdir(parents=True, exist_ok=True)
    MAP_DIR.mkdir(parents=True, exist_ok=True)
    SCENARIO_DIR.mkdir(parents=True, exist_ok=True)
    BRINGUP_SCENARIO_DIR.mkdir(parents=True, exist_ok=True)

    failed = []
    for name, scenario in SCENARIOS.items():
        print(f"[{name}]")
        world_path = WORLD_DIR / f"{name}.sdf"
        world_path.write_text(world_sdf(name, scenario), encoding="utf-8")
        print(f"  world  -> {world_path.relative_to(ROOT)}")
        write_map(name, scenario)
        write_scenario_json(name, scenario)
        reachable, length = check_connectivity(name, scenario)
        if reachable:
            print(f"  check  -> reachable after {INFLATION:.2f} m inflation "
                  f"(inflated route {length:.1f} m)")
        else:
            print(f"  check  -> NOT reachable after {INFLATION:.2f} m inflation")
            failed.append(name)

    if failed:
        raise SystemExit("unreachable scenarios: " + ", ".join(failed))


if __name__ == "__main__":
    main()
