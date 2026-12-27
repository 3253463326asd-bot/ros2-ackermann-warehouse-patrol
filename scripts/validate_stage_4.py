#!/usr/bin/env python3
"""Run three isolated static-obstacle CBF cases with independent Fortress truth."""
import argparse
import csv
import json
import math
import os
import subprocess
from pathlib import Path
from contextlib import ExitStack
from datetime import datetime, timezone
from uuid import uuid4

import rclpy
import yaml
from rclpy.qos import qos_profile_sensor_data
from ackermann_interfaces.msg import Drive
from std_msgs.msg import Float64, String

from validate_stage_3 import JOINTS, LINKS, Probe, ground_truth, start

WS = Path(__file__).resolve().parents[1]
CASES = {"front": (1.70, 0.0, .14), "offset": (1.55, .55, .14),
         "inside_guard": (1.20, 0.0, .14)}


class SafetyProbe(Probe):
    def __init__(self):
        super().__init__(command_topic="/drive_nominal")
        self.safe_status = None
        self.guard_gap = None
        self.safe_rows = []
        self.states_seen = set()
        self.direct = self.create_publisher(Drive, "/drive_command", 1)
        self.create_subscription(String, "/cbf/status", self.on_safety, qos_profile_sensor_data)
        self.create_subscription(Float64, "/cbf/guard_gap", self.on_gap, qos_profile_sensor_data)
        self.create_subscription(Drive, "/cbf/filtered_drive", self.on_filtered, qos_profile_sensor_data)

    def on_safety(self, msg):
        self.safe_status = msg.data
        self.states_seen.add(msg.data)

    def on_gap(self, msg):
        self.guard_gap = msg.data

    def on_filtered(self, msg):
        self.safe_rows.append((self.clock, msg.speed_mps, msg.steering_rad,
                               self.safe_status, self.guard_gap))

    def steady(self):
        return (self.clock > .80 and self.safe_status == "nominal_timeout"
                and self.odom and abs(self.odom[4]) < .01 and self.joints
                and all(abs(self.joints[joint][1]) < .02 for joint in JOINTS)
                and LINKS <= self.edges and self.publisher.get_subscription_count() > 0)

    def dump(self, folder):
        self.write(folder)
        with (folder / "cbf_output.csv").open("x", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(("sim_s", "safe_v_mps", "safe_steer_rad", "state", "odom_guard_gap_m"))
            writer.writerows(self.safe_rows)


def assess(folder, case, probe, obstacle, footprint, offset, margin, reserve, motion_start):
    truth = ground_truth(folder)
    if not truth:
        raise RuntimeError("Missing Gazebo truth")
    start_xyz = min(truth, key=lambda p: abs(p[0] - motion_start))
    final = truth[-1]
    x, y, r = obstacle
    clearances = [math.hypot(px + offset*math.cos(yaw) - x, py + offset*math.sin(yaw) - y)
                  - r - footprint for _, px, py, yaw in truth]
    assert len(clearances) > 30
    minimum = min(clearances)
    minimum_guard = minimum - margin - reserve
    maximum_progress = max(p[1] - start_xyz[1] for p in truth)
    maximum_motion = max(math.hypot(p[1]-start_xyz[1], p[2]-start_xyz[2]) for p in truth)
    nonzero = [row for row in probe.safe_rows if row[1] > .03]
    all_ranges_valid = all(math.isfinite(row[1]) and math.isfinite(row[2])
                           and 0 <= row[1] <= .2 + 1e-9
                           and abs(row[2]) <= math.radians(24.622) for row in probe.safe_rows)
    if case == "inside_guard":
        accepted = ("outside_guard" in probe.states_seen and not nonzero and maximum_motion < .005)
    else:
        accepted = ("filtered" in probe.states_seen and bool(nonzero) and maximum_progress > .24
                    and minimum_guard >= -.015)
        if case == "front":
            accepted = accepted and abs(final[2]) < .03 and abs(final[3]) < .06
        if case == "offset":
            accepted = (accepted and final[2] < -.004 and final[3] < -.025
                        and min(row[2] for row in nonzero) < -.035)
    result = {
        "states": sorted(probe.states_seen),
        "obstacle_xy_radius_m": obstacle,
        "initial_world_xy_m_rad": start_xyz[1:],
        "final_world_xy_m_rad": final[1:],
        "maximum_forward_progress_m": maximum_progress,
        "minimum_conservative_body_clearance_m": minimum,
        "minimum_world_guard_gap_m": minimum_guard,
        "min_and_max_filtered_steer_rad": [min(row[2] for row in probe.safe_rows),
                                          max(row[2] for row in probe.safe_rows)],
        "maximum_speed_mps": max(abs(row[5]) for row in probe.rows),
        "final_speed_mps": probe.odom[4],
        "filtered_command_samples": len(probe.safe_rows),
        "world_pose_samples": len(truth),
        "pass": (accepted and all_ranges_valid and minimum >= margin
                 and abs(probe.odom[4]) < .012 and "nominal_timeout" in probe.states_seen),
    }
    with (folder / "metrics.json").open("x") as f:
        json.dump(result, f, indent=2)
    return result


def run(folder, case):
    from ament_index_python.packages import get_package_share_directory
    folder.mkdir()
    base = Path(get_package_share_directory("ackermann_safety")) / "config/front_obstacle.yaml"
    settings = yaml.safe_load(base.read_text())
    param = settings["cbf_node"]["ros__parameters"]
    param["static_obstacles"] = list(CASES[case])
    config = folder / "safety.yaml"
    with config.open("x") as f:
        yaml.safe_dump(settings, f, sort_keys=False)
    partition = "stage4_" + uuid4().hex
    os.environ.update(ROS_DOMAIN_ID=str(90 + uuid4().int % 20), ROS_LOCALHOST_ONLY="1",
                      ROS_LOG_DIR=str(folder/"ros"), IGN_PARTITION=partition, GZ_PARTITION=partition)
    env = dict(os.environ)
    rclpy.init()
    probe = SafetyProbe()
    try:
        with ExitStack() as stack:
            start(stack, env, folder / "world.jsonl",
                  ["ign", "topic", "-e", "--json-output", "-t", "/world/flat_test/dynamic_pose/info"])
            launch = start(stack, env, folder / "launch.log",
                           ["ros2", "launch", "ackermann_sim", "sim.launch.py",
                            f"partition:={partition}", f"sim_log_dir:={folder}", f"safety_config:={config}"])
            probe.spin_until(lambda: launch.poll() is not None or probe.steady(), 26)
            if launch.poll() is not None:
                raise RuntimeError("CBF launch exited before ready")
            if probe.direct.get_subscription_count() != 0:
                raise RuntimeError("CBF launch left an active direct drive subscriber")
            scene = subprocess.check_output([
                "ign", "service", "-s", "/world/flat_test/scene/info",
                "--reqtype", "ignition.msgs.Empty", "--reptype", "ignition.msgs.Scene",
                "--timeout", "3000", "--req", "",
            ], env=env, text=True, timeout=6)
            with (folder / "actual_scene.txt").open("x") as f:
                f.write(scene)
            if 'name: "cbf_obstacle_0"' not in scene or 'name: "inspection_vehicle"' not in scene:
                raise RuntimeError("Loaded Fortress scene lacks the fixture or vehicle")
            motion_start = probe.odom[0]
            probe.drive_for(7.0 if case != "inside_guard" else 2.0, .2, 0.0)
            probe.spin_until(lambda: probe.safe_status == "nominal_timeout", 3)
            since = probe.clock
            probe.spin_until(lambda: probe.clock >= since + 2.8 and abs(probe.odom[4]) < .012, 12)
        return assess(folder, case, probe, CASES[case], param["footprint_radius_m"],
                      param["footprint_offset_m"], param["minimum_clearance_m"],
                      param["braking_reserve_m"], motion_start)
    finally:
        probe.dump(folder)
        probe.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES)
    args = parser.parse_args()
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    folder = WS / "results" / f"stage4_{stamp}_{uuid4().hex[:8]}"
    folder.mkdir()
    print(folder, flush=True)
    report = {}
    for case in ([args.case] if args.case else CASES):
        report[case] = run(folder / case, case)
        print(f"{case}: {'PASS' if report[case]['pass'] else 'FAIL'}", flush=True)
    with (folder / "summary.json").open("x") as f:
        json.dump(report, f, indent=2)
    return 0 if all(item["pass"] for item in report.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())

