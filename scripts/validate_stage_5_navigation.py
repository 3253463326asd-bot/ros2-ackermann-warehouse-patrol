#!/usr/bin/env python3
"""Send a Nav2 action and compare localized and physical goal arrival."""
import argparse
from contextlib import ExitStack
from datetime import datetime, timezone
import json
import math
import os
import time
import yaml
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
from uuid import uuid4

import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Path as PlannedPath
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from ackermann_interfaces.msg import Drive

from validate_stage_3 import ground_truth, secs, start, wrapped, yaw
from validate_stage_5_sensors import SensorProbe

WS = Path(__file__).resolve().parents[1]
GOAL = (2.35, -.40, -.18)


class NavigationProbe(SensorProbe):
    def __init__(self):
        super().__init__()
        self.map_shape = None
        self.localizations, self.plans, self.twists, self.adapted = [], [], [], []
        self.cbf_states = set()
        self.create_subscription(OccupancyGrid, "/map", self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_localized,
                                 qos_profile_sensor_data)
        self.create_subscription(PlannedPath, "/plan", self.on_plan, qos_profile_sensor_data)
        self.create_subscription(Twist, "/navigation/cmd_vel", self.on_twist, qos_profile_sensor_data)
        self.create_subscription(Drive, "/perception/drive_requested", self.on_adapted,
                                 qos_profile_sensor_data)
        self.create_subscription(String, "/cbf/status", lambda msg: self.cbf_states.add(msg.data),
                                 qos_profile_sensor_data)
        self.action = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.bt_state = self.create_client(GetState, "/bt_navigator/get_state")

    def on_map(self, msg):
        self.map_shape = (msg.header.frame_id, msg.info.width, msg.info.height, msg.info.resolution)

    def on_localized(self, msg):
        pose = msg.pose.pose
        self.localizations.append((secs(msg.header.stamp), pose.position.x, pose.position.y,
                                   yaw(pose.orientation.z, pose.orientation.w)))

    def on_plan(self, msg):
        if msg.poses:
            self.plans.append({"frame": msg.header.frame_id, "samples": len(msg.poses),
                               "xy": [[p.pose.position.x, p.pose.position.y] for p in msg.poses]})

    def on_twist(self, msg):
        self.twists.append((self.clock, msg.linear.x, msg.angular.z))

    def on_adapted(self, msg):
        self.adapted.append((self.clock, msg.speed_mps, msg.steering_rad))

    def fully_ready(self):
        return (self.ready() and self.map_shape is not None and bool(self.localizations)
                and ("map", "odom") in self.edges and self.action.server_is_ready()
                and self.bt_state.service_is_ready())

    def wait_active(self, launch):
        deadline = time.monotonic() + 25.
        while launch.poll() is None and time.monotonic() < deadline:
            state = self.bt_state.call_async(GetState.Request())
            self.spin_until(state.done, 4)
            if state.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                return
            # Spin between requests so TF and diagnostics continue to be received.
            rclpy.spin_once(self, timeout_sec=.10)
        raise RuntimeError("Nav2 navigator did not become active")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--side", choices=("left", "right"))
    args = parser.parse_args()
    side = {"left": 1, "right": -1, None: 0}[args.side]
    # The north shelf restricts the final swept footprint on the left route.
    target = (3.46, .44 if side > 0 else -.49, side * .045) if side else GOAL
    fixture = (2.60, -side * .79, .17) if side else (2.25, 1.38, .17)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    run = WS / "results" / f"stage5_nav_{stamp}_{uuid4().hex[:8]}"
    run.mkdir()
    print(run, flush=True)
    (run / "tmp").mkdir()
    chosen = ()
    if side:
        source = Path(get_package_share_directory("ackermann_navigation")) / "config/nav_cbf.yaml"
        data = yaml.safe_load(source.read_text())
        data["cbf_node"]["ros__parameters"]["static_obstacles"] = list(fixture)
        used = run / "detour_fixture.yaml"
        with used.open("x") as output:
            yaml.safe_dump(data, output)
        chosen = (f"safety_config:={used}",)
    partition = "stage5_nav_" + uuid4().hex
    os.environ.update(ROS_DOMAIN_ID=str(125 + uuid4().int % 20), ROS_LOCALHOST_ONLY="1",
                      ROS_LOG_DIR=str(run/"ros"), TMPDIR=str(run/"tmp"), IGN_PARTITION=partition, GZ_PARTITION=partition)
    env = dict(os.environ)
    rclpy.init()
    probe = NavigationProbe()
    try:
        with ExitStack() as stack:
            start(stack, env, run / "world.jsonl",
                  ["ign", "topic", "-e", "--json-output", "-t", "/world/flat_test/dynamic_pose/info"])
            launch = start(stack, env, run / "launch.log",
                           ["ros2", "launch", "ackermann_navigation", "navigation.launch.py",
                            f"partition:={partition}", f"sim_log_dir:={run}", *chosen])
            probe.spin_until(lambda: launch.poll() is not None or probe.fully_ready(), 40)
            if launch.poll() is not None:
                raise RuntimeError("Navigation launch exited before map/localization/action were ready")
            probe.wait_active(launch)
            goal = NavigateToPose.Goal()
            if side:
                goal.behavior_tree = str(Path(get_package_share_directory("ackermann_navigation"))
                                         / "config/static_detour.xml")
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = probe.scan.header.stamp
            goal.pose.pose.position.x, goal.pose.pose.position.y, target_yaw = target
            goal.pose.pose.orientation.z = math.sin(target_yaw/2)
            goal.pose.pose.orientation.w = math.cos(target_yaw/2)
            future = probe.action.send_goal_async(goal)
            probe.spin_until(future.done, 8)
            handle = future.result()
            if not handle.accepted:
                raise RuntimeError("Nav2 rejected the goal")
            complete = handle.get_result_async()
            probe.spin_until(lambda: complete.done() or launch.poll() is not None, 65)
            if not complete.done():
                raise RuntimeError("Navigation launch exited during goal")
            status = complete.result().status
            end = probe.clock
            probe.spin_until(lambda: probe.clock >= end + 2., 12)
        truth = ground_truth(run)
        final = truth[-1]
        error = math.dist(final[1:3], target[:2])
        yaw_error = abs(wrapped(final[3] - target[2]))
        comparisons = []
        for estimate in probe.localizations:
            sample = min(truth, key=lambda row: abs(row[0] - estimate[0]))
            if abs(sample[0] - estimate[0]) < .10:
                comparisons.append(math.dist(sample[1:3], estimate[1:3]))
        pivots = sum(abs(v) <= .009 and abs(w) > .02 for _, v, w in probe.twists)
        fx, fy, fr = fixture
        obstacle_gap = min(math.hypot(x + .325*math.cos(a) - fx, y + .325*math.sin(a) - fy)
                           - .62 - fr for _, x, y, a in truth)
        passing = min(truth, key=lambda row: abs(row[1] + .325*math.cos(row[3]) - fx))
        center_y = passing[2] + .325*math.sin(passing[3])
        report = {"target_map_xy_yaw": target, "requested_detour": args.side,
                  "fixture_xy_radius_m": fixture, "rear_axle_y_by_fixture_m": passing[2],
                  "protected_center_y_by_fixture_m": center_y, "nav2_action_status": status,
                  "final_world_xy_yaw": final[1:], "world_xy_error_m": error,
                  "world_yaw_error_rad": yaw_error, "map_frame_size_resolution": probe.map_shape,
                  "max_localization_error_m": max(comparisons, default=math.inf),
                  "localization_comparisons": len(comparisons),
                  "number_of_plans": len(probe.plans),
                  "max_plan_samples": max((p["samples"] for p in probe.plans), default=0),
                  "nonzero_twist_samples": sum(v > .02 for _, v, _ in probe.twists),
                  "pure_yaw_twist_count": pivots,
                  "minimum_cbf_fixture_clearance_m": obstacle_gap,
                  "maximum_adapted_steer_rad": max((abs(s) for _, _, s in probe.adapted), default=0.),
                  "perception_states": probe.perception_states,
                  "cbf_states": sorted(probe.cbf_states),
                  "final_measured_speed_mps": probe.odom[4]}
        passed = (status == GoalStatus.STATUS_SUCCEEDED and error <= .25 and yaw_error < .46
                  and probe.map_shape[:3] == ("map", 160, 120) and len(comparisons) >= 6
                  and report["max_localization_error_m"] < .16 and pivots == 0
                  and report["max_plan_samples"] > 10 and report["nonzero_twist_samples"] > 25
                  and ("map", "odom") in probe.edges and "nominal" in probe.cbf_states
                  and abs(probe.odom[4]) < .015 and obstacle_gap > .05)
        if side:
            passed = passed and side * center_y > .25 and final[1] > fx + fr + .35
        report["pass"] = passed
        (run / "summary.json").write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
        return 0 if passed else 1
    finally:
        probe.write(run)
        for name, data in (("amcl_poses", probe.localizations), ("plans", probe.plans),
                           ("twist_commands", probe.twists), ("ackermann_commands", probe.adapted)):
            (run / f"{name}.json").write_text(json.dumps(data, indent=2))
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

