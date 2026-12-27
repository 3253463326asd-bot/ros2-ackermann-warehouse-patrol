#!/usr/bin/env python3
"""Verify native Fortress sensor measurements and an observed moving obstacle stop."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import subprocess
import time
from uuid import uuid4

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from validate_stage_3 import Probe, ground_truth, secs, start

WS = Path(__file__).resolve().parents[1]


class SensorProbe(Probe):
    def __init__(self):
        super().__init__(command_topic="/perception/drive_requested")
        self.scan = self.imu = self.perception_state = None
        self.static_frames = {}
        self.counts = {"scan": 0, "imu": 0, "detections": 0}
        self.observed_corridor = []
        self.perception_states = []
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/data", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(PoseArray, "/obstacles/detections", self.on_detect,
                                 qos_profile_sensor_data)
        self.create_subscription(String, "/perception/status", self.on_perception,
                                 qos_profile_sensor_data)
        self.create_subscription(TFMessage, "/tf_static", self.on_static,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_scan(self, msg):
        self.scan = msg
        self.counts["scan"] += 1

    def on_imu(self, msg):
        self.imu = msg
        self.counts["imu"] += 1

    def on_detect(self, msg):
        self.counts["detections"] += 1
        for pose in msg.poses:
            p = pose.position
            if 0.0 < p.x < 1.60 and abs(p.y) < .34:
                self.observed_corridor.append((secs(msg.header.stamp), p.x, p.y))

    def on_perception(self, msg):
        if self.perception_state != msg.data:
            self.perception_state = msg.data
            self.perception_states.append((self.clock, msg.data))

    def on_static(self, msg):
        for t in msg.transforms:
            p = t.transform.translation
            self.static_frames[t.child_frame_id] = (t.header.frame_id, p.x, p.y, p.z)

    def ready(self):
        return (self.clock > .85 and self.odom and abs(self.odom[4]) < .01
                and self.counts["scan"] >= 5 and self.counts["imu"] >= 15
                and self.counts["detections"] > 0
                and "lidar_link" in self.static_frames and "imu_link" in self.static_frames)

    def angle_range(self, angle):
        index = round((angle - self.scan.angle_min) / self.scan.angle_increment)
        return self.scan.ranges[index]


def move_crossing(folder, env, start_y=1.72, end_y=0., duration=1.25,
                  logname="crossing_control.json"):
    from ament_index_python.packages import get_package_prefix
    mover = Path(get_package_prefix("ackermann_sim")) / "lib/ackermann_sim/move_crossing"
    out = subprocess.check_output(
        [str(mover), "1.65", str(start_y), str(end_y), str(duration)],
        env=env, text=True, timeout=8)
    positions = [float(y) for y in out.splitlines()]
    if len(positions) != 8 or abs(positions[-1] - end_y) > 1e-6:
        raise RuntimeError("Crossing motion did not reach the commanded final position")
    with (folder / logname).open("x") as output:
        json.dump({"wall_duration_s": duration, "commanded_y_m": positions}, output, indent=2)


def run(folder, crossing):
    folder.mkdir()
    partition = "stage5_" + uuid4().hex
    os.environ.update(ROS_DOMAIN_ID=str(111 + uuid4().int % 10), ROS_LOCALHOST_ONLY="1",
                      ROS_LOG_DIR=str(folder/"ros"), IGN_PARTITION=partition, GZ_PARTITION=partition)
    env = dict(os.environ)
    rclpy.init()
    probe = SensorProbe()
    try:
        with ExitStack() as stack:
            start(stack, env, folder / "world.jsonl",
                  ["ign", "topic", "-e", "--json-output", "-t", "/world/flat_test/dynamic_pose/info"])
            launch = start(stack, env, folder / "launch.log",
                           ["ros2", "launch", "ackermann_sim", "sim.launch.py", "sensors:=true",
                            f"partition:={partition}", f"sim_log_dir:={folder}",
                            f"crossing_obstacle:={str(crossing).lower()}"])
            probe.spin_until(lambda: launch.poll() is not None or probe.ready(), 38)
            if launch.poll() is not None:
                raise RuntimeError("Sensor launch exited before ready")
            ranges = {"front": probe.angle_range(0.), "left": probe.angle_range(math.pi / 2),
                      "right": probe.angle_range(-math.pi / 2)}
            imu = probe.imu
            omega = math.hypot(imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z)
            result = {
                "beam_count": len(probe.scan.ranges), "stationary_ranges_m": ranges,
                "imu_z_acceleration_mps2": imu.linear_acceleration.z,
                "imu_angular_speed_radps": omega, "frames": probe.static_frames,
                "scan_frame_id": probe.scan.header.frame_id, "imu_frame_id": imu.header.frame_id,
                "scan_clock_skew_sim_s": abs(secs(probe.scan.header.stamp) - probe.clock),
                "imu_clock_skew_sim_s": abs(secs(imu.header.stamp) - probe.clock),
            }
            passed = (len(probe.scan.ranges) == 481 and .0 < ranges["front"]
                      and abs(ranges["front"] - 5.07) < .18 and abs(ranges["left"] - 2.37) < .18
                      and abs(ranges["right"] - 2.37) < .18
                      and abs(imu.linear_acceleration.z - 9.80665) < .2 and omega < .03
                      and result["scan_frame_id"] == "lidar_link"
                      and result["imu_frame_id"] == "imu_link"
                      and all(probe.static_frames[name][0] == "base_link"
                              for name in ("lidar_link", "imu_link"))
                      and result["scan_clock_skew_sim_s"] < .22
                      and result["imu_clock_skew_sim_s"] < .22)
            if crossing:
                from ackermann_interfaces.msg import Drive
                drive = Drive(speed_mps=.20, steering_rad=0.)
                probe.spin_until(lambda: probe.odom[1] > .15, 12, drive)
                moving_speed = probe.odom[4]
                with ThreadPoolExecutor(max_workers=1) as executor:
                    task = executor.submit(move_crossing, folder, env)
                    probe.spin_until(lambda: task.done(), 14, drive)
                    task.result()
                probe.spin_until(lambda: probe.perception_state == "obstacle_stop", 5, drive)
                probe.drive_for(2.8, .20, 0.)
                result.update({"speed_before_crossing": moving_speed, "final_speed_mps": probe.odom[4],
                               "obstacle_stop_active_with_command_stream": probe.perception_state == "obstacle_stop",
                               "independent_detection_count": len(probe.observed_corridor)})
                passed = (passed and moving_speed > .12 and abs(probe.odom[4]) < .015
                          and result["obstacle_stop_active_with_command_stream"]
                          and bool(probe.observed_corridor))
        truth = ground_truth(folder)
        result.update({"messages": probe.counts, "perception_states": probe.perception_states,
                       "world_final_xy_m_rad": truth[-1][1:]})
        if crossing:
            # The obstacle ends at x=1.65 and radius .17. Bounding every tire sweep gives
            # the forward-most chassis-frame x as .83 m when yaw remains near zero.
            front_gap = 1.65-.17-.83-max(row[1] for row in truth)
            result["conservative_longitudinal_clearance_m"] = front_gap
            passed = passed and abs(truth[-1][3]) < .03 and front_gap > .04
        result["pass"] = passed
        (folder / "metrics.json").write_text(json.dumps(result, indent=2))
        return result
    finally:
        probe.write(folder)
        (folder / "corridor_observations.json").write_text(json.dumps(probe.observed_corridor, indent=2))
        probe.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=("stationary", "crossing"))
    args = parser.parse_args()
    suffix = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    root = WS / "results" / f"stage5_sensors_{suffix}_{uuid4().hex[:8]}"
    root.mkdir()
    print(root, flush=True)
    cases = [args.case] if args.case else ["stationary", "crossing"]
    results = {}
    for case in cases:
        results[case] = run(root / case, case == "crossing")
        print(f"{case}: {'PASS' if results[case]['pass'] else 'FAIL'}", flush=True)
    (root / "summary.json").write_text(json.dumps(results, indent=2))
    return 0 if all(result["pass"] for result in results.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())

