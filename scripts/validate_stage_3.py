#!/usr/bin/env python3
"""Cold-start end-to-end ROS 2 and Fortress acceptance with independent world truth."""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
from contextlib import ExitStack
from datetime import datetime, timezone
from uuid import uuid4

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ackermann_interfaces.msg import Drive
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


WS = Path(__file__).resolve().parents[1]
STEER = ("front_left_steering_joint", "front_right_steering_joint")
REAR = ("rear_left_wheel_joint", "rear_right_wheel_joint")
JOINTS = (*STEER, *REAR, "front_left_wheel_joint", "front_right_wheel_joint")
STOP_SPEED_MPS = .01
STOP_CONFIRM_S = .20
LINKS = {("base_link", "front_left_steering"), ("base_link", "front_right_steering"),
         ("base_link", "rear_left_wheel"), ("base_link", "rear_right_wheel"),
         ("front_left_steering", "front_left_wheel"),
         ("front_right_steering", "front_right_wheel"), ("odom", "base_link")}


def secs(msg):
    return msg.sec + msg.nanosec * 1e-9


def yaw(z, w):
    return 2 * math.atan2(z, w)


def wrapped(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Probe(Node):
    def __init__(self, command_topic="/drive_command"):
        super().__init__("stage3_probe")
        self.publisher = self.create_publisher(Drive, command_topic, 1)
        self.clock = 0.0
        self.status = None
        self.transitions = []
        self.odom = None
        self.feedback = None
        self.joints = None
        self.tf_odom = {}
        self.edges = set()
        self.rows = []
        for msg, topic, cb in (
            (Clock, "/clock", self.on_clock), (Odometry, "/odom", self.on_odom),
            (Drive, "/drive_feedback", self.on_feedback), (JointState, "/joint_states", self.on_joints),
            (String, "/chassis_status", self.on_status), (TFMessage, "/tf", self.on_tf),
        ):
            self.create_subscription(msg, topic, cb, qos_profile_sensor_data)

    def on_clock(self, msg):
        self.clock = secs(msg.clock)

    def on_odom(self, msg):
        pose = msg.pose.pose
        twist = msg.twist.twist
        self.odom = (secs(msg.header.stamp), pose.position.x, pose.position.y,
                     yaw(pose.orientation.z, pose.orientation.w), twist.linear.x,
                     twist.angular.z, msg.header.frame_id, msg.child_frame_id)
        joints = self.joints or {}
        self.rows.append((time.monotonic(), *self.odom[:6],
                          *(joints.get(j, (math.nan, math.nan))[0 if i < 2 else 1]
                            for i, j in enumerate((*STEER, *REAR))), self.status))

    def on_feedback(self, msg):
        self.feedback = msg

    def on_joints(self, msg):
        if len(msg.name) == len(msg.position) == len(msg.velocity) and set(JOINTS) <= set(msg.name):
            self.joints = dict(zip(msg.name, zip(msg.position, msg.velocity)))

    def on_status(self, msg):
        if self.status != msg.data:
            self.status = msg.data
            self.transitions.append((time.monotonic(), self.clock, self.status))

    def on_tf(self, msg):
        for t in msg.transforms:
            edge = (t.header.frame_id, t.child_frame_id)
            self.edges.add(edge)
            if edge == ("odom", "base_link"):
                p, q = t.transform.translation, t.transform.rotation
                self.tf_odom[secs(t.header.stamp)] = (p.x, p.y, yaw(q.z, q.w))

    def zero_state_ready(self):
        return (self.clock >= 0.6 and self.status == "awaiting_command"
                and self.odom and abs(self.odom[4]) < 0.01 and self.feedback is not None
                and abs(self.feedback.steering_rad) < 0.02 and self.joints
                and all(abs(self.joints[name][1]) < 0.02 for name in JOINTS)
                and LINKS <= self.edges and self.publisher.get_subscription_count() > 0)

    def spin_until(self, condition, seconds, command=None):
        deadline = time.monotonic() + seconds
        last_sent = (0.0, 0.0)
        while time.monotonic() < deadline:
            if condition():
                return last_sent
            now = time.monotonic()
            if command is not None and now - last_sent[0] >= 0.045:
                self.publisher.publish(command)
                last_sent = (now, self.clock)
            rclpy.spin_once(self, timeout_sec=0.01)
        raise RuntimeError(f"Condition did not arrive. clock={self.clock} status={self.status}"
                           f" odom={self.odom} edges={sorted(self.edges)}")

    def drive_for(self, sim_seconds, speed, steer):
        end = self.clock + sim_seconds
        return self.spin_until(lambda: self.clock >= end, 18,
                               Drive(speed_mps=speed, steering_rad=steer))

    def write(self, folder):
        with (folder / "ros_feedback.csv").open("x", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(("steady_s", "sim_s", "odom_x_m", "odom_y_m", "odom_yaw_rad",
                             "speed_mps", "yaw_rate_radps", "front_left_rad", "front_right_rad",
                             "rear_left_radps", "rear_right_radps", "state"))
            writer.writerows(self.rows)
        with (folder / "status.json").open("x") as f:
            json.dump(self.transitions, f, indent=2)


def stop(process):
    if process.poll() is None:
        # Let ros2 launch signal its own children; Transport echo exits on SIGINT.
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)


def start(stack, env, output, args):
    log = stack.enter_context(output.open("xb"))
    process = subprocess.Popen(args, cwd=WS, env=env, stdout=log, stderr=subprocess.STDOUT,
                               start_new_session=True)
    stack.callback(stop, process)
    return process


def ground_truth(folder):
    result = []
    with (folder / "world.jsonl").open() as data:
        for line in data:
            if not line.strip().startswith("{") or not line.endswith("\n"):
                continue
            msg = json.loads(line)
            robot = next((p for p in msg.get("pose", ()) if p["name"] == "inspection_vehicle"), None)
            if robot is None:
                continue
            time_stamp = msg["header"]["stamp"]
            t = int(time_stamp.get("sec", 0)) + int(time_stamp.get("nsec", 0))*1e-9
            p, q = robot["position"], robot["orientation"]
            result.append((t, p.get("x", 0.0), p.get("y", 0.0),
                           yaw(q.get("z", 0.0), q.get("w", 1.0))))
    return result


def assess(folder, case, probe, initial, before, moving, stopped, sent, reported):
    truth = ground_truth(folder)
    aligned = [min(truth, key=lambda row: abs(row[0] - point[0]))
               for point in (initial, before, moving, stopped)]
    origin, a, b, end = aligned
    sync_error = max(abs(row[0] - point[0])
                     for row, point in zip(aligned, (initial, before, moving, stopped)))
    dx, dy, da = b[1]-a[1], b[2]-a[2], wrapped(b[3]-a[3])
    ox, oy, oa = moving[1]-before[1], moving[2]-before[2], wrapped(moving[3]-before[3])
    paired = [math.dist(p[2:5], probe.tf_odom[p[1]]) for p in probe.rows if p[1] in probe.tf_odom]
    sent_wall, sent_sim = sent
    expiry = next(t for t, _, state in probe.transitions if state == "timed_out" and t > sent_wall)
    after_drop = [row for row in probe.rows if row[0] >= sent_wall]
    last_moving = max((i for i, row in enumerate(after_drop) if abs(row[5]) >= STOP_SPEED_MPS),
                      default=-1)
    quiet = after_drop[last_moving+1:]
    if not quiet or quiet[-1][1] - quiet[0][1] < STOP_CONFIRM_S:
        raise RuntimeError("Wheel odometry did not confirm sustained standstill")
    stop_sim = quiet[0][1]
    drop_idx = min(range(len(truth)), key=lambda i: abs(truth[i][0] - sent_sim))
    stop_idx = min(range(len(truth)), key=lambda i: abs(truth[i][0] - stop_sim))
    stop_distance = sum(math.dist(truth[i][1:3], truth[i+1][1:3])
                        for i in range(drop_idx, stop_idx))
    # Match the stop declaration with independent world pose during its quiet window.
    quiet_end = min(truth, key=lambda row: abs(row[0] - stop_sim - STOP_CONFIRM_S))
    quiet_drift = math.dist(quiet_end[1:3], truth[stop_idx][1:3])
    turning = {"straight": 0, "left": 1, "right": -1}[case]
    angles = [moving[8], moving[9]]
    rates = [moving[10], moving[11]]
    proof = {
        "world_initial_xy_m": list(origin[1:3]),
        "world_motion_m_rad": [dx, dy, da], "odom_motion_m_rad": [ox, oy, oa],
        "max_truth_stamp_skew_s": sync_error,
        "max_odom_tf_difference": max(paired, default=math.inf),
        "matched_odom_tf_samples": len(paired), "tf_edges": sorted(probe.edges),
        "front_measured_rad": angles, "rear_measured_radps": rates,
        "reported_speed_mps": reported[0], "reported_virtual_steering_rad": reported[1],
        "watchdog_transition_wall_s": expiry - sent_wall,
        "stop_speed_threshold_mps": STOP_SPEED_MPS,
        "stop_time_sim_s_after_last_command": stop_sim - sent_sim,
        "world_stop_path_m_after_last_command": stop_distance,
        "world_drift_during_stop_confirmation_m": quiet_drift,
        "world_after_drop_motion_m": math.hypot(end[1]-b[1], end[2]-b[2]),
        "final_speed_mps": stopped[4],
    }
    direction_ok = ((abs(dy) < .035 and abs(da) < .06) if turning == 0 else
                    (turning*dy > .025 and turning*da > .12
                     and angles[0]-angles[1] > .02
                     and turning*(rates[1]-rates[0]) > .10))
    feedback_ok = (reported[0] > .12 and abs(reported[0]-moving[4]) < .035
                   and (abs(reported[1]) < .04 if turning == 0 else turning*reported[1] > .15))
    proof["pass"] = (feedback_ok and math.hypot(*origin[1:3]) < .005 and sync_error < .1 and dx > .32
                     and direction_ok and math.hypot(dx-ox, dy-oy) < .09
                     and abs(wrapped(da-oa)) < .14 and len(paired) > 15
                     and proof["max_odom_tf_difference"] < 1e-10 and LINKS <= probe.edges
                     and stopped[6:8] == ("odom", "base_link") and .20 < expiry-sent_wall < .65
                     and stop_idx > drop_idx and 0.0 < stop_sim-sent_sim < 2.5
                     and quiet_drift < .005 and stop_distance < .25
                     and abs(stopped[4]) < STOP_SPEED_MPS
                     and proof["world_after_drop_motion_m"] < .25)
    with (folder / "metrics.json").open("x") as f:
        json.dump(proof, f, indent=2)
    return proof


def run(folder, case, domain):
    folder.mkdir()
    partition = "stage3_" + uuid4().hex
    os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY="1", ROS_LOG_DIR=str(folder/"ros"),
                      IGN_PARTITION=partition, GZ_PARTITION=partition)
    env = dict(os.environ)
    rclpy.init()
    probe = Probe()
    try:
        with ExitStack() as stack:
            start(stack, env, folder / "world.jsonl",
                  ["ign", "topic", "-e", "--json-output", "-t", "/world/flat_test/dynamic_pose/info"])
            launch = start(stack, env, folder / "launch.log",
                           ["ros2", "launch", "ackermann_sim", "sim.launch.py",
                            f"partition:={partition}", f"sim_log_dir:={folder}"])
            probe.spin_until(lambda: launch.poll() is not None or probe.zero_state_ready(), 26)
            if launch.poll() is not None:
                raise RuntimeError("Launch exited before ready")
            initial = probe.odom
            sign = {"straight": 0, "left": 1, "right": -1}[case]
            steer = math.atan(sign * .65 * .55)
            probe.drive_for(1.4, 0.0, steer)
            before = probe.odom
            sent = probe.drive_for(3.0, .2, steer)
            moving = (*probe.odom, *(probe.joints[j][0] for j in STEER),
                      *(probe.joints[j][1] for j in REAR))
            reported = (probe.feedback.speed_mps, probe.feedback.steering_rad)
            if probe.status != "tracking":
                raise RuntimeError("Drive stream did not remain in tracking")
            probe.spin_until(lambda: probe.status == "timed_out", 2)
            proof_start = probe.clock
            probe.spin_until(lambda: probe.clock >= proof_start + 2.8 and abs(probe.odom[4]) < STOP_SPEED_MPS, 10)
            stopped = probe.odom
        return assess(folder, case, probe, initial, before, moving, stopped, sent, reported)
    finally:
        probe.write(folder)
        probe.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=("straight", "left", "right"))
    args = parser.parse_args()
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    root = WS / "results" / f"stage3_{stamp}_{uuid4().hex[:8]}"
    root.mkdir()
    print(root, flush=True)
    report = {}
    for index, case in enumerate([args.case] if args.case else ["straight", "left", "right"]):
        report[case] = run(root / case, case, 30 + uuid4().int % 35 + index)
        print(f"{case}: {'PASS' if report[case]['pass'] else 'FAIL'}", flush=True)
    with (root / "summary.json").open("x") as f:
        json.dump(report, f, indent=2)
    return 0 if all(value["pass"] for value in report.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())

