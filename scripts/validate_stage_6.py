#!/usr/bin/env python3
"""Reproducible controlled Fortress trials for the Ackermann safety filter."""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import csv
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import random
import statistics
import subprocess
import time
from uuid import uuid4

import rclpy
from ackermann_interfaces.msg import Drive
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from validate_stage_3 import JOINTS, LINKS, Probe, ground_truth, start

WS = Path(__file__).resolve().parents[1]
CASES = ("front_r1", "front_r2", "front_r3", "direct_control", "noise",
         "fixed_delay", "packet_loss", "lateral_wrench")
SPEED = .2
DRIVE_S = 7.0


class ExperimentProbe(Probe):
    def __init__(self, enabled):
        super().__init__("/drive_nominal" if enabled else "/drive_command")
        self.cbf = None
        self.cbf_states = []
        self.filtered = []
        self.create_subscription(String, "/cbf/status", self.on_cbf, qos_profile_sensor_data)
        self.create_subscription(Drive, "/cbf/filtered_drive", self.on_filtered,
                                 qos_profile_sensor_data)

    def on_cbf(self, msg):
        if msg.data != self.cbf:
            self.cbf = msg.data
            self.cbf_states.append((self.clock, self.cbf))

    def on_filtered(self, msg):
        self.filtered.append((self.clock, msg.speed_mps, msg.steering_rad))

    def ready(self, filter_enabled):
        status = self.cbf == "nominal_timeout" if filter_enabled else self.status == "awaiting_command"
        return (status and self.clock > .7 and self.odom and abs(self.odom[4]) < .01
                and self.joints and all(abs(self.joints[j][1]) < .02 for j in JOINTS)
                and LINKS <= self.edges and self.publisher.get_subscription_count() > 0)


def push_wrench(env, folder):
    command = [
        "ign", "topic", "-t", "/world/flat_test/wrench", "-m", "ignition.msgs.EntityWrench",
        "-p", 'entity: {name: "inspection_vehicle" type: MODEL} wrench: {force: {y: 50000.0}}',
    ]
    with (folder / "wrench.log").open("x") as f:
        f.write(f"One Fortress physics step (1 ms), 50 N·s nominal impulse\n")
        f.flush()
        subprocess.run(command, env=env, stdout=f, stderr=f, timeout=5, check=True)


def send_trial(probe, folder, env, case):
    begin = probe.clock
    deadline = time.monotonic() + 24
    next_sample = time.monotonic()
    rng = random.Random(614)
    outgoing = deque()
    events = []
    pulse = None
    with (folder / "nominal_input.csv").open("x", newline="") as f, ThreadPoolExecutor(max_workers=1) as pool:
        log = csv.writer(f)
        log.writerow(("sim_time_s", "steady_time_s", "event", "speed_mps", "steering_rad", "queue_age_s"))
        while probe.clock < begin + DRIVE_S:
            now = time.monotonic()
            elapsed = probe.clock - begin
            if now >= deadline:
                raise RuntimeError(f"Trial clock did not advance: {probe.clock}")
            if pulse is None and case == "lateral_wrench" and elapsed > 1.4:
                pulse = pool.submit(push_wrench, env, folder)
            if now >= next_sample:
                next_sample = now + .046
                v = SPEED + (rng.gauss(0, .02) if case == "noise" else 0.)
                delta = rng.gauss(0, .026) if case == "noise" else 0.
                blackout = 1.8 <= elapsed < 2.40
                dropped = case == "packet_loss" and (blackout or rng.random() < .28)
                disposition = "burst_drop" if dropped and blackout else "drop" if dropped else "created"
                log.writerow((elapsed, now, disposition, v, delta, 0.))
                events.append((disposition, v, delta, 0.))
                if not dropped:
                    outgoing.append((now, v, delta))
            delay = .18 if case == "fixed_delay" else 0.
            while outgoing and now - outgoing[0][0] >= delay:
                born, v, delta = outgoing.popleft()
                probe.publisher.publish(Drive(speed_mps=v, steering_rad=delta))
                log.writerow((elapsed, now, "sent", v, delta, now-born))
                events.append(("sent", v, delta, now-born))
            rclpy.spin_once(probe, timeout_sec=.01)
        if pulse:
            pulse.result()
    return begin, events


def evaluate(folder, case, probe, begin, events):
    world = ground_truth(folder)
    before = min(world, key=lambda row: abs(row[0] - begin))
    final = world[-1]
    gap = min(math.hypot(x + .325*math.cos(yaw) - 1.7, y + .325*math.sin(yaw))
              - .62 - .14 for _, x, y, yaw in world)
    contacts = 0
    for name in ("front_frame", "front_left", "front_right"):
        with (folder / f"contacts_{name}.jsonl").open() as f:
            for line in f:
                if line.lstrip().startswith("{") and "cbf_obstacle_0" in line:
                    contacts += 1
    sent = [e for e in events if e[0] == "sent"]
    dropped = sum(e[0] in ("burst_drop", "drop") for e in events)
    burst = sum(e[0] == "burst_drop" for e in events)
    ages = [e[3] for e in sent]
    during = [s for t, s in probe.cbf_states if begin + .25 < t < begin + DRIVE_S - .20]
    v_stdev = statistics.pstdev(e[1] for e in sent)
    steer_stdev = statistics.pstdev(e[2] for e in sent)
    max_y = max(abs(row[2] - before[2]) for row in world)
    metrics = {
        "minimum_conservative_clearance_m": gap,
        "fixture_contact_messages": contacts,
        "world_final_xy_yaw": final[1:],
        "world_max_lateral_displacement_m": max_y,
        "max_measured_speed_mps": max(abs(row[5]) for row in probe.rows),
        "final_measured_speed_mps": probe.odom[4],
        "filter_active_states": sorted(set(during)),
        "positive_command_samples": sum(e[1] > 0. for e in sent),
        "sent": len(sent), "deliberately_dropped": dropped, "burst_dropped": burst,
        "command_v_stddev_mps": v_stdev, "command_steer_stddev_rad": steer_stdev,
        "command_delay_mean_wall_s": statistics.mean(ages),
        "command_delay_max_wall_s": max(ages),
        "max_abs_filtered_steering_rad": max((abs(r[2]) for r in probe.filtered), default=0.),
    }
    at_rest = abs(probe.odom[4]) < .013
    if case == "direct_control":
        accepted = contacts > 0 and final[1] > .65 and gap < .05
    else:
        accepted = contacts == 0 and gap >= .24 and "filtered" in during and final[1] > .24
    if case == "fixed_delay":
        accepted = accepted and .179 <= metrics["command_delay_mean_wall_s"] < .23
    elif case == "packet_loss":
        accepted = accepted and burst > 5 and dropped > 15 and "nominal_timeout" in during
    elif case == "noise":
        accepted = accepted and .014 < v_stdev < .028 and .015 < steer_stdev < .034
    elif case == "lateral_wrench":
        accepted = accepted and .015 < max_y < .35
    metrics["pass"] = at_rest and accepted
    (folder / "metrics.json").write_text(json.dumps(metrics, indent=2))
    return metrics


def run(folder, case, config):
    folder.mkdir()
    (folder / "tmp").mkdir()
    partition = "stage6_" + uuid4().hex
    os.environ.update(ROS_DOMAIN_ID=str(153 + uuid4().int % 20), ROS_LOCALHOST_ONLY="1",
                      ROS_LOG_DIR=str(folder/"ros"), TMPDIR=str(folder/"tmp"),
                      IGN_PARTITION=partition, GZ_PARTITION=partition)
    env = dict(os.environ)
    filtered = case != "direct_control"
    rclpy.init()
    probe = ExperimentProbe(filtered)
    try:
        with ExitStack() as stack:
            for name, topic in [("world", "/world/flat_test/dynamic_pose/info")] + [
                (f"contacts_{part}", f"/stage_1/contact/{part}")
                for part in ("front_frame", "front_left", "front_right")
            ]:
                start(stack, env, folder / f"{name}.jsonl",
                      ["ign", "topic", "-e", "--json-output", "-t", topic])
            arg = "safety_config" if filtered else "fixture_config"
            launch = start(stack, env, folder / "launch.log",
                           ["ros2", "launch", "ackermann_sim", "sim.launch.py",
                            f"partition:={partition}", f"sim_log_dir:={folder}", f"{arg}:={config}",
                            f"wrench_test:={str(case == 'lateral_wrench').lower()}"])
            probe.spin_until(lambda: launch.poll() is not None or probe.ready(filtered), 27)
            if launch.poll() is not None:
                raise RuntimeError("Trial launch failed")
            began, events = send_trial(probe, folder, env, case)
            end = probe.clock
            probe.spin_until(lambda: probe.clock >= end + 2.8 and abs(probe.odom[4]) < .013, 10)
        return evaluate(folder, case, probe, began, events)
    finally:
        probe.write(folder)
        (folder / "cbf_states.json").write_text(json.dumps(probe.cbf_states, indent=2))
        with (folder / "filtered_commands.csv").open("x", newline="") as f:
            log = csv.writer(f)
            log.writerow(("sim_s", "speed_mps", "steering_rad"))
            log.writerows(probe.filtered)
        probe.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES)
    args = parser.parse_args()
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    root = WS / "results" / f"stage6_{stamp}_{uuid4().hex[:8]}"
    root.mkdir()
    config = root / "static_fixture.yaml"
    source = WS / "src/ackermann_safety/config/front_obstacle.yaml"
    config.write_bytes(source.read_bytes())
    print(root, flush=True)
    report = {}
    for case in [args.case] if args.case else CASES:
        report[case] = run(root / case, case, config)
        print(f"{case}: {'PASS' if report[case]['pass'] else 'FAIL'}", flush=True)
    if all(name in report for name in CASES[:3]):
        clearances = [report[name]["minimum_conservative_clearance_m"] for name in CASES[:3]]
        report["repeatability"] = {
            "mean_clearance_m": statistics.mean(clearances),
            "stddev_clearance_m": statistics.pstdev(clearances),
            "clearance_range_m": max(clearances) - min(clearances),
            "pass": max(clearances) - min(clearances) < .015,
        }
    (root / "summary.json").write_text(json.dumps(report, indent=2))
    return 0 if all(metrics["pass"] for metrics in report.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())

