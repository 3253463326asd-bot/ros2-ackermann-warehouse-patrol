#!/usr/bin/env python3
"""Record and assess independent Fortress headless runs on the flat test world."""

import argparse
import csv
import errno
import json
import math
import os
import re
import signal
import statistics
import subprocess
import time
import uuid
from contextlib import ExitStack
from datetime import datetime, timezone
from pathlib import Path


WS = Path(__file__).resolve().parents[1]
MODELS = WS / "src/ackermann_description/models"
MODEL = MODELS / "inspection_vehicle/model.sdf"
WORLD = WS / "src/ackermann_description/worlds/flat_test.sdf"
RESULTS = WS / "results"
WHEELS = ("front_left", "front_right", "rear_left", "rear_right")
POSITIONS = ("front_left_steering", "front_right_steering")
DRIVES = ("rear_left_wheel", "rear_right_wheel")
JOINTS = (*POSITIONS, *(f"{wheel}_wheel" for wheel in WHEELS))
BODY = ("rear_frame", "central_body", "front_frame")
TOPICS = {
    "pose": "/world/flat_test/dynamic_pose/info",
    "stats": "/world/flat_test/stats",
    "joints": "/stage_1/joints",
    **{name: f"/stage_1/contact/{name}" for name in (*WHEELS, *BODY)},
}
CONTROL = "/world/flat_test/control"
RADIUS = 0.164
HALF_WIDTH = 0.071
DEG = math.pi / 180


def execute(output, env, *args, timeout=8):
    result = subprocess.run(args, env=env, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True, timeout=timeout)
    with output.open("a", encoding="utf-8") as log:
        log.write(f"$ {' '.join(args)}\n{result.stdout}")
    result.check_returncode()
    return result.stdout


def recorded(path):
    with path.open(encoding="utf-8") as source:
        return [json.loads(line) for line in source if line.strip() and line.endswith("\n")]


def seconds(stamp):
    return int(stamp.get("sec", 0)) + int(stamp.get("nsec", 0)) * 1e-9


def timestamp(message):
    return seconds(message["header"]["stamp"])


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)


def start(stack, path, env, *args):
    output = stack.enter_context(path.open("xb"))
    error = stack.enter_context(path.with_suffix(".stderr").open("xb"))
    process = subprocess.Popen(args, stdout=output, stderr=error, env=env,
                               cwd=path.parent, start_new_session=True)
    stack.callback(stop, process)
    return process


def step(folder, env, target, count):
    result = execute(folder / "commands.log", env, "ign", "service", "-s", CONTROL,
                     "--reqtype", "ignition.msgs.WorldControl", "--reptype",
                     "ignition.msgs.Boolean", "--timeout", "3000", "--req",
                     f"pause: true multi_step: {count}")
    if "data: true" not in result:
        raise RuntimeError(f"Fortress did not accept {count} steps")
    deadline = time.monotonic() + max(10, 2 * count / 1000)
    while time.monotonic() < deadline:
        try:
            messages = recorded(folder / "stats.jsonl")
        except OSError as error:
            # DrvFS can report ENODATA while the echo process is appending.
            if error.errno != errno.ENODATA:
                raise
            time.sleep(0.1)
            continue
        if messages and seconds(messages[-1].get("simTime", {})) >= target - 0.0005:
            return
        time.sleep(0.1)
    raise RuntimeError(f"Simulation failed to reach {target:.3f} s")


def command(folder, env, targets):
    for name, value in targets.items():
        execute(folder / "commands.log", env, "ign", "topic", "-t",
                f"/stage_1/command/{name}", "-m", "ignition.msgs.Double",
                "-p", f"data: {value:.9f}")


def quaternion(pose):
    value = pose["orientation"]
    return tuple(value.get(key, 0.0) for key in "xyzw")


def euler(pose):
    x, y, z, w = quaternion(pose)
    roll = math.atan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w*y - z*x))))
    yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    return roll, pitch, yaw


def vertical_projection(q, direction):
    x, y, z, w = q
    return sum(a*b for a, b in zip((2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)),
                                    direction))


def pose_row(msg):
    poses = {pose["name"]: pose for pose in msg["pose"]}
    model = poses["inspection_vehicle"]
    position = model.get("position", {})
    x, y, z = (position.get(k, 0.0) for k in "xyz")
    parent_q = quaternion(model)
    row = [timestamp(msg), x, y, z, *euler(model)]
    for wheel in WHEELS:
        pose = poses[f"{wheel}_wheel"]
        offset = pose.get("position", {})
        center_z = z + vertical_projection(parent_q, (offset.get(k, 0.0) for k in "xyz"))
        qx, qy, qz, qw = quaternion(pose)
        axis = (2*(qx*qy-qz*qw), 1-2*(qx*qx+qz*qz), 2*(qy*qz+qx*qw))
        slope = min(1.0, abs(vertical_projection(parent_q, axis)))
        bottom = center_z - RADIUS * math.sqrt(1 - slope*slope) - HALF_WIDTH * slope
        row.append(bottom)
    return row


def rows(folder):
    poses = [pose_row(msg) for msg in recorded(folder / "pose.jsonl")]
    states = []
    for message in recorded(folder / "joints.jsonl"):
        fields = {joint["name"]: joint["axis1"] for joint in message["joint"]}
        states.append([timestamp(message),
                       *(fields[f"{joint}_joint"].get(field, 0.0)
                         for joint in JOINTS for field in ("position", "velocity"))])
    # While paused, Fortress can re-publish a trace sample with the same sim time.
    # Keep one sample per time in the derived CSV and acceptance metrics.
    poses = list({row[0]: row for row in poses}.values())
    states = list({row[0]: row for row in states}.values())
    for name, data, header in (
        ("pose", poses, ("sim_s", "x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad",
                         *(f"{wheel}_bottom_m" for wheel in WHEELS))),
        ("joints", states, ("sim_s", *(f"{joint}_{field}" for joint in JOINTS
                                      for field in ("rad", "rad_s")))),
    ):
        with (folder / f"{name}.csv").open("x", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(header)
            writer.writerows(data)
    return poses, states


def angle_diff(end, start):
    return math.atan2(math.sin(end-start), math.cos(end-start))


def sample_window(data, begin, end):
    window = [row for row in data if begin <= row[0] <= end + 1e-8]
    if len(window) < 5 or window[0][0] > begin + 0.15 or window[-1][0] < end - 0.15:
        raise RuntimeError(f"Telemetry missing from the {begin}–{end} s window")
    return window


def jvalue(row, name, velocity=False):
    return row[1 + 2*JOINTS.index(name) + int(velocity)]


def assess_static(folder, poses, joints):
    pose = sample_window(poses, 2, 12)
    joint = sample_window(joints, 2, 12)
    first = pose[0]
    starts = [pose[0][i] for i in range(1, 7)]
    max_gap = {}
    for wheel in WHEELS:
        times = []
        for msg in recorded(folder / f"{wheel}.jsonl"):
            t = timestamp(msg)
            if 2 <= t <= 12 and any(
                {entry["collision1"]["name"], entry["collision2"]["name"]} ==
                {f"inspection_vehicle::{wheel}_wheel::tire", "ground::ground_link::surface"}
                for entry in msg.get("contact", ())
            ):
                times.append(t)
        marks = [2, *times, 12]
        max_gap[wheel] = max(b-a for a, b in zip(marks, marks[1:]))
    body_contacts = {
        name: len(recorded(folder / f"{name}.jsonl")) for name in BODY
    }
    metrics = {
        "pose_samples": len(pose),
        "joint_samples": len(joint),
        "steady_initial_pose_xyz_rpy": starts,
        "horizontal_drift_m": max(math.hypot(p[1]-first[1], p[2]-first[2]) for p in pose),
        "height_drift_m": max(abs(p[3]-first[3]) for p in pose),
        "max_tilt_rad": max(max(abs(p[4]), abs(p[5])) for p in pose),
        "yaw_drift_rad": max(abs(angle_diff(p[6], first[6])) for p in pose),
        "max_joint_speed_rad_s": max(abs(jvalue(j, name, True)) for j in joint for name in JOINTS),
        "max_body_linear_speed_m_s": max(
            math.dist(a[1:4], b[1:4]) / (b[0]-a[0])
            for a, b in zip(pose, pose[1:]) if b[0] > a[0]),
        "max_body_axis_angular_speed_rad_s": max(
            max(abs(angle_diff(b[i], a[i])) for i in range(4, 7)) / (b[0]-a[0])
            for a, b in zip(pose, pose[1:]) if b[0] > a[0]),
        "max_tire_penetration_m": max(0.0, -min(value for p in pose for value in p[7:])),
        "max_wheel_contact_gaps_s": max_gap,
        "body_contact_messages": body_contacts,
    }
    metrics["pass"] = (
        metrics["horizontal_drift_m"] <= 0.005 and metrics["height_drift_m"] <= 0.002
        and metrics["max_tilt_rad"] <= 0.5*DEG and metrics["yaw_drift_rad"] <= 0.5*DEG
        and metrics["max_joint_speed_rad_s"] <= 0.02
        and metrics["max_body_linear_speed_m_s"] <= 0.01
        and metrics["max_body_axis_angular_speed_rad_s"] <= 0.02
        and metrics["max_tire_penetration_m"] <= 0.002
        and all(gap <= 0.25 for gap in max_gap.values())
        and not any(body_contacts.values())
    )
    return metrics


def motion_targets(case):
    k = {"straight": 0.0, "left": 0.55, "right": -0.55}[case]
    left_ratio, right_ratio = 1 - 0.2925*k, 1 + 0.2925*k
    steering = dict(zip(POSITIONS, (math.atan2(0.65*k, left_ratio),
                                    math.atan2(0.65*k, right_ratio))))
    drive = dict(zip(DRIVES, (0.2*left_ratio/RADIUS, 0.2*right_ratio/RADIUS)))
    return steering, drive


def assess_motion(case, poses, joints, steering, drive):
    before = sample_window(poses, 2.5, 3.5)[-1]
    after = sample_window(poses, 5.4, 6.5)[-1]
    moving = sample_window(joints, 5.4, 6.5)
    stopped = sample_window(joints, 9.0, 9.5)
    angles = {name: statistics.median(jvalue(j, name) for j in moving) for name in POSITIONS}
    speeds = {name: statistics.median(jvalue(j, name, True) for j in moving)
              for name in DRIVES}
    coast = {wheel: statistics.median(jvalue(j, f"{wheel}_wheel", True) for j in moving)
             for wheel in WHEELS[:2]}
    xm, ym = after[1]-before[1], after[2]-before[2]
    yaw = angle_diff(after[6], before[6])
    stop_speed = max(abs(jvalue(j, name, True)) for j in stopped for name in DRIVES)
    if case == "straight":
        direction_ok = xm >= 0.35 and abs(ym) <= 0.03 and abs(yaw) <= 3*DEG
    else:
        sign = 1 if case == "left" else -1
        direction_ok = (
            xm >= 0.25 and sign*yaw >= 0.15 and sign*ym >= 0.02
            and angles[POSITIONS[0]] - angles[POSITIONS[1]] >= 0.025
            and sign*(speeds[DRIVES[1]] - speeds[DRIVES[0]]) >= 0.15
        )
    tracking_ok = (all(abs(angles[key]-steering[key]) <= 0.08 for key in POSITIONS)
                   and all(abs(speeds[key]-drive[key]) <= 0.25 for key in DRIVES))
    return {
        "world_dx_m": xm, "world_dy_m": ym, "delta_yaw_rad": yaw,
        "steering_targets_rad": steering, "steering_medians_rad": angles,
        "rear_targets_rad_s": drive, "rear_medians_rad_s": speeds,
        "unpowered_front_medians_rad_s": coast, "max_final_rear_speed_rad_s": stop_speed,
        "pass": (direction_ok and tracking_ok and stop_speed <= 0.05
                 and all(value > 0.4 for value in coast.values())),
    }


def run_case(folder, case):
    folder.mkdir()
    env = os.environ.copy()
    partition = f"stage1_{uuid.uuid4().hex}"
    env.update(IGN_PARTITION=partition, GZ_PARTITION=partition,
               IGN_HOMEDIR=str(folder), GZ_HOMEDIR=str(folder),
               SDF_PATH=str(MODELS), IGN_GAZEBO_RESOURCE_PATH=str(MODELS))
    with ExitStack() as stack:
        server = start(stack, folder / "server.log", env, "ign", "gazebo", "-s", "-v", "4",
                       "--physics-engine", "ignition-physics-dartsim-plugin", str(WORLD))
        for name, topic in TOPICS.items():
            start(stack, folder / f"{name}.jsonl", env, "ign", "topic", "-e",
                  "--json-output", "-t", topic)
        log = folder / "commands.log"
        published = set()
        for _ in range(20):
            if server.poll() is not None:
                raise RuntimeError("Fortress server exited during setup")
            published = set(execute(log, env, "ign", "topic", "-l").splitlines())
            if set(TOPICS.values()) <= published:
                break
            time.sleep(0.25)
        if not set(TOPICS.values()) <= published:
            raise RuntimeError(f"Missing topics: {set(TOPICS.values()) - published}")
        # Transport 11 lists publishers only. Use plugin logs and actual
        # joint feedback to check the command configuration and delivery.
        if case == "static":
            step(folder, env, 12.0, 12005)
        else:
            step(folder, env, 2.0, 2000)
            steering, drive = motion_targets(case)
            command(folder, env, steering)
            step(folder, env, 3.5, 1500)
            command(folder, env, drive)
            step(folder, env, 6.5, 3000)
            command(folder, env, dict.fromkeys(DRIVES, 0.0))
            step(folder, env, 9.5, 3005)
        time.sleep(0.15)
    console = re.sub(r"\x1b\[[0-9;]*m", "", (folder / "server.log").read_text())
    if "[Err]" in console:
        raise RuntimeError(f"Fortress emitted errors in {folder / 'server.log'}")
    expected_systems = {"Physics": 1, "Contact": 1, "SceneBroadcaster": 1,
                        "JointController": 2, "JointPositionController": 2,
                        "JointStatePublisher": 1}
    for name, count in expected_systems.items():
        if console.count(f"Loaded system [ignition::gazebo::systems::{name}]") != count:
            raise RuntimeError(f"Unexpected loaded instance count for {name}")
    for name in (*POSITIONS, *DRIVES):
        if f"/stage_1/command/{name}" not in console:
            raise RuntimeError(f"Command topic not configured for {name}")
    poses, joints = rows(folder)
    metrics = (assess_static(folder, poses, joints) if case == "static"
               else assess_motion(case, poses, joints, steering, drive))
    metrics["first_pose_sample"] = poses[0]
    metrics["first_joint_state_sample"] = joints[0]
    (folder / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")
    print(f"{folder.name}: {'PASS' if metrics['pass'] else 'FAIL'}", flush=True)
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=("static", "straight", "left", "right"),
                        help="Run one diagnostic case instead of the full acceptance sequence")
    args = parser.parse_args()
    version = subprocess.check_output(["ign", "gazebo", "--version"], text=True)
    if not re.search(r"\b6\.18\.0\b", version):
        raise RuntimeError(f"Expected Fortress 6.18.0, got {version.strip()}")
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    root = RESULTS / f"stage1_{stamp}_{uuid.uuid4().hex[:8]}"
    root.mkdir()
    evidence = root / "inputs"
    evidence.mkdir()
    for path in (MODEL, MODEL.with_name("model.config"), WORLD, Path(__file__)):
        (evidence / path.name).write_bytes(path.read_bytes())
    print(root, flush=True)
    env = dict(os.environ, SDF_PATH=str(MODELS), IGN_GAZEBO_RESOURCE_PATH=str(MODELS),
               IGN_HOMEDIR=str(root), GZ_HOMEDIR=str(root))
    log = root / "preflight.log"
    for path in (MODEL, WORLD):
        output = execute(log, env, "ign", "sdf", "-k", str(path))
        if "Valid." not in output:
            raise RuntimeError(f"SDF validation was unsuccessful for {path}")
    execute(log, env, "ign", "sdf", "--inertial-stats", str(MODEL))
    cases = [args.case] if args.case else ["static"] * 3 + ["straight", "left", "right"]
    summary = {}
    for number, case in enumerate(cases, 1):
        if case != "static" and not args.case:
            static_runs = [m for name, m in summary.items() if name.endswith("_static")]
            if len(static_runs) != 3 or not all(m["pass"] for m in static_runs):
                break
        name = f"{number:02d}_{case}"
        summary[name] = run_case(root / name, case)
    static = [m["steady_initial_pose_xyz_rpy"] for name, m in summary.items()
              if name.endswith("_static")]
    repeatable = None
    if len(static) == 3:
        repeatable = all(
            math.dist(a[:2], b[:2]) <= 0.005 and abs(a[2]-b[2]) <= 0.002
            and all(abs(angle_diff(a[i], b[i])) <= 0.5*DEG for i in range(3, 6))
            for a in static for b in static
        )
    passed = (len(summary) == len(cases) and all(m["pass"] for m in summary.values())
              and (args.case is not None or repeatable))
    (root / "summary.json").write_text(json.dumps({
        "pass": passed, "repeatability_pass": repeatable, "cases": summary,
    }, indent=2) + "\n")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
