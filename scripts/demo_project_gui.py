#!/usr/bin/env python3
"""Exercise dynamic stopping and Nav2 on the GUI-attached running instance."""
from contextlib import ExitStack
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from ackermann_interfaces.msg import Drive
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose

from validate_stage_3 import ground_truth, start, wrapped
from validate_stage_5_navigation import GOAL, NavigationProbe
from validate_stage_5_sensors import move_crossing


def service(name, request_type, request):
    return subprocess.check_output(
        ["ign", "service", "-s", "/world/flat_test/" + name, "--reqtype", request_type,
         "--reptype", "ignition.msgs.Boolean", "--timeout", "3000", "--req", request],
        timeout=6, text=True)


def add_goal_marker():
    x, y, _ = GOAL
    marker = (f'<sdf version="1.9"><model name="inspection_goal"><static>true</static>'
              f'<pose>{x} {y} 0.009 0 0 0</pose><link name="target"><visual name="disk">'
              '<geometry><cylinder><radius>0.15</radius><length>0.018</length></cylinder></geometry>'
              '<material><ambient>0.03 0.7 0.3 1</ambient><diffuse>0.03 0.7 0.3 1</diffuse>'
              '</material></visual></link></model></sdf>')
    return "data: true" in service("create", "ignition.msgs.EntityFactory", "sdf: " + json.dumps(marker))


def main():
    run = Path(sys.argv[1])
    env = dict(os.environ)
    rclpy.init()
    probe = NavigationProbe()
    try:
        with ExitStack() as stack:
            start(stack, env, run / "world.jsonl",
                  ["ign", "topic", "-e", "--json-output", "-t", "/world/flat_test/dynamic_pose/info"])
            probe.spin_until(lambda: probe.ready() and probe.map_shape is not None
                             and ("map", "odom") in probe.edges
                             and probe.action.server_is_ready(), 32)
            marker = add_goal_marker()
            print(f"[1/4] 感知和定位已就绪。LiDAR {len(probe.scan.ranges)} 束，"
                  f"IMU Z={probe.imu.linear_acceleration.z:.3f} m/s²，AMCL 已发布 map → odom。")
            print("[2/4] 5 秒后送出低速前进指令，随后圆柱横穿车道，实时扫描触发制动。")
            wait_until = time.monotonic() + 5
            probe.spin_until(lambda: time.monotonic() > wait_until, 7)
            drive = Drive(speed_mps=.20)
            probe.spin_until(lambda: probe.odom[1] > .15, 16, drive)
            with ThreadPoolExecutor(max_workers=1) as workers:
                obstacle = workers.submit(move_crossing, run, env)
                probe.spin_until(obstacle.done, 16, drive)
                obstacle.result()
            probe.spin_until(lambda: probe.perception_state == "obstacle_stop", 7, drive)
            probe.drive_for(2.8, .20, 0.)
            stop_speed = probe.odom[4]
            if abs(stop_speed) > .015 or probe.perception_state != "obstacle_stop":
                raise RuntimeError(f"Moving fixture did not cause the verified stop: {stop_speed}")
            print(f"      已停稳。持续前进指令下，实测速度 {stop_speed:.4f} m/s。")
            wait_until = time.monotonic() + 4
            probe.spin_until(lambda: time.monotonic() > wait_until, 6)

            move_crossing(run, env, 0., -1.72, 1.0, "crossing_clear.json")
            print("[3/4] 已清空车道。发送 Nav2 目标，规划和跟踪经感知门控、CBF 与底盘执行。")
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = probe.scan.header.stamp
            goal.pose.pose.position.x, goal.pose.pose.position.y, theta = GOAL
            goal.pose.pose.orientation.z = math.sin(theta/2)
            goal.pose.pose.orientation.w = math.cos(theta/2)
            pending = probe.action.send_goal_async(goal)
            probe.spin_until(pending.done, 10)
            handle = pending.result()
            if not handle.accepted:
                raise RuntimeError("Nav2 rejected demo target")
            complete = handle.get_result_async()
            probe.spin_until(complete.done, 65)
            status = complete.result().status
            end = probe.clock
            probe.spin_until(lambda: probe.clock > end + 2 and abs(probe.odom[4]) < .015, 12)
        final = ground_truth(run)[-1]
        position_error = math.dist(final[1:3], GOAL[:2])
        result = {"goal_m_rad": GOAL, "goal_marker_created": marker,
                  "dynamic_obstacle_stop_speed_mps": stop_speed, "nav2_status": status,
                  "final_world_xy_yaw": final[1:], "world_goal_error_m": position_error,
                  "world_heading_error_rad": abs(wrapped(final[3]-GOAL[2])),
                  "plans": len(probe.plans), "cbf_states": sorted(probe.cbf_states),
                  "final_measured_speed_mps": probe.odom[4]}
        passed = (status == GoalStatus.STATUS_SUCCEEDED and position_error < .25
                  and len(probe.plans) > 0 and "nominal" in probe.cbf_states)
        result["pass"] = passed
        (run / "demo_summary.json").write_text(json.dumps(result, indent=2))
        print(f"[4/4] Nav2 状态码 {status}，世界终点误差 {position_error:.3f} m。"
              f"结果 {'通过' if passed else '未通过'}，窗口保留。")
        return 0 if passed else 1
    finally:
        probe.write(run)
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

