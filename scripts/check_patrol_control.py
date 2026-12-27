"""Exercise the live ROS command interface in an isolated cold start."""
import json
import math
import os
from pathlib import Path
import sys
import time
from contextlib import ExitStack

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from validate_stage_3 import WS, start, ground_truth


def exercise(folder):
    with ExitStack() as stack:
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        node = Node('patrol_operator_test')
        stack.callback(node.destroy_node)
        publisher = node.create_publisher(String,'/patrol/control',5)
        records = []
        node.create_subscription(String,'/patrol/state',lambda msg: records.append(json.loads(msg.data)),5)
        mission = start(stack,os.environ,folder/'patrol.log',
                        ['python3','-B','-u',str(WS/'scripts/patrol.py'),str(folder)])
        def until(fn, timeout):
            end = time.monotonic()+timeout
            while not fn():
                if time.monotonic()>end or mission.poll() is not None:
                    raise RuntimeError('Command test interrupted')
                rclpy.spin_once(node,timeout_sec=.1)
        def command(action):
            print(action,records[-1],flush=True)
            publisher.publish(String(data=action))
        moving = lambda: records and records[-1][2]=='DRIVE' and records[-1][8]>.1
        until(moving,65)
        command('pause')
        until(lambda:records[-1][2]=='PAUSED',7)
        paused_at = records[-1][0]
        until(lambda:records[-1][0]>paused_at+1.2,6)
        resumed_at = records[-1][0]
        command('resume')
        until(moving,10)
        command('cancel')
        until(lambda: records[-1][2]=='CANCELED',8)
        if mission.wait(timeout=35)!=1:
            raise RuntimeError('Expected a canceled mission')
    events = [json.loads(r) for r in (folder/'events.jsonl').read_text().splitlines()]
    truth = ground_truth(folder)
    stopped = [r for r in truth if paused_at<=r[0]<=resumed_at]
    if len(stopped)<10:
        raise RuntimeError('No ground truth for pause')
    drift = max(math.dist(r[1:3],stopped[0][1:3]) for r in stopped)
    result = dict(paused_seconds=resumed_at-paused_at, pause_drift_m=drift,
                  final_mode=events[-1]['mode'],final_speed_mps=records[-1][8])
    result['passed'] = (events[-1]['mode']=='CANCELED' and drift<.02 and abs(records[-1][8])<.015)
    with (folder/'control_check.json').open('x') as f:
        json.dump(result,f,indent=2)
    print(result)
    return result['passed']


if __name__=='__main__':
    sys.exit(0 if exercise(Path(sys.argv[1])) else 1)
