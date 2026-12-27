"""Warehouse patrol supervisor. Only simulation fixtures receive scripted motion."""
import csv
import json
import math
import os
from pathlib import Path
import sys
import time
from contextlib import ExitStack

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses, ComputePathThroughPoses
from geometry_msgs.msg import PoseStamped
from detour import broad_obstacle, candidates
from nav2_msgs.srv import ClearEntireCostmap
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry, OccupancyGrid, Path as Plan
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import String, Bool, Float64
from tf2_msgs.msg import TFMessage
from ackermann_interfaces.msg import Drive, SurfaceScan
from validate_stage_3 import WS, JOINTS, secs, wrapped, start


class Patrol(Node):
    def __init__(self, folder, stack, launch):
        super().__init__('patrol')
        self.folder, self.stack, self.launch = folder, stack, launch
        self.scene = json.loads((WS/'maps/warehouse.json').read_text())
        with (folder/'layout.json').open('x') as archive:
            json.dump(self.scene,archive,indent=2)
        self.route = self.scene['stations']
        self.costmaps = {}
        for key in ('global_costmap','local_costmap'):
            self.costmaps[key] = self.create_client(ClearEntireCostmap, f'/{key}/clear_entirely_{key}')
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                 lambda m: self.save('grid',m),qos_profile_sensor_data)
        self.events = stack.enter_context((folder/'events.jsonl').open('x', buffering=1))
        self.plans = stack.enter_context((folder/'plans.jsonl').open('x', buffering=1))
        self.csv = csv.writer(stack.enter_context((folder/'drive.csv').open('x', buffering=1)))
        self.csv.writerow('t,leg,mode,x,y,yaw,request,filtered,speed,steer,gap,cbf,gate,chassis,tracks'.split(','))
        self.data, self.when, self.movers = {}, {}, {}
        self.mode, self.command, self.leg = 'CHECK', '', 0
        self.pose = (0., 0., 0.)
        self.t = self.last = self.last_print = 0.
        self.permit = self.create_publisher(Bool, '/patrol/permit', 1)
        self.state = self.create_publisher(String, '/patrol/state', 2)
        self.via_client = ActionClient(self,NavigateThroughPoses,'/navigate_through_poses')
        self.preview = ActionClient(self,ComputePathThroughPoses,'/compute_path_through_poses')
        self.hold = False
        self.recovery_leg = None
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.create_subscription(String, '/patrol/control', self.control, 5)
        self.create_subscription(TFMessage, '/tf', self.tf, qos_profile_sensor_data)
        self.create_subscription(Plan, '/plan', self.plan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.map_received,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for kind, topic in [(Drive,'drive_feedback'), (Drive,'perception/drive_requested'),
                (Drive,'cbf/filtered_drive'), (Odometry,'odom'), (LaserScan,'scan'),
                (Imu,'imu/data'), (JointState,'joint_states'), (String,'cbf/status'),
                (String,'perception/status'), (String,'chassis_status'),
                (Float64,'cbf/guard_gap'), (SurfaceScan,'obstacles/surfaces')]:
            self.create_subscription(kind, '/'+topic, lambda m, k=topic: self.save(k,m),
                                     qos_profile_sensor_data)

    def map_received(self, msg):
        import numpy as np
        self.occupancy = np.asarray(msg.data).reshape((msg.info.height,msg.info.width))
        self.save('map',msg.info)

    def save(self, key, msg):
        self.data[key] = msg
        self.when[key] = time.monotonic()
        if key == 'odom':
            self.t = secs(msg.header.stamp)
            if 'tf' in self.data:
                tr = self.data['tf']
                yaw = 2*math.atan2(tr.rotation.z, tr.rotation.w)
                c, s = math.cos(yaw), math.sin(yaw)
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                self.pose = (tr.translation.x+c*p.x-s*p.y, tr.translation.y+s*p.x+c*p.y,
                             wrapped(yaw+2*math.atan2(q.z,q.w)))

    def tf(self, msg):
        for tr in msg.transforms:
            if (tr.header.frame_id, tr.child_frame_id) == ('map','odom'):
                self.save('tf', tr.transform)

    def plan(self, msg):
        xy = [[round(p.pose.position.x,3),round(p.pose.position.y,3)] for p in msg.poses]
        if xy:
            self.path = xy
            print(json.dumps([self.t,self.leg,xy]),file=self.plans)

    def control(self, msg):
        if msg.data=='resume' and self.mode!='PAUSED':
            return
        if msg.data in ('pause','resume','cancel','home') and self.command != 'cancel':
            self.command = msg.data

    def event(self, mode, detail=''):
        self.mode = mode
        if mode in ('DOCKED','FAILED','CANCELED'):
            self.last = 0.
            self.permit.publish(Bool(data=False))
        rec = dict(t=self.t, goal=self.route[self.leg][0], mode=mode, pose=self.pose, detail=detail)
        print(json.dumps(rec),file=self.events)
        print(rec,flush=True)
        if mode in ('DOCKED','FAILED','CANCELED'):
            self.state.publish(String(data=json.dumps([self.t,self.leg,mode,*self.pose,0.,0.,
                self.data.get('drive_feedback',Drive()).speed_mps,
                self.data.get('drive_feedback',Drive()).steering_rad,'','–','–','–',0])))

    def missing(self):
        return [key for key in ('tf','odom','drive_feedback','imu/data','scan','joint_states',
                'obstacles/surfaces','chassis_status','perception/status','cbf/status','cbf/filtered_drive')
                if time.monotonic()-self.when.get(key,0) > .85]

    def ready(self):
        d = self.data
        if self.missing() or 'map' not in d or not self.client.server_is_ready():
            return False
        j = d['joint_states']
        return (d['map'].width == 400 and d['map'].height == 300
                and set(JOINTS).issubset(j.name) and max(map(abs,j.velocity),default=0.) < .1
                and math.hypot(*self.pose[:2]) < .2 and abs(self.pose[2]) < .16
                and abs(d['drive_feedback'].speed_mps) < .01
                and abs(d['odom'].twist.twist.angular.z) < .02
                and len(d['obstacles/surfaces'].x) > 0 and d['cbf/status'].data in ('filtered','nominal'))

    def spin(self):
        rclpy.spin_once(self,timeout_sec=.02)
        if self.launch and self.launch.poll() is not None:
            raise RuntimeError('Navigation launch exited')
        now = time.monotonic()
        if now-self.last < .08:
            return
        self.last = now
        missing = self.missing()
        self.permit.publish(Bool(data=self.mode=='DRIVE' and not self.hold and not missing and not self.command))
        if missing:
            if self.mode != 'CHECK' and any(now-self.when.get(k,0)>2 for k in missing):
                raise RuntimeError('Telemetry lost: '+str(missing))
            return
        d = self.data
        fb, points = d['drive_feedback'], d['obstacles/surfaces']
        row = [self.t,self.leg,self.mode,*self.pose,d.get('perception/drive_requested',Drive()).speed_mps,
               d['cbf/filtered_drive'].speed_mps,fb.speed_mps,fb.steering_rad,
               d['cbf/guard_gap'].data if now-self.when.get('cbf/guard_gap',0)<.25 else '',
               d['cbf/status'].data,d['perception/status'].data,d['chassis_status'].data,
               sum(math.hypot(x,y)>.1 for x,y in zip(points.vx,points.vy))]
        self.csv.writerow(row)
        self.state.publish(String(data=json.dumps(row)))
        if self.t-self.last_print > 5:
            print([round(x,3) if isinstance(x,float) else x for x in row],flush=True)
            self.last_print = self.t
        for name, process in self.movers.items():
            if process.poll() not in (None,0):
                raise RuntimeError('Fixture update failed: '+name)

    def wait(self, predicate, timeout):
        end = time.monotonic()+timeout
        while not predicate():
            if time.monotonic()>end:
                raise RuntimeError(f'Timeout in {self.mode}, missing={self.missing()}, topics={list(self.data)}')
            self.spin()

    def actors(self, elapsed):
        for a in self.scene['actors']:
            name = a['name']
            if a['leg']!=self.leg or name in self.movers or elapsed<a['delay']:
                continue
            if 'trigger_y' in a and self.pose[1]<a['trigger_y']:
                continue
            args = [*a['center'][:2],a['end'][1],a['duration'],name,a['end'][0]]
            self.movers[name] = start(self.stack,os.environ,self.folder/(name+'.log'),
                [str(WS/'install/ros_stage3/lib/ackermann_sim/move_crossing'),*map(str,args)])
            self.event('DRIVE', name)

    def stop_vehicle(self):
        self.permit.publish(Bool(data=False))
        until = self.t+.6
        self.wait(lambda: self.t>=until and abs(self.data['drive_feedback'].speed_mps)<.01,6)

    def path_blocked(self):
        # Compare future guard centers against observations, all in map.
        if len(self.path)<2:
            return False
        x,y,yaw = self.pose
        scan = self.data['scan']
        lx, ly = x+.30*math.cos(yaw), y+.30*math.sin(yaw)
        # Known shelf edges already constrain Smac. Only new occupied cells
        # count as a route change. The close-range CBF still uses every sector.
        info = self.data['map']
        grid = self.occupancy
        points = []
        for i,r in enumerate(scan.ranges):
            if scan.range_min < r < 5.0:
                a = yaw+scan.angle_min+i*scan.angle_increment
                ox,oy = lx+r*math.cos(a),ly+r*math.sin(a)
                col = int((ox-info.origin.position.x)/info.resolution)
                row = int((oy-info.origin.position.y)/info.resolution)
                if 4<=row<info.height-4 and 4<=col<info.width-4 and not grid[row-4:row+5,col-4:col+5].any():
                    points.append((ox,oy))
        start = min(range(len(self.path)),key=lambda i: math.dist(self.path[i],(x,y)))
        for i in range(start,len(self.path)-1,3):
            px,py = self.path[i]
            if math.hypot(px-x,py-y)>4.:
                break
            nx,ny = self.path[i+1]
            a = math.atan2(ny-py,nx-px)
            cx,cy = px+.325*math.cos(a),py+.325*math.sin(a)
            if sum((cx-ox)**2+(cy-oy)**2<.89**2 for ox,oy in points)>=4:
                return True
        return False

    def detour(self,goal,obstacle,heading):
        self.wait(self.preview.server_is_ready,4)
        self.wait(self.via_client.server_is_ready,4)
        for x,y,yaw in candidates(obstacle,heading):
            via = PoseStamped()
            via.header = goal.pose.header
            via.pose.position.x,via.pose.position.y = x,y
            via.pose.orientation.z,via.pose.orientation.w = math.sin(yaw/2),math.cos(yaw/2)
            request = ComputePathThroughPoses.Goal()
            request.planner_id = 'Ackermann'
            request.goals = [via,goal.pose]
            pending = self.preview.send_goal_async(request)
            self.wait(pending.done,5)
            if not pending.result().accepted:
                continue
            response = pending.result().get_result_async()
            self.wait(response.done,8)
            if response.result().status != GoalStatus.STATUS_SUCCEEDED:
                continue
            poses = response.result().result.path.poses
            if not poses:
                continue
            self.event('REQUEST',dict(circle=obstacle,via=[x,y],path_size=len(poses)))
            mission = NavigateThroughPoses.Goal()
            mission.poses = request.goals
            mission.behavior_tree = str(WS/'config/patrol_via.xml')
            return self.via_client.send_goal_async(mission)
        return None

    def navigate(self):
        name,x,y,yaw = self.route[self.leg]
        goal = NavigateToPose.Goal()
        goal.behavior_tree = str(WS/'install/ros_stage3/share/ackermann_navigation/config/static_detour.xml')
        self.path = []
        blocked, check = None, 0.
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.data['odom'].header.stamp
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x),float(y)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw/2),math.cos(yaw/2)
        self.event('REQUEST')
        self.hold = False
        obstacle = broad_obstacle(self.data['scan'],self.pose,(x,y,yaw)) if self.recovery_leg==self.leg else None
        if obstacle:
            future = self.detour(goal,obstacle,yaw)
            if not future:
                self.event('BRAKE','no viable detour')
                return 'retry'
        else:
            future = self.client.send_goal_async(goal)
        self.wait(future.done,5)
        handle = future.result()
        if not handle.accepted:
            return 'retry'
        result = handle.get_result_async()
        began = self.t
        self.event('DRIVE')
        while not result.done():
            self.spin()
            if self.command == 'resume':
                self.command = ''
            if self.t>check:
                check = self.t+.2
                wide = None if obstacle else broad_obstacle(self.data['scan'],self.pose,(x,y,yaw))
                if wide and not self.hold:
                    self.hold = True
                    self.event('DRIVE','holding for broad obstacle')
                blocked = (blocked or self.t) if self.hold or self.path_blocked() else None
            obstructed = blocked is not None and self.t-blocked>3.7
            if self.command or self.t-began>105. or obstructed:
                self.event('BRAKE', self.command or ('persistent_blockage' if obstructed else 'timeout'))
                self.permit.publish(Bool(data=False))
                cancel = handle.cancel_goal_async()
                self.wait(lambda: cancel.done() and result.done(),6)
                return self.command or 'retry'
            self.actors(self.t-began)
        status = result.result().status
        self.event('BRAKE', f'Nav2 status {status}')
        if status == GoalStatus.STATUS_SUCCEEDED and math.dist(self.pose[:2],(x,y))<.25 and abs(wrapped(yaw-self.pose[2]))<.40:
            return 'arrived'
        return 'retry'

    def refresh(self, retry):
        # Only while stopped. Allow static map and multiple fresh scans to repopulate.
        def snapshot(suffix):
            grid = self.data.get('grid')
            if grid:
                path = self.folder/f'cost_{self.leg}_{retry}_{suffix}.bin'
                with path.open('xb') as stream:
                    stream.write(grid.data.tobytes())
        snapshot('before')
        for client in self.costmaps.values():
            self.wait(client.service_is_ready,3)
            future = client.call_async(ClearEntireCostmap.Request())
            self.wait(future.done,3)
            future.result()
        until = self.t + 1.25
        self.wait(lambda: self.t>until and not self.missing(),8)
        snapshot('after')

    def run(self):
        self.event('CHECK')
        active = self.create_client(GetState, '/bt_navigator/get_state')
        self.wait(self.ready,55)
        self.wait(active.service_is_ready,10)
        deadline = time.monotonic()+15
        while time.monotonic()<deadline:
            future = active.call_async(GetState.Request())
            self.wait(future.done,3)
            if future.result().current_state.label == 'active':
                break
            self.spin()
        else:
            raise RuntimeError('Navigator did not activate')
        self.wait(self.ready,10)
        retries = 0
        while True:
            result = self.command or self.navigate()
            self.stop_vehicle()
            result = self.command or result
            if result == 'pause':
                self.event('PAUSED')
                self.command = ''
                self.wait(lambda: self.command in ('resume','cancel','home'),900)
                result = self.command
            self.command = ''
            if result == 'cancel':
                self.event('CANCELED')
                return False
            if result == 'home':
                self.leg = len(self.route)-1
                retries = 0
            if result == 'arrived':
                self.event('ARRIVED')
                if self.leg == len(self.route)-1:
                    self.event('DOCKED')
                    return True
                self.leg += 1
                retries = 0
            if result == 'retry':
                self.recovery_leg = self.leg
                retries += 1
                if retries > 2:
                    raise RuntimeError('Retry limit reached')
                self.event('RETRY',retries)
                until = self.t + 4.5
                self.wait(lambda: self.t>until or self.command,18)
                if not self.command:
                    self.refresh(retries)


def main(folder, attach):
    rclpy.init(args=[])
    with ExitStack() as stack:
        stack.callback(rclpy.try_shutdown)
        launch = None
        if not attach:
            launch = start(stack,os.environ,folder/'navigation.log',
                ['ros2','launch','ackermann_navigation','navigation.launch.py',
                 'partition:='+os.environ['IGN_PARTITION'], 'sim_log_dir:='+str(folder),'warehouse:=true'])
        start(stack,os.environ,folder/'world.jsonl',
              ['python3','-B',str(WS/'scripts/warehouse_truth.py')])
        node = Patrol(folder,stack,launch)
        stack.callback(node.destroy_node)
        try:
            return node.run()
        except Exception as error:
            node.event('FAILED',str(error))
            raise
        finally:
            if rclpy.ok():
                node.permit.publish(Bool(data=False))


if __name__=='__main__':
    sys.exit(0 if main(Path(sys.argv[1]).resolve(),'--attach' in sys.argv) else 1)
