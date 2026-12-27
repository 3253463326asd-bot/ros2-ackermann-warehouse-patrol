"""Static geometry, sensor and route-change regression checks. Run after sourcing ROS."""
from itertools import combinations
import json
import math
from pathlib import Path
import types
import unittest

import numpy as np
from ackermann_perception.tracking import SurfaceTracker
from patrol import Patrol, WS


def distance(px,py,box):
    cx,cy,_ = box['center']
    w,h,_ = box['size']
    return math.hypot(max(0.,abs(px-cx)-w/2),max(0.,abs(py-cy)-h/2))


class LayoutTest(unittest.TestCase):
    def setUp(self):
        self.layout = json.loads((WS/'maps/warehouse.json').read_text())

    def test_install(self):
        for ext in ('json','pgm','yaml'):
            rel = Path('maps')/('warehouse.'+ext)
            self.assertEqual((WS/rel).read_bytes(),
                (WS/'install/ros_stage3/share/ackermann_perception'/rel).read_bytes())

    def test_warehouse_floor(self):
        from xml.etree import ElementTree as ET
        from ackermann_perception.scene import warehouse_floor
        world = ET.parse(WS/'src/ackermann_description/worlds/flat_test.sdf').find('world')
        ground = world.find("model[@name='ground']/link")
        collision = ET.tostring(ground.find("collision"))
        warehouse_floor(world, ground, self.layout)
        self.assertEqual(world.findtext("scene/grid"), "false")
        self.assertEqual(ET.tostring(ground.find("collision")), collision)
        floor = ground.find("visual[@name='surface_visual']")
        self.assertEqual(floor.findtext("geometry/plane/size"), "20 15")
        self.assertEqual(list(map(float, floor.findtext("pose").split()))[:2], [5, 4.5])
        for axis, coordinates, length in ((0, range(-4, 15), 15), (1, range(-2, 12), 20)):
            lines = [v for v in ground.findall("visual")
                     if v.get("name").startswith("grid_" + "xy"[axis])]
            centres = [list(map(float, v.findtext("pose").split())) for v in lines]
            self.assertEqual([p[axis] for p in centres], list(coordinates))
            for line, centre in zip(lines, centres):
                size = list(map(float, line.findtext("geometry/box/size").split()))
                self.assertEqual(size[1-axis], length)
                self.assertEqual(centre[1-axis], [4.5, 5][axis])

    def test_storage(self):
        for a,b in combinations(self.layout['boxes'],2):
            if a['name'].startswith('wall') and b['name'].startswith('wall'):
                continue
            overlap = all(abs(a['center'][i]-b['center'][i])<(a['size'][i]+b['size'][i])/2
                          for i in (0,1))
            self.assertFalse(overlap,(a['name'],b['name']))

    def test_stations(self):
        for name,x,y,heading in self.layout['stations']:
            p = x+.325*math.cos(heading),y+.325*math.sin(heading)
            for b in self.layout['boxes']:
                self.assertGreater(distance(*p,b),.89,(name,b['name']))

    def test_actor_corridors(self):
        for a in self.layout['actors']:
            for u in np.linspace(0.,1.,101):
                x,y = [(1-u)*p+u*q for p,q in zip(a['center'],a['end'])]
                for b in self.layout['boxes']:
                    self.assertGreater(distance(x,y,b),a['radius'],(a['name'],b['name']))


class TrackingTest(unittest.TestCase):
    def test_ego_motion(self):
        tracker = SurfaceTracker()
        def observe(global_x,robot_x,t):
            group = [(global_x-robot_x-.30,y*.03) for y in range(-6,7)]
            return tracker.update([group],(robot_x,0.,0.),t,.30)
        observe(1.8,0.,0.)
        for _,x,_,vx,vy in observe(1.8,.018,.1):
            self.assertAlmostEqual(x,1.8)
            self.assertEqual((vx,vy),(0.,0.))
        self.assertTrue(all(sample[3]<-.2 for sample in observe(1.75,.036,.2)))
        self.assertTrue(all(sample[3]==0. for sample in observe(1.74,.04,.7)))

    def test_new_blockage(self):
        ns = types.SimpleNamespace
        profile = ns(origin=ns(position=ns(x=-5,y=-3)),width=400,height=300,resolution=.05)
        scan = ns(angle_increment=.01,angle_min=-.05,ranges=[2.]*11,range_min=.05)
        node = ns(data={'map':profile,'scan':scan},pose=(0.,0.,0.),
                  occupancy=np.zeros((300,400),dtype=np.int8),
                  path=[(i*.1,0.) for i in range(40)])
        self.assertTrue(Patrol.path_blocked(node))
        node.occupancy[57:64,145:149]=100
        self.assertFalse(Patrol.path_blocked(node))
        node.occupancy.fill(0)
        scan.ranges = [2.]+[math.inf]*10
        self.assertFalse(Patrol.path_blocked(node))


class DetourTest(unittest.TestCase):
    def scan(self,radius,theta):
        ranges = []
        # A synthetic beam intersects a circular cross section at the nearer root.
        dx = 9.83+.30*math.cos(theta)-5.5
        dy = 8.96+.30*math.sin(theta)-9.
        for i in range(481):
            angle = theta-math.pi+i*math.pi/240
            proj = -dx*math.cos(angle)-dy*math.sin(angle)
            det = proj**2-dx*dx-dy*dy+radius**2
            ranges.append(round(proj-math.sqrt(det),2) if det>=0 and proj>0 else math.inf)
        return types.SimpleNamespace(angle_min=-math.pi,angle_increment=math.pi/240,
                                     range_min=.05,ranges=ranges)

    def test_circle_both_sides(self):
        from detour import broad_obstacle,candidates
        for theta in (2.983,-2.987,math.pi):
            obstacle = broad_obstacle(self.scan(.55,theta),(9.83,8.96,theta),(1.2,9.,math.pi))
            self.assertIsNotNone(obstacle)
            self.assertLess(math.dist(obstacle,(5.5,9.,.55)),.06)
            left,right = candidates(obstacle,math.pi)
            self.assertLess(left[1],7.4)
            self.assertGreater(right[1],10.6)

    def test_small_cart_and_wall(self):
        from detour import broad_obstacle
        scan = self.scan(.27,math.pi)
        pose,goal = (9.83,8.96,math.pi),(1.2,9.,math.pi)
        self.assertIsNone(broad_obstacle(scan,pose,goal))
        scan.ranges = [3./math.cos((i-240)*math.pi/240) if abs(i-240)<15 else math.inf
                       for i in range(481)]
        self.assertIsNone(broad_obstacle(scan,pose,goal))


if __name__=='__main__':
    unittest.main(verbosity=2)
