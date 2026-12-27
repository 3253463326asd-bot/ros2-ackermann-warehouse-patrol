"""Fit a broad circular obstacle on a loaded aisle using the current laser scan."""
import math
import numpy as np


def broad_obstacle(scan,pose,goal):
    x,y,yaw = pose
    gx,gy,heading = goal
    c,s = math.cos(heading),math.sin(heading)
    groups = []
    current = []
    for i,r in enumerate(scan.ranges):
        if not scan.range_min<r<5.:
            if current:
                groups.append(current)
            current = []
            continue
        theta = yaw+scan.angle_min+i*scan.angle_increment
        point = x+.3*math.cos(yaw)+r*math.cos(theta),y+.3*math.sin(yaw)+r*math.sin(theta)
        if current and math.dist(current[-1],point)>.16:
            groups.append(current)
            current = []
        current.append(point)
    if current:
        groups.append(current)
    # Merge a return split by the scanner's bearing wrap.
    if len(groups)>1 and math.dist(groups[-1][-1],groups[0][0])<.16:
        groups[0] = groups.pop()+groups[0]
    for group in groups:
        if len(group)<12 or not .73<math.dist(group[0],group[-1])<1.5:
            continue
        xy = np.asarray(group)
        a = np.column_stack((2*xy,np.ones(len(group))))
        (px,py,k),_,rank,_ = np.linalg.lstsq(a,(xy*xy).sum(axis=1),rcond=None)
        radius = math.sqrt(max(0.,k+px*px+py*py))
        if rank!=3 or not .43<radius<.75:
            continue
        residual = np.linalg.norm(xy-[px,py],axis=1)-radius
        if np.max(abs(residual))>.045:
            continue
        lateral = (py-gy)*c-(px-gx)*s
        ahead = (px-x)*c+(py-y)*s
        remaining = (gx-px)*c+(gy-py)*s
        if abs(lateral)<1.32 and 2.1<ahead<4.9 and remaining>2.4:
            return float(px),float(py),float(radius)
    return None


def candidates(obstacle,heading):
    x,y,r = obstacle
    # Use the travel direction as a basis. Both sides are checked by Smac.
    offset = r+.89+.23
    for sign in (1,-1):
        yield (x-sign*offset*math.sin(heading),y+sign*offset*math.cos(heading),heading)
