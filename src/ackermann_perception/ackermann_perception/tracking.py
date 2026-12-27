"""Track compact returns in odom and retain the closest samples around the vehicle."""
import math


class SurfaceTracker:
    def __init__(self):
        self.previous = []
        self.time = None

    def update(self, groups, pose, stamp, mount_x):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        elapsed = 0. if self.time is None else stamp - self.time
        tracks, sectors = [], {}
        available = self.previous.copy()
        for group in groups:
            wx = [(x + (px + mount_x)*c - py*s, y + (px + mount_x)*s + py*c)
                  for px, py in group]
            vx = vy = 0.
            # Long shelf faces change visible length during turns. Never track their centroid.
            if len(wx) >= 5 and .10 < math.dist(wx[0], wx[-1]) < .72:
                center = tuple(sum(axis)/len(wx) for axis in zip(*wx))
                if available and .025 < elapsed < .24:
                    closest = min(available, key=lambda prev: math.dist(center, prev[0]))
                    gap = math.dist(center, closest[0])
                    if gap < .03 + 1.15 * elapsed:
                        available.remove(closest)
                        prev, old_vx, old_vy = closest
                        vx = .55 * (center[0]-prev[0])/elapsed + .45*old_vx
                        vy = .55 * (center[1]-prev[1])/elapsed + .45*old_vy
                        if math.hypot(vx, vy) < .085:
                            vx = vy = 0.
                tracks.append((center, vx, vy))
            for (px, py), (ox, oy) in zip(group, wx):
                dx = px + mount_x - .325
                dist = math.hypot(dx, py)
                sector = int((math.atan2(py, dx) + math.pi)*48/math.pi) % 96
                if sector not in sectors or dist < sectors[sector][0]:
                    sectors[sector] = (dist, ox, oy, vx, vy)
        self.previous, self.time = tracks, stamp
        return list(sectors.values())
