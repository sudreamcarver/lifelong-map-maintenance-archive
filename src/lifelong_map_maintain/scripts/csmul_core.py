"""CSMUL Section 3.2 reconstruction; explicit assumptions in CSMUL_REPRODUCTION.md."""
import math
from collections import deque
import numpy as np
import cv2

def distance_transform_edt(mask):
    return cv2.distanceTransform(mask.astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)


def vote(values, weights, baseline, beta=2/3):
    score = sum(v*w for v, w in zip(values, weights))
    return 1 if score > beta*len(values) else (0 if score < (1-beta)*len(values) else baseline)


def ray(x0, y0, x1, y1):
    dx, dy = abs(x1-x0), -abs(y1-y0)
    sx, sy = (1 if x0<x1 else -1), (1 if y0<y1 else -1)
    err = dx+dy
    while True:
        yield x0, y0
        if x0 == x1 and y0 == y1: break
        e = 2*err
        if e >= dy: err += dy; x0 += sx
        if e <= dx: err += dx; y0 += sy


class MapUpdater:
    def __init__(self, grid, resolution, views=5, beta=2/3, alpha=.2,
                 tolerance_cells=2, min_translation=.2, min_rotation=.1745329252):
        if views < 2 or not .5 <= beta <= 1 or not 0 <= alpha <= 1:
            raise ValueError('invalid voting parameters')
        self.grid = np.array(grid, dtype=np.int16).copy()
        self.resolution = resolution
        self.views, self.beta, self.alpha = views, beta, alpha
        self.tolerance = tolerance_cells
        self.min_translation, self.min_rotation = min_translation, min_rotation
        self.last_pose = None
        self.history = deque(maxlen=views)
        self.refresh()

    def refresh(self):
        self.to_occ = distance_transform_edt(self.grid != 100) if np.any(self.grid == 100) else np.full(self.grid.shape, np.inf)
        self.to_free = distance_transform_edt(self.grid != 0) if np.any(self.grid == 0) else np.full(self.grid.shape, np.inf)

    def update(self, pose, ranges, angle_min, angle_increment, range_min, range_max):
        x, y, yaw = pose
        if self.last_pose is not None:
            px, py, pa = self.last_pose
            if math.hypot(x-px,y-py) < self.min_translation and abs(math.atan2(math.sin(yaw-pa), math.cos(yaw-pa))) < self.min_rotation:
                return None
        self.last_pose = pose
        h,w = self.grid.shape
        ox,oy = math.floor(x/self.resolution),math.floor(y/self.resolution)
        if not (0 <= ox < w and 0 <= oy < h): return None
        free,hit = set(),set()
        for i,r in enumerate(ranges):
            # Invalid/no-return beams abstain; no inferred clearing beyond a hit.
            if not math.isfinite(r) or not range_min <= r < range_max: continue
            a=yaw+angle_min+i*angle_increment
            ex,ey=math.floor((x+r*math.cos(a))/self.resolution),math.floor((y+r*math.sin(a))/self.resolution)
            for cx,cy in ray(ox,oy,ex,ey):
                if not (0 <= cx < w and 0 <= cy < h): break
                if (cx,cy)==(ex,ey): hit.add((cy,cx))
                else: free.add((cy,cx))
        free.difference_update(hit)
        observations={}
        for state,cells in [(0,free),(1,hit)]:
            for cy,cx in cells:
                old=self.grid[cy,cx]
                if old < 0: continue
                if state == 1 and old == 0 and self.to_occ[cy,cx] <= self.tolerance: continue
                if state == 0 and old == 100 and self.to_free[cy,cx] <= self.tolerance: continue
                d=math.hypot((cx+.5)*self.resolution-x,(cy+.5)*self.resolution-y)
                if range_min <= d <= range_max:
                    observations[(cy,cx)]=(state,1-self.alpha*(d-range_min)/(range_max-range_min))
        self.history.append(observations)
        changes=[]
        if len(self.history)==self.views:
            common=set(self.history[0])
            for obs in self.history: common.intersection_update(obs)
            for cell in common:
                values,weights=zip(*(obs[cell] for obs in self.history))
                old=int(self.grid[cell] == 100)
                new=vote(values,weights,old,self.beta)
                if new != old: changes.append((cell,new*100))
            for cell,new in changes:self.grid[cell]=new
            if changes:
                self.refresh()
                # Evidence collected against old map is retired after commit.
                self.history.clear()
        return {'observed_cells':len(observations),'changed_cells':len(changes),'views_buffered':len(self.history)}
