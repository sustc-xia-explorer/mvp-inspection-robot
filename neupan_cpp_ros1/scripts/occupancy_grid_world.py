#!/usr/bin/env python3
"""ROS-independent conservative OccupancyGrid adapter for shared 4WS A*."""
import math
import time

import numpy as np
from scipy.ndimage import distance_transform_edt

from grid_astar import route as grid_route


class GridWorld:
    def __init__(self, data, resolution, origin, planner, options=None):
        self.data = np.asarray(data, dtype=np.int16)
        if self.data.ndim != 2 or min(self.data.shape) < 2:
            raise ValueError('Occupancy grid must be a nonempty 2D array')
        self.resolution = float(resolution)
        if not math.isfinite(self.resolution) or self.resolution <= 0:
            raise ValueError('Invalid grid resolution')
        self.origin = tuple(float(x) for x in origin)
        if len(self.origin) != 3 or not all(math.isfinite(x) for x in self.origin):
            raise ValueError('Invalid grid origin')
        self.cos, self.sin = math.cos(self.origin[2]), math.sin(self.origin[2])
        self.heading_offset = self.origin[2]
        self.planner = planner
        self.robot = dict(planner['robot'])
        if self.robot['kinematics'] != 'dual_ackermann':
            raise ValueError('This global planner requires dual_ackermann')
        self.robot['dual_ackermann'] = dict(planner.get('dual_ackermann', {}))
        self.global_options = {**planner.get('dual_ackermann_global_planner', {}), **(options or {})}
        self.margin = max(float(self.global_options.get('safety_margin', .14)),
                          float(planner.get('collision_threshold', 0.)) +
                          float(self.global_options.get('stop_margin_extra', .05)))
        self.radius = math.hypot(self.robot['length'], self.robot['width'])/2
        self.radius += abs(self.robot.get('wheelbase', 0.))/2
        self.ny, self.nx = self.data.shape
        self.width, self.height = self.nx*self.resolution, self.ny*self.resolution
        self.fixed_footprint = False
        self.rectangles, self.scene = [], {'circles': []}
        self.clearance_weight = float(self.global_options.get('clearance_weight', 6.))
        self.preferred_clearance = max(.01, float(self.global_options.get('preferred_clearance', .55)))
        occupied = (self.data < 0) | (self.data >= int(self.global_options.get('occupied_threshold', 50)))
        # Unknown and outside-map cells are blocked. A grid cell is a square,
        # not a zero-area point; subtract its half diagonal from centre EDT.
        self.half_diagonal = self.resolution/math.sqrt(2)
        self.field = distance_transform_edt(np.pad(~occupied, 1, constant_values=False))[1:-1, 1:-1]*self.resolution
        self.planning_gaps = {}
        self.blocked = set()
        threshold = self.radius+self.margin+2*self.half_diagonal
        jj, ii = np.nonzero(self.field <= threshold)
        self.blocked.update(zip(ii.tolist(), jj.tolist()))
        self._samples = {}
        self._deadline = None
        self._checks = 0

    def check_budget(self):
        self._checks += 1
        if self._deadline is not None and time.monotonic() > self._deadline:
            raise ValueError('Global A* exceeded its planning time budget')

    def point(self, cell):
        x, y = (cell[0]+.5)*self.resolution, (cell[1]+.5)*self.resolution
        return (self.origin[0]+self.cos*x-self.sin*y,
                self.origin[1]+self.sin*x+self.cos*y)

    def cell(self, point):
        x, y = point[0]-self.origin[0], point[1]-self.origin[1]
        return (math.floor((self.cos*x+self.sin*y)/self.resolution),
                math.floor((-self.sin*x+self.cos*y)/self.resolution))

    def point_clearances(self, points):
        p = np.asarray(points, dtype=float)
        d = p-np.asarray(self.origin[:2])
        local = np.column_stack((self.cos*d[:, 0]+self.sin*d[:, 1],
                                -self.sin*d[:, 0]+self.cos*d[:, 1]))
        cells = np.floor(local/self.resolution).astype(int)
        ii, jj = cells[:, 0], cells[:, 1]
        inside = (ii >= 0) & (ii < self.nx) & (jj >= 0) & (jj < self.ny)
        values = np.full(len(p), -self.resolution)
        offset = np.linalg.norm(local[inside]-(cells[inside]+.5)*self.resolution, axis=1)
        values[inside] = self.field[jj[inside], ii[inside]]-self.half_diagonal-offset
        return values

    def point_clearance(self, x, y):
        return float(self.point_clearances([(x, y)])[0])

    def planning_clearance(self, x, y):
        return self.point_clearance(x, y)-self.radius

    def planning_penalty(self, gap):
        return 1.+self.clearance_weight*(max(0., self.preferred_clearance-gap)/self.preferred_clearance)**2

    def free(self, cell):
        if not (0 <= cell[0] < self.nx and 0 <= cell[1] < self.ny):
            return False
        if cell in self.blocked:
            return False
        if cell not in self.planning_gaps:
            self.planning_gaps[cell] = float(self.field[cell[1], cell[0]])-self.half_diagonal-self.radius
        return True

    def segment_free(self, a, b):
        count = max(1, math.ceil(math.dist(a, b)/(self.resolution/2)))
        p = np.linspace(a, b, count+1)
        return bool(np.all(self.point_clearances(p)-self.radius > self.margin))

    def segment_cost(self, a, b):
        count = max(1, math.ceil(math.dist(a, b)/(self.resolution/2)))
        gaps = self.point_clearances(np.linspace(a, b, count+1))-self.radius
        return math.dist(a, b)*float(np.mean(1.+self.clearance_weight*(np.maximum(0., self.preferred_clearance-gaps)/self.preferred_clearance)**2))

    def pose_clearance(self, x, y, yaw):
        circle = self.planning_clearance(x, y)
        if circle >= self.margin+.002:
            return circle
        # Cover the entire oriented rectangle by a lattice. The distance
        # function is 1-Lipschitz; subtracting the lattice covering radius
        # yields a conservative lower bound between its samples as well.
        key = round(float(yaw), 9)
        if key not in self._samples:
            hx, hy = self.robot['length']/2, self.robot['width']/2
            step = self.resolution
            xs = np.linspace(-hx, hx, max(2, math.ceil(2*hx/step)+1))
            ys = np.linspace(-hy, hy, max(2, math.ceil(2*hy/step)+1))
            xx, yy = np.meshgrid(xs, ys)
            c, s = math.cos(yaw), math.sin(yaw)
            offsets = np.column_stack((c*xx.ravel()-s*yy.ravel(), s*xx.ravel()+c*yy.ravel()))
            cover = math.hypot(float(xs[1]-xs[0]), float(ys[1]-ys[0]))/2
            if len(self._samples) > 64:
                self._samples.clear()
            self._samples[key] = offsets, cover
        offsets, cover = self._samples[key]
        return float(np.min(self.point_clearances(offsets+np.array([x, y]))))-cover

    def clearance(self, pose):
        return self.pose_clearance(*pose)

    def route(self, start, goal):
        if not all(math.isfinite(float(x)) for x in (*start, *goal)):
            raise ValueError('Nonfinite start/goal')
        target = self.cell(goal)
        if (not 0 <= target[0] < self.nx or not 0 <= target[1] < self.ny or
                self.data[target[1], target[0]] < 0 or self.data[target[1], target[0]] >=
                int(self.global_options.get('occupied_threshold', 50))):
            raise ValueError('Goal lies outside observed free space')
        if math.dist(start[:2], goal[:2]) <= float(self.planner['ipath']['arrive_threshold']):
            return [tuple(start[:2]), tuple(goal[:2])]
        outer = self._deadline is None
        if outer:
            self._deadline = time.monotonic()+float(self.global_options.get('planning_timeout', 2.))
        self.planning_yaw = float(start[2])
        try:
            return grid_route(self, start, goal)
        finally:
            if outer:
                self._deadline = None
