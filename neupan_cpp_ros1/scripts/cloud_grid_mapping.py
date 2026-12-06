#!/usr/bin/env python3
"""Static, observed-space 2D map from registered obstacle-height returns.

Height-filtered endpoints mark obstacles. Ground endpoints supply free-space
evidence; a high ray alone never erases a low object. The current physical
footprint clears traversed cells. Dynamic avoidance still uses the live /scan.
"""
import math

import numpy as np


def ray_cells(a, b):
    x, y = a
    xx, yy = b
    dx, dy = abs(xx-x), -abs(yy-y)
    sx, sy = (1 if x < xx else -1), (1 if y < yy else -1)
    error = dx+dy
    while True:
        yield x, y
        if x == xx and y == yy:
            return
        doubled = 2*error
        if doubled >= dy:
            error += dy
            x += sx
        if doubled <= dx:
            error += dx
            y += sy


def rotation_matrix(quaternion):
    q = np.asarray(quaternion, dtype=float)
    length = float(np.linalg.norm(q))
    if not np.all(np.isfinite(q)) or length < 1e-10:
        raise ValueError('Invalid transform quaternion')
    x, y, z, w = q/length
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def cloud_xyz(message):
    """Respect PointCloud2 field offsets, endianness and row padding."""
    types = {7: 'f4', 8: 'f8'}
    fields = {f.name: f for f in message.fields}
    if not all(n in fields and fields[n].datatype in types for n in ('x', 'y', 'z')):
        raise ValueError('PointCloud2 needs floating x/y/z fields')
    endian = '>' if message.is_bigendian else '<'
    dtype = np.dtype({'names': ['x', 'y', 'z'],
        'formats': [endian+types[fields[n].datatype] for n in ('x', 'y', 'z')],
        'offsets': [fields[n].offset for n in ('x', 'y', 'z')], 'itemsize': message.point_step})
    points = np.ndarray((message.height, message.width), dtype=dtype,
                        buffer=message.data, strides=(message.row_step, message.point_step))
    return np.column_stack([points[n].ravel() for n in ('x', 'y', 'z')])


def estimate_ground_plane(points, sensor_position, expected_z=0., min_points=100):
    """Fit a near-horizontal floor from low, spatially spread registered hits.

    This changes only the map's height slice, never the installation TF.
    A missing/ambiguous floor is a reason to wait, not to mark a free map.
    """
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    p = p[np.all(np.isfinite(p), axis=1)]
    d = np.linalg.norm(p[:, :2]-np.asarray(sensor_position[:2]), axis=1)
    p = p[(d >= .6) & (d <= 3.5) & (np.abs(p[:, 2]-expected_z) <= .18) &
          (p[:, 2] <= sensor_position[2]-.12)]
    if len(p) < min_points:
        raise ValueError('waiting_for_ground_plane: too few floor returns')
    if len(p) > 2500:
        p = p[np.linspace(0, len(p)-1, 2500).astype(int)]
    rng = np.random.default_rng(20261203)
    candidates = []
    for _ in range(48):
        sample = p[rng.choice(len(p), 3, replace=False)]
        a = np.column_stack((sample[:, :2], np.ones(3)))
        if abs(np.linalg.det(a)) < 1e-5:
            continue
        plane = np.linalg.solve(a, sample[:, 2])
        if np.linalg.norm(plane[:2]) > math.tan(math.radians(8.)) or abs(plane[2]-expected_z) > .08:
            continue
        residual = np.abs(p[:, 2]-p[:, :2]@plane[:2]-plane[2])
        inliers = residual <= .018
        if int(inliers.sum()) < min_points:
            continue
        extent = np.ptp(p[inliers, :2], axis=0)
        if max(extent) < 1.2 or min(extent) < .6:
            continue
        fit = np.linalg.lstsq(np.column_stack((p[inliers, :2], np.ones(inliers.sum()))),
                              p[inliers, 2], rcond=None)[0]
        if np.linalg.norm(fit[:2]) <= math.tan(math.radians(8.)) and abs(fit[2]-expected_z) <= .08:
            candidates.append((int(inliers.sum()), tuple(float(v) for v in fit)))
    if not candidates:
        raise ValueError('waiting_for_ground_plane: no supported floor plane')
    # Avoid choosing a small, low fringe of a noisy floor over the dominant
    # floor surface. Intercepts at the global origin also bias distant fits;
    # compare heights at the sensor instead, and only break near-support ties.
    best = max(n for n, _ in candidates)
    return min((v for n, v in candidates if n >= max(min_points, best*.95)),
               key=lambda v: v[0]*sensor_position[0]+v[1]*sensor_position[1]+v[2])


class StaticGridMapper:
    def __init__(self, resolution=.05, width=30., height=30., center=(0., 0.),
                 robot_length=.495, robot_width=.36, min_height=.03, max_height=1.,
                 max_range=8., ground_z=0., angular_bins=720, ground_plane=None,
                 adaptive_ground=False, ground_expected_z=0., body_clearance=0.):
        if not all(math.isfinite(float(v)) and float(v) > 0 for v in
                   (resolution, width, height, robot_length, robot_width, max_range)):
            raise ValueError('Invalid map dimensions or sensor limits')
        if not math.isfinite(min_height) or not math.isfinite(max_height) or min_height >= max_height:
            raise ValueError('Invalid obstacle height slice')
        self.resolution = float(resolution)
        self.nx, self.ny = math.ceil(width/resolution), math.ceil(height/resolution)
        if self.nx*self.ny > 4000000:
            raise ValueError('Map exceeds four million cells')
        self.origin = (float(center[0]-self.nx*resolution/2), float(center[1]-self.ny*resolution/2), 0.)
        self.data = np.full((self.ny, self.nx), -1, dtype=np.int8)
        self.evidence = np.zeros((self.ny, self.nx), dtype=np.int8)
        self.robot_length, self.robot_width = robot_length, robot_width
        self.min_height, self.max_height, self.max_range = min_height, max_height, max_range
        self.ground_z, self.angular_bins = float(ground_z), int(angular_bins)
        self.ground_plane = tuple(float(v) for v in (ground_plane or (0., 0., ground_z)))
        self.adaptive_ground = bool(adaptive_ground)
        self.ground_expected_z = float(ground_expected_z)
        self.body_clearance = float(body_clearance)
        if not math.isfinite(self.body_clearance) or self.body_clearance < 0.:
            raise ValueError('Invalid body clearance')
        if self.angular_bins < 16:
            raise ValueError('Too few mapping rays')
        self.last_counts = {}

    def cell(self, point):
        return (math.floor((point[0]-self.origin[0])/self.resolution),
                math.floor((point[1]-self.origin[1])/self.resolution))

    def inside(self, c):
        return 0 <= c[0] < self.nx and 0 <= c[1] < self.ny

    def integrate(self, points, sensor_position, base_pose):
        p = np.asarray(points, dtype=float).reshape(-1, 3)
        p = p[np.all(np.isfinite(p), axis=1)]
        origin = np.asarray(sensor_position, dtype=float)
        distance = np.linalg.norm(p-origin, axis=1)
        ground_updated = False
        if self.adaptive_ground:
            try:
                self.ground_plane = estimate_ground_plane(p, origin, self.ground_expected_z)
                self.ground_z = self.ground_plane[2]
                ground_updated = True
            except ValueError:
                # Wall-only views must not invent a replacement floor.
                pass
        ground = p[:, :2]@np.asarray(self.ground_plane[:2])+self.ground_plane[2]
        relative = p[:, 2]-ground
        valid = ((distance >= .05) & (distance <= self.max_range) &
                 (relative >= -self.min_height) & (relative <= self.max_height))
        p, relative = p[valid], relative[valid]
        c, s = math.cos(base_pose[2]), math.sin(base_pose[2])
        dx, dy = p[:, 0]-base_pose[0], p[:, 1]-base_pose[1]
        # Current-frame self-vehicle exclusion, matching fw_mini_perception.yaml:
        # the body rectangle plus obstacle_min_clearance around it (rounded XY).
        body_x, body_y = c*dx+s*dy, -s*dx+c*dy
        out_x = np.maximum(np.maximum(-self.robot_length/2-body_x, 0.),
                           body_x-self.robot_length/2)
        out_y = np.maximum(np.maximum(-self.robot_width/2-body_y, 0.),
                           body_y-self.robot_width/2)
        near_body = np.hypot(out_x, out_y) <= self.body_clearance+1e-6
        p, relative = p[~near_body], relative[~near_body]
        cells = np.floor((p[:, :2]-np.asarray(self.origin[:2]))/self.resolution).astype(int)
        valid = (cells[:, 0] >= 0) & (cells[:, 0] < self.nx) & (cells[:, 1] >= 0) & (cells[:, 1] < self.ny)
        p, cells, relative = p[valid], cells[valid], relative[valid]
        obstacle = relative >= self.min_height
        occupied, floor = cells[obstacle], cells[~obstacle]
        # Ubuntu 20.04's NumPy cannot unique an empty (0, 2) array by axis.
        if len(occupied):
            occupied = np.unique(occupied, axis=0)
        if len(floor):
            floor = np.unique(floor, axis=0)
        # One obstacle return is sufficient; repeated floor-only observations
        # are required to clear a former hit. Obstacle evidence wins when a
        # pole/table and its floor share a cell in the same observation.
        floor_mask = np.zeros_like(self.data, dtype=bool)
        floor_mask[floor[:, 1], floor[:, 0]] = True
        floor_mask[occupied[:, 1], occupied[:, 0]] = False
        was_occupied = self.data == 100
        self.evidence[floor_mask] = np.maximum(-3, self.evidence[floor_mask]-1)
        cleared = floor_mask & (self.evidence <= 0)
        self.data[cleared] = 0
        self.evidence[occupied[:, 1], occupied[:, 0]] = np.minimum(
            3, np.maximum(0, self.evidence[occupied[:, 1], occupied[:, 0]])+2)
        self.data[occupied[:, 1], occupied[:, 0]] = 100
        sensor_cell = self.cell(origin)
        if self.inside(sensor_cell) and len(p):
            delta = p[:, :2]-origin[:2]
            angles = np.arctan2(delta[:, 1], delta[:, 0])
            bins = np.floor((angles+math.pi)/(2*math.pi)*self.angular_bins).astype(int) % self.angular_bins
            # Ground returns also prove visible free space, even without a wall
            # in range. Every ray still stops at the first occupied grid cell.
            order = np.argsort(-np.sum(delta*delta, axis=1))
            _, first = np.unique(bins[order], return_index=True)
            for i in order[first]:
                for x, y in ray_cells(sensor_cell, tuple(cells[i])):
                    if self.data[y, x] == 100:
                        break
                    self.data[y, x] = 0
        # Directly traversed physical space contradicts old ghost hits. Clear
        # only the actual rectangle, not an inflated disc or a rear sector.
        traversed_cleared = 0
        radius = math.hypot(self.robot_length, self.robot_width)/2
        a = self.cell((base_pose[0]-radius, base_pose[1]-radius))
        b = self.cell((base_pose[0]+radius, base_pose[1]+radius))
        for y in range(max(0, a[1]), min(self.ny, b[1]+1)):
            for x in range(max(0, a[0]), min(self.nx, b[0]+1)):
                dx = self.origin[0]+(x+.5)*self.resolution-base_pose[0]
                dy = self.origin[1]+(y+.5)*self.resolution-base_pose[1]
                if abs(c*dx+s*dy) <= self.robot_length/2 and abs(-s*dx+c*dy) <= self.robot_width/2:
                    traversed_cleared += int(self.data[y, x] == 100)
                    self.data[y, x] = 0
                    self.evidence[y, x] = -3
        self.last_counts = dict(retained_points=int(obstacle.sum()), ground_points=int((~obstacle).sum()),
            ground_updated=ground_updated, floor_cleared_cells=int(np.sum(was_occupied & cleared)),
            traversed_cleared_cells=traversed_cleared, occupied_cells=int(np.sum(self.data == 100)),
            known_free_cells=int(np.sum(self.data == 0)))
        return self.last_counts
