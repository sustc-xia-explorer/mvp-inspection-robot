#!/usr/bin/env python3
"""Planar LiDAR/IMU odometry for the offline FW-mini suites.

The estimator has no scene, obstacle identities or reference trajectory. It
starts at the specified initial pose. Wheel speed and IMU predict motion;
measured 3-D surfaces register to a rolling submap. This is not FAST-LIO.
"""
from collections import deque
import math
import numpy as np
from scipy.spatial import cKDTree

from fw_mini_sim_sensor import BODY_R, BODY_T, SPEC, LIO, to_map


def angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def interpolate(a, b, f):
    d = np.subtract(b,a)
    d[2] = angle(d[2])
    return np.asarray(a)+f*d


def voxel(points, size):
    if not len(points):
        return points
    ijk = np.floor(points/size).astype(np.int64)
    keys = (ijk[:,0]*1048576+ijk[:,1])*1048576+ijk[:,2]
    return points[np.unique(keys,return_index=True)[1]]


class Imu:
    """IMU at the measured lever arm. Gravity and accelerometer in g, gyro rad/s."""
    def __init__(self, seed=0):
        self.random = np.random.default_rng(seed)
        self.prev = np.zeros(2)
        self.phase = 0.

    def sample(self, v, w, dt):
        cfg = SPEC['imu']
        self.phase += cfg['rate']*dt
        n = int(self.phase+1e-9)
        self.phase -= n
        if not n:
            return np.empty((0,6))
        accel, alpha = (np.array([v,w])-self.prev)/dt
        self.prev[:] = v,w
        x, y = BODY_T[:2]
        a = np.array([accel-y*alpha-x*w*w, v*w+x*alpha-y*w*w, 9.80665])
        mean = np.r_[a @ BODY_R/9.80665, w*BODY_R[2]]
        std = cfg['acc_std_g']+cfg['gyro_std_rad_s']
        return self.random.normal(mean, std, (n,6))


class LocalMap:
    def __init__(self):
        self.cfg = SPEC['localization']
        self.keys = deque(maxlen=self.cfg['keyframes'])
        self.tree = None

    def align(self, pose, cloud):
        # Floors are useful for 6-DoF LIO, not for horizontal point matching.
        p = voxel(cloud[(cloud[:,2]>.06) & (cloud[:,2]<2.)], LIO['filter_size_surf'])
        estimate = pose.copy()
        count = 0
        if len(p) < self.cfg['min_pairs']:
            return estimate, count
        if self.tree is not None:
            for _ in range(LIO['max_iteration']):
                xy = to_map(estimate,p[:,:2])
                distances, ids = self.tree.query(np.column_stack((xy,p[:,2])),
                                                  distance_upper_bound=self.cfg['max_match_m'])
                ok = np.isfinite(distances)
                count = int(np.sum(ok))
                if count < max(self.cfg['min_pairs'],len(p)//6):
                    break
                # Robust point-to-point registration regularized by the
                # inertial prediction. Moving surfaces have bounded influence.
                residual = self.tree.data[ids[ok],:2]-xy[ok]
                offset = xy[ok]-estimate[:2]
                weights = 1./(1.+(distances[ok]/.05)**2)
                j = np.zeros((count,2,3))
                j[:,0,0] = j[:,1,1] = 1.
                j[:,0,2] = -offset[:,1]
                j[:,1,2] = offset[:,0]
                mat = j.reshape(-1,3)
                lhs = (j*weights[:,None,None]).reshape(-1,3).T
                prior = np.diag([.25,.25,2.])*count
                step = np.linalg.solve(lhs@mat+prior,
                                       lhs@residual.ravel()+prior@(pose-estimate))
                estimate += step
                if np.linalg.norm(step)<1e-4:
                    break
        if (not self.keys or math.dist(self.keys[-1][0][:2],estimate[:2])>=self.cfg['keyframe_step_m']
                or abs(angle(estimate[2]-self.keys[-1][0][2]))>=math.radians(self.cfg['keyframe_turn_deg'])):
            self.keys.append((estimate.copy(),np.column_stack((to_map(estimate,p[:,:2]),p[:,2]))))
            self.tree = cKDTree(voxel(np.vstack([q for _,q in self.keys]), LIO['filter_size_map']))
        return estimate,count


class Odometry:
    def __init__(self, initial):
        self.pose = np.asarray(initial, dtype=float).copy()
        self.map = LocalMap()
        self.last_speed = None

    def predict(self, speed, imu, dt, lateral=0.):
        if len(imu)==0:
            return
        yaw_rate = (imu[:,3:] @ BODY_R[2]).mean()
        dtheta = yaw_rate*dt
        heading = self.pose[2]+.5*dtheta
        # Average the two wheel feedback endpoints. Yaw is observed by
        # the inertial sensor, never read from the simulated world pose.
        v = speed if self.last_speed is None else .5*(speed+self.last_speed)
        self.last_speed = speed
        self.pose += [dt*(v*math.cos(heading)-lateral*math.sin(heading)),
                      dt*(v*math.sin(heading)+lateral*math.cos(heading)),dtheta]
