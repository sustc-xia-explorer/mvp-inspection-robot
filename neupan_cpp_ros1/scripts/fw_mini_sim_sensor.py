#!/usr/bin/env python3
"""Shared FW-mini simulation calibration, Livox firing directions and projection.

Only the ray renderer sees the world. The odometry estimator and point
confirmation operate on observations. No ROS imports, actuators or clock here.
"""
from collections import deque
from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml


def package_root():
    root = Path(__file__).resolve().parents[1]
    if (root/'config/fw_mini_sim_sensor.yaml').is_file():
        return root
    import rospkg
    return Path(rospkg.RosPack().get_path('neupan_cpp_ros1'))


ROOT = package_root()
CONFIG = ROOT/'config'
TF_PATH = ROOT/'launch/fw_mini_tf.launch'
PROFILE = CONFIG/'fw_mini_sim_sensor.yaml'
PERCEPTION = CONFIG/'fw_mini_perception.yaml'
SPEC = yaml.safe_load(PROFILE.read_text())
FILTER = yaml.safe_load(PERCEPTION.read_text())
DIRECTIONS = CONFIG/SPEC['directions']
LIO = dict(SPEC['lio'], blind=SPEC['range_min'], det_range=SPEC['range_max'],
           extrinsic_T=FILTER['lidar_to_body_translation'], extrinsic_R=FILTER['lidar_to_body_rotation'])
PERIOD = 1./SPEC['rate']
N = round(PERIOD*SPEC['points_per_second'])
BINS = SPEC['beams']
INC = math.tau/BINS
ANGLES = np.arange(BINS)*INC-math.pi
SHAPE = SPEC['body']
SCENE = SPEC['scene']


def rotation(q):
    x, y, z, w = q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def mount():
    frames = {}
    for node in ET.parse(TF_PATH).iter('node'):
        if node.get('type') != 'static_transform_publisher':
            continue
        args = node.get('args').split()
        frames['->'.join(args[-2:])] = list(map(float, args[:-2]))
    v = np.asarray(frames['body->base_link'])
    if len(v) != 7 or 'map->camera_init' not in frames or abs(np.linalg.norm(v[3:])-1) > 1e-6:
        raise ValueError('FW-mini field calibration missing or invalid')
    body_R = rotation(v[3:]).T
    body_t = -body_R @ v[:3]
    laser_R = body_R @ np.asarray(LIO['extrinsic_R']).reshape(3, 3)
    laser_t = body_t + body_R @ np.asarray(LIO['extrinsic_T'])
    return frames, body_R, body_t, laser_R, laser_t


TF, BODY_R, BODY_T, LASER_R, LASER_T = mount()
if SPEC['ultrasound']['enabled'] or SPEC['ultrasound']['calibration'] is not None:
    raise ValueError('Ultrasound integration requires a validated channel, extrinsic and cone model')
if not (N % SPEC['channels'] == 0 and SPEC['channels'] == LIO['scan_line'] and
        len(SPEC['vertical_deg']) == 2 and -90 < SPEC['vertical_deg'][0] < SPEC['vertical_deg'][1] < 90 and
        0 < SPEC['range_min'] < SPEC['range_max'] and
        0 <= SPEC['physical_blind'] < SPEC['range_max'] and
        np.allclose(np.asarray(FILTER['self_max'])[:2]*2, [SHAPE['length'], SHAPE['width']])):
    raise ValueError('inconsistent FW-mini simulation profile')


def check_pause():
    # Respect the same operator stop marker as the ROS indoor suite.
    marker = ROOT.parent/'STOP_SIMULATION'
    if marker.exists():
        raise SystemExit('Navigation simulation paused: '+str(marker))


def sensor_config():
    """LaserScan metadata is in base_link. The 3-D emitter is displaced/tilted."""
    return dict(model=SPEC['model'], offset=[0., 0., 0.], frame='base_link',
                angle_min=-math.pi, angle_max=math.pi, angle_increment=INC,
                beams=BINS, rate=SPEC['rate'], range_min=SPEC['range_min'],
                range_max=SPEC['range_max'], min_height=SPEC['min_height'],
                max_height=SPEC['max_height'], points_per_frame=N, channels=SPEC['channels'],
                vertical_deg=SPEC['vertical_deg'][:], lidar_xyz=LASER_T.tolist(),
                lidar_rotation=LASER_R.tolist(), imu_rate=SPEC['imu']['rate'])


@lru_cache(None)
def fingerprint():
    files = [PROFILE, PERCEPTION, TF_PATH, DIRECTIONS, Path(__file__),
             Path(__file__).with_name('fw_mini_sim_localization.py'),
             Path(__file__).with_name('fw_mini_sim_ros.py'), Path(__file__).with_name('dynamic_obstacles.py')]
    return {f.name: hashlib.sha256(f.read_bytes()).hexdigest() for f in files}


def metadata():
    return dict(sensor=sensor_config(), profile=SPEC, tf=TF, lio=LIO,
                calibration_sha256=fingerprint(), localization='imu_wheel_local_scan_matching',
                ground_truth_pose_for_control=False, ultrasound=False)


def save_metadata(folder, name='sensor_model.json', fastlio=False):
    description = metadata()
    if fastlio:
        description['localization']='fast_lio_ros1'
    (Path(folder)/name).write_text(json.dumps(description, indent=2, sort_keys=True)+'\n')


@lru_cache(None)
def pattern():
    """Decode the four interleaved measured angular sequences, without ranges."""
    with np.load(DIRECTIONS, allow_pickle=False) as data:
        n = SPEC['channels']
        diff = np.vstack((data['first'], data['delta'])).reshape(-1,n,2)
    q = np.cumsum(diff, axis=0).reshape(-1,2)/8000.
    if len(q) < N or not np.isfinite(q).all():
        raise ValueError('invalid Mid-360S firing pattern')
    # Continue the azimuth instead of repeating a frozen sector every turn.
    drift = np.median(q[-n:,0]-q[:n,0]) + np.median(q[n:,0]-q[:-n,0])
    return q, drift


def rays(frame):
    """Sensor-frame unit vectors, with zero for each excluded firing slot."""
    q, drift = pattern()
    cycle, start = divmod(frame*N, len(q))
    a = q[start:start+N]
    if len(a) < N:
        tail = q[:N-len(a)].copy()
        tail[:,0] += drift
        a = np.vstack((a, tail))
    az = a[:,0]+cycle*drift
    el = a[:,1]
    c = np.cos(el)
    unit = np.column_stack((np.cos(az)*c, np.sin(az)*c, np.sin(el)))
    # Gate before rotating to base_link. Retain each channel and its point
    # time, without bending high rays down onto the edge of the aperture.
    low, high = np.deg2rad(SPEC['vertical_deg'])
    unit[(el < low) | (el > high)] = 0.
    return unit


def local_xy(state, points):
    """World XY to body coordinates."""
    c, s = math.cos(state[2]), math.sin(state[2])
    return (points - np.asarray(state[:2])) @ np.array([[c,-s],[s,c]])


def to_map(state, xy):
    c, s = math.cos(state[2]), math.sin(state[2])
    return xy @ np.array([[c,s],[-s,c]]) + np.asarray(state[:2])


def _render(state, walls, circles, directions, rolling=None):
    # The origin here is the LiDAR optical centre. Intersect finite cylinders
    # (including caps), vertical wall segments and floor. Near returns occlude
    # far objects even when later rejected by the real scan height gate.
    x, y, z = LASER_T
    u, v, w = directions.T
    h2 = u*u+v*v
    with np.errstate(divide='ignore', invalid='ignore'):
        depth = np.where(w < -1e-9, -z/w, np.inf)
        # Conservative opaque roof up to the external chassis rectangle.
        roof = (SHAPE['height']-z)/w
        self_hit = ((roof > 0) & (np.abs(x+roof*u) <= SHAPE['length']/2)
                    & (np.abs(y+roof*v) <= SHAPE['width']/2))
        depth[self_hit] = roof[self_hit]
        if rolling is not None:
            speed,yaw_rate=rolling
            dt=np.arange(len(u))/SPEC['points_per_second']-SPEC['scan_age_s']
            theta=dt*yaw_rate
            co,si=np.cos(theta),np.sin(theta)
            # Delta pose of the vehicle w.r.t. the current pose, including
            # the rotating offset of the optical origin.
            travel=speed*dt*np.sinc(theta/(2*math.pi))
            x,y=(co*x-si*y+travel*np.cos(theta*.5),
                 si*x+co*y+travel*np.sin(theta*.5))
            u,v=co*u-si*v,si*u+co*v
        c, s = math.cos(state[2]), math.sin(state[2])
        def xy(a, b):
            a, b = a-state[0], b-state[1]
            return a*c+b*s-x, b*c-a*s-y
        for wall in walls:
            a, b = xy(*wall[:2])
            dx, dy = xy(*wall[2:4])
            dx -= a
            dy -= b
            height = wall[4] if len(wall) > 4 else SCENE['wall_height']
            den = u*dy-v*dx
            t = (a*dy-b*dx)/den
            f = (a*v-b*u)/den
            hit = (t>0) & (f>=0) & (f<=1) & (t<depth) & (z+t*w<=height)
            depth[hit] = t[hit]
        for disc in circles:
            a, b = xy(*disc[:2])
            r = disc[2]
            height = disc[3] if len(disc)>3 else SCENE['obstacle_height']
            if rolling is None and math.hypot(a,b) > SPEC['range_max']+r:
                continue
            dot = u*a+v*b
            d = dot*dot-h2*(a*a+b*b-r*r)
            ids = np.flatnonzero((d>=0) & (dot>0))
            if not len(ids):
                continue
            near = (dot[ids]-np.sqrt(d[ids]))/h2[ids]
            if height < z:
                # A beam may pass above the side but strike the top.
                cap = np.where(w[ids]<0, (height-z)/w[ids], np.inf)
                far = (dot[ids]+np.sqrt(d[ids]))/h2[ids]
                near = np.where(cap<=far, np.maximum(near,cap), np.inf)
            hit = (near>0) & (near<depth[ids]) & (z+near*w[ids]<=height+1e-9)
            depth[ids[hit]] = near[hit]
    valid = (depth>=max(SPEC['range_min'], SPEC['physical_blind'])) & (depth<=SPEC['range_max'])
    return np.where(valid, depth, 0.)


def filter_returns(raw):
    """Apply the common field transform and self exclusion before branching."""
    base = raw @ LASER_R.T + LASER_T
    d = np.einsum('ij,ij->i', raw, raw)
    keep = ((d>=SPEC['range_min']**2) & (d<=SPEC['range_max']**2) &
            (np.einsum('ij,ij->i', base, base)<=SPEC['range_max']**2))
    if FILTER['self_filter']:
        keep &= ~np.all((base>=FILTER['self_min']) & (base<=FILTER['self_max']), axis=1)
    lio = base[keep]
    # Synthetic ground is exactly the calibrated horizontal plane. Keep it
    # for LIO. The obstacle branch removes floor then applies height gates.
    keep = (lio[:,2]>=SPEC['min_height']) & (lio[:,2]<=SPEC['max_height'])
    if FILTER['ground_filter']:
        keep &= np.abs(lio[:,2]) > FILTER['ground_tolerance']
    if FILTER['obstacle_min_clearance']>0.:
        gap = np.maximum(np.abs(lio[:,:2])-np.array(FILTER['self_max'][:2]), 0.)
        keep &= np.linalg.norm(gap,axis=1)>FILTER['obstacle_min_clearance']
    return lio, lio[keep]


def project(cloud):
    """Project in base_link, with one nearest hit per half-open angular bin."""
    ranges = np.full(BINS, np.inf)
    x, y = cloud[:,0], cloud[:,1]
    d = np.hypot(x,y)
    ok = (d>=SPEC['range_min']) & (d<=SPEC['range_max'])
    ids = np.floor((np.arctan2(y,x)+math.pi)/INC).astype(int)%BINS
    np.minimum.at(ranges, ids[ok], d[ok])
    valid = np.isfinite(ranges)
    xy = (np.array([np.cos(ANGLES[valid]),np.sin(ANGLES[valid])])*ranges[valid]).T
    return ranges, xy


def rolling_returns(state,walls,circles,frame,v,w):
    unit=rays(frame)
    depth=_render(state,walls,circles,unit @ LASER_R.T,rolling=(v,w))
    return unit*depth[:,None]


def measure(state, walls, circles, frame=0):
    unit = rays(frame)
    d = _render(state, walls, circles, unit @ LASER_R.T)
    raw = unit*d[:,None]
    lio, cloud = filter_returns(raw)
    ranges, xy = project(cloud)
    return raw, lio, cloud, ranges, xy


def supported(cloud, query=None):
    from scipy.spatial import cKDTree
    points = cloud if query is None else query
    if not len(cloud):
        return np.zeros(len(points), dtype=bool)
    d,_ = cKDTree(cloud).query(points,k=3,distance_upper_bound=.060000001)
    return (d[:,1]>1.e-5) & np.isfinite(d[:,2])


class Frame:
    """Inputs at a control tick. World pose is never reported as odometry."""
    def __init__(self, pose, scan_pose, raw, cloud, ranges, xy, age, pairs, imu):
        self.pose = tuple(pose)
        self.scan_pose = tuple(scan_pose)
        self.raw, self.cloud, self.ranges = raw, cloud, ranges
        self.xy, self.age, self.pairs, self.imu = xy, age, pairs, imu
        self.points = to_map(scan_pose, xy).tolist()

    def diagnostics(self):
        return dict(estimate_x=self.pose[0],estimate_y=self.pose[1],estimate_yaw=self.pose[2],
                    scan_age_s=self.age,registration_pairs=self.pairs,
                    scan_hits=int(np.isfinite(self.ranges).sum()),confirmed_hits=len(self.points))


class Sensor:
    """One instance per independent trajectory. No history crosses resets."""
    def __init__(self, planner, seed=0, delay=None):
        from fw_mini_sim_localization import Imu
        self.planner = planner
        self.imu = Imu(int(seed))
        self.odom = None
        self.age = SPEC['scan_age_s'] if delay is None else float(delay)*PERIOD
        self.history = deque()
        self.evidence = deque(maxlen=2)
        self.stamp = 0.
        self.index = 0
        self.frame = None

    def _at(self, age):
        from fw_mini_sim_localization import interpolate
        t = self.stamp-age
        before = self.history[0]
        for after in self.history:
            if abs(t-after[0]) < 1e-8:
                return after[1:]
            if after[0]>t:
                if before is after:
                    return before[1:]
                f = (t-before[0])/(after[0]-before[0])
                circles = before[3]
                # Coordinates are only interpolated for the same set of
                # primitives. Insertion/deletion is never anticipated.
                if len(circles)==len(after[3]):
                    circles = [((1-f)*a[0]+f*b[0], (1-f)*a[1]+f*b[1], *a[2:])
                               for a,b in zip(circles,after[3])]
                return (interpolate(before[1],after[1],f),interpolate(before[2],after[2],f),circles)
            before = after
        return before[1:]

    def _confirm(self, frame, speed):
        from scipy.spatial import cKDTree
        # Approximate the ROS point-evidence gate on the current scan only.
        xy = np.asarray(frame.points).reshape(-1,2)
        robot = self.planner['robot']
        dual = self.planner.get('dual_ackermann',{})
        if robot['kinematics']!='dual_ackermann' or not self.planner.get('local_avoidance',{}).get('enabled'):
            return
        if len(xy):
            v = abs(speed)
            dist = v*v/(2*dual.get('braking_acceleration',.2))+v*(dual.get('reaction_time',.12)+.3)
            protected = self.planner['collision_threshold']+.02+max(.3*robot['max_speed'][0],dist)
            gap = np.maximum(np.abs(local_xy(frame.pose,xy))-[robot['length']/2,robot['width']/2],0.)
            keep = np.linalg.norm(gap,axis=1)<=protected
            keep |= supported(xy)
            for previous in self.evidence:
                if len(previous):
                    keep |= np.isfinite(cKDTree(previous).query(xy,distance_upper_bound=.060000001)[0])
            if not keep.all():
                idx = np.flatnonzero(~keep)
                # A single planar bin can have independent vertical neighbours.
                ids = cKDTree(frame.cloud[:,:2]).query(frame.xy[idx])[1]
                keep[idx] = supported(frame.cloud, frame.cloud[ids])
            frame.points = xy[keep].tolist()
        self.evidence.append(xy)

    def observe(self, state, walls, circles, motion=(0.,0.), dt=PERIOD, confirm=True):
        from fw_mini_sim_localization import Odometry
        if dt<=0 or not np.isfinite(dt):
            raise ValueError('bad observation interval')
        v,w = motion
        lateral=0.
        if self.planner['robot']['kinematics']=='omni':
            lateral,w=w,0.
        if self.odom is None:
            self.odom = Odometry(state)
            self.odom.last_speed = v
            imu = self.imu.sample(v,w,dt)
        else:
            self.stamp += dt
            imu = self.imu.sample(v,w,dt)
            self.odom.predict(v,imu,dt,lateral)
        self.history.append((self.stamp, np.array(state,float), self.odom.pose.copy(),
                             [tuple(c) for c in circles]))
        while len(self.history)>2 and self.history[1][0]<self.stamp-max(self.age,SPEC['odom_age_s']):
            self.history.popleft()
        age = min(self.age,self.stamp)
        # Before the first complete delayed sample, keep the first frame.
        if self.frame is not None and self.stamp<=self.age:
            self.frame.age = age
            self.frame.pose = tuple(self._at(SPEC['odom_age_s'])[1])
            return self.frame
        source, predicted, objects = self._at(age)
        raw, lio, cloud, ranges, xy = measure(source, walls, objects, self.index)
        pose, pairs = self.odom.map.align(predicted,lio)
        correction = pose-predicted
        self.odom.pose += correction
        for _,_,p,_ in self.history:
            p += correction
        reported = self._at(SPEC['odom_age_s'])[1]
        self.frame = Frame(reported,pose,raw,cloud,ranges,xy,age,pairs,imu)
        if confirm:
            self._confirm(self.frame,v)
        self.index += 1
        return self.frame
