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
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from fw_mini_fusion import Fusion, ranges_from_values, SCAN_MIN_Z, SCAN_MAX_Z
from fw_mini_sim_a22 import VirtualA22


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT/'config'
TF_PATH = ROOT/'launch/fw_mini_tf.launch'
PROFILE = CONFIG/'fw_mini_sim_sensor.yaml'
PERCEPTION = CONFIG/'fw_mini_perception.yaml'
SPEC = yaml.safe_load(PROFILE.read_text())
FILTER = yaml.safe_load(PERCEPTION.read_text())
FUSION_FILES = [CONFIG/'fw_mini_ultrasonic.yaml', CONFIG/'fw_mini_fusion.yaml']
FUSION = {k: v for f in FUSION_FILES for k, v in yaml.safe_load(f.read_text()).items()}
DIRECTIONS = CONFIG/SPEC['directions']
LIO = dict(SPEC['lio'], blind=SPEC['range_min'], det_range=SPEC['range_max'],
           extrinsic_T=FILTER['lidar_to_body_translation'], extrinsic_R=FILTER['lidar_to_body_rotation'])
PERIOD = 1./SPEC['rate']
N = round(PERIOD*SPEC['points_per_second'])
BINS = SPEC['beams']
INC = SPEC['angle_increment']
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
if (not SPEC['ultrasound']['enabled'] or
        any(SHAPE[k] != FUSION['body_'+k+'_m'] for k in ('length', 'width', 'height')) or
        (SPEC['min_height'], SPEC['max_height']) != (SCAN_MIN_Z, SCAN_MAX_Z) or
        (SPEC['range_min'], SPEC['range_max']) != (FILTER['sensor_min_range'], FILTER['max_range']) or
        math.ceil(math.tau/INC) != BINS):
    raise ValueError('Simulation and FW-mini perception calibration disagree')
if not (N % SPEC['channels'] == 0 and SPEC['channels'] == LIO['scan_line'] and
        len(SPEC['vertical_deg']) == 2 and -90 < SPEC['vertical_deg'][0] < SPEC['vertical_deg'][1] < 90 and
        0 < SPEC['range_min'] < SPEC['range_max'] and
        0 <= SPEC['physical_blind'] < SPEC['range_max'] and
        np.allclose(np.asarray(FILTER['self_max'])[:2]*2, [SHAPE['length'], SHAPE['width']])):
    raise ValueError('inconsistent FW-mini simulation profile')


def check_pause():
    # Respect the same operator stop marker as the ROS indoor suite.
    marker = Path(os.environ.get('NEUPAN_STOP_FILE', ROOT.parent/'STOP_SIMULATION'))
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
    files = [PROFILE, PERCEPTION, TF_PATH, DIRECTIONS, Path(__file__), *FUSION_FILES,
             Path(__file__).with_name('fw_mini_fusion.py'),
             Path(__file__).with_name('fw_mini_ultrasonic_cloud.py'),
             Path(__file__).with_name('fw_mini_sim_a22.py'),
             Path(__file__).with_name('fw_mini_sim_localization.py'),
             Path(__file__).with_name('dynamic_obstacles.py')]
    return {f.name: hashlib.sha256(f.read_bytes()).hexdigest() for f in files}


def metadata():
    return dict(sensor=sensor_config(), profile=SPEC, tf=TF, lio=LIO,
                calibration_sha256=fingerprint(), localization='imu_wheel_local_scan_matching',
                ground_truth_pose_for_control=False, ultrasound=SPEC['ultrasound']['enabled'],
                fusion='fw_mini_fusion.Fusion', fusion_config={k:v for k,v in FUSION.items() if k!='device'})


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
    x, y, z = cloud[:, :3].astype(float, copy=False).T
    d = np.hypot(x,y)
    ok = ((d>=SPEC['range_min']) & (d<=SPEC['range_max']) &
          (z>=SPEC['min_height']) & (z<=SPEC['max_height']))
    ids = np.floor((np.arctan2(y,x)+math.pi)/INC).astype(int)%BINS
    np.minimum.at(ranges, ids[ok], d[ok])
    valid = np.isfinite(ranges)
    xy = (np.array([np.cos(ANGLES[valid]),np.sin(ANGLES[valid])])*ranges[valid]).T
    return ranges, xy


def rolling_returns(state,walls,circles,frame,v,w):
    unit=rays(frame)
    depth=_render(state,walls,circles,unit @ LASER_R.T,rolling=(v,w))
    return unit*depth[:,None]


def lidar(state, walls, circles, frame):
    unit = rays(frame)
    d = _render(state, walls, circles, unit @ LASER_R.T)
    raw = unit*d[:,None]
    lio, cloud = filter_returns(raw)
    return raw, lio, cloud


def planar(pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.array([[c,-s,0,pose[0]], [s,c,0,pose[1]], [0,0,1,0], [0,0,0,1]])


def lidar_fields(cloud):
    return np.column_stack((cloud, np.full(len(cloud),30.), supported(cloud))).astype('<f4')


def measure(state, walls, circles, frame=0):
    """Single snapshot for geometry checks. Trajectories use Sensor.observe."""
    raw, lio, cloud = lidar(state, walls, circles, frame)
    values = VirtualA22(SPEC, FUSION).sample(0.,state,walls,circles)
    origin = np.eye(4)
    echo = (0., origin, *ranges_from_values(values))
    fused, _ = Fusion(FUSION).update(lidar_fields(cloud), 0., origin, echo, (0.,0.,0.))
    ranges, xy = project(fused)
    return raw, lio, fused[:,:3].astype(float), ranges, xy


def supported(cloud, query=None):
    from scipy.spatial import cKDTree
    points = cloud if query is None else query
    if not len(cloud):
        return np.zeros(len(points), dtype=bool)
    d,_ = cKDTree(cloud).query(points,k=3,distance_upper_bound=.060000001)
    return (d[:,1]>1.e-5) & np.isfinite(d[:,2])


class Frame:
    """Inputs at a control tick. World pose is never reported as odometry."""
    def __init__(self, pose, scan_pose, raw, cloud, ranges, xy, age, pairs, imu, fused, stats):
        self.pose = tuple(pose)
        self.scan_pose = tuple(scan_pose)
        self.raw, self.cloud, self.ranges = raw, cloud, ranges
        self.fused_cloud, self.fusion_stats = fused, stats
        self.xy, self.age, self.pairs, self.imu = xy, age, pairs, imu
        self.points = to_map(scan_pose, xy).tolist()

    def diagnostics(self):
        return dict(estimate_x=self.pose[0],estimate_y=self.pose[1],estimate_yaw=self.pose[2],
                    scan_age_s=self.age,registration_pairs=self.pairs,
                    lidar_points=len(self.cloud), fused_points=len(self.fused_cloud),
                    history_points=self.fusion_stats.get('retained',0),
                    a22_points=self.fusion_stats.get('axial',0),
                    a22_ground=self.fusion_stats.get('ground_projected',0),
                    echo_age_s=self.fusion_stats.get('echo_age_s',-1.),
                    scan_hits=int(np.isfinite(self.ranges).sum()),confirmed_hits=len(self.points))


class Sensor:
    """One instance per independent trajectory. No history crosses resets."""
    def __init__(self, planner, seed=0, delay=None, external_fusion=False):
        from fw_mini_sim_localization import Imu
        self.planner = planner
        self.imu = Imu(int(seed))
        self.odom = None
        self.age = SPEC['scan_age_s'] if delay is None else float(delay)*PERIOD
        # ROS cloud mode passes observations to the exact same class in its
        # own node. Never apply fusion twice, or use sonar to estimate pose.
        self.fusion = None if external_fusion else Fusion(FUSION)
        self.probes = None if external_fusion else VirtualA22(SPEC, FUSION)
        self.echoes = deque()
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
            stamp = self.stamp-frame.age
            for t,previous in self.evidence:
                if 0 < stamp-t <= .3+1e-8 and len(previous):
                    keep |= np.isfinite(cKDTree(previous).query(xy,distance_upper_bound=.060000001)[0])
            if not keep.all():
                # Mirror supportedScanBins: only same-stamp measured LiDAR
                # with matching bin and range can contribute 3-D support.
                native = frame.fused_cloud[:len(frame.cloud)]
                x,y = native[native[:,4]>=.5,:2].astype(float).T
                a = np.arctan2(y,x)
                bins = np.floor((a+math.pi)/INC).astype(int)
                r = np.hypot(x,y)
                match = np.zeros(BINS, dtype=bool)
                for offset in (-1,0,1):
                    b = np.clip(bins+offset, 0, BINS-1)
                    valid = (abs(ANGLES[b]-a)<=1.1*INC) & (abs(frame.ranges[b]-r)<.02)
                    match[b[valid]] = True
                keep |= match[np.isfinite(frame.ranges)]
            frame.points = xy[keep].tolist()
        self.evidence.append((self.stamp-frame.age, xy))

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
        if self.probes:
            packet = self.probes.sample(self.stamp, state, walls, circles)
            if packet is not None:
                self.echoes.append((self.stamp, ranges_from_values(packet)))
        ttl = self.age + FUSION['timeout_s']
        while self.echoes and self.echoes[0][0] < self.stamp-ttl:
            self.echoes.popleft()
        while len(self.history)>2 and self.history[1][0]<self.stamp-max(ttl,SPEC['odom_age_s']):
            self.history.popleft()
        age = min(self.age,self.stamp)
        # Before the first complete delayed sample, keep the first frame.
        if self.frame is not None and self.stamp<=self.age:
            self.frame.age = age
            self.frame.pose = tuple(self._at(SPEC['odom_age_s'])[1])
            return self.frame
        source, predicted, objects = self._at(age)
        raw, lio, cloud = lidar(source, walls, objects, self.index)
        pose, pairs = self.odom.map.align(predicted,lio)
        correction = pose-predicted
        self.odom.pose += correction
        for _,_,p,_ in self.history:
            p += correction
        reported = self._at(SPEC['odom_age_s'])[1]
        if self.fusion:
            stamp = self.stamp-age
            echo = next(((t,planar(self._at(self.stamp-t)[1]),*readings)
                         for t,readings in reversed(self.echoes) if t<=stamp), None)
            fused, stats = self.fusion.update(lidar_fields(cloud), stamp, planar(pose), echo, (0.,0.,0.))
            ranges, xy = project(fused)
        else:
            # Only the ROS cloud adapter consumes this branch.
            fused, stats = np.empty((0,8)), {}
            ranges, xy = np.full(BINS, np.inf), np.empty((0,2))
        self.frame = Frame(reported,pose,raw,cloud,ranges,xy,age,pairs,imu,fused,stats)
        if confirm and self.fusion:
            self._confirm(self.frame,v)
        self.index += 1
        return self.frame
