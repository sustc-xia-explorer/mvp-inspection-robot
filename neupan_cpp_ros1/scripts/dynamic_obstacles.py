#!/usr/bin/env python3
"""Seeded moving discs, independent of the robot and absent from the global map.

Bounds constrain disc CENTRES. Quintic waypoint interpolation gives continuous
position/velocity/acceleration, with a bounded peak speed and no teleportation.
The absolute-time interface gives the same motion at different integration rates.
"""
import math
from fw_mini_sim_sensor import SCENE
import random
from bisect import bisect_right


def disc_height(spec):
    # Many archived fixtures encode static furniture as repeated keyframes.
    frames = spec.get('keyframes', [])
    stationary = bool(frames) and len({tuple(k[1:]) for k in frames}) == 1
    default = SCENE['obstacle_height' if stationary else 'pedestrian_height']
    return float(spec.get('height', default))


class MovingDisc:
    def __init__(self, spec, seed, index):
        self.name = str(spec.get('name', 'moving_'+str(index)))
        self.radius = float(spec.get('radius', .18))
        self.height = disc_height(spec)
        self.speed = float(spec.get('max_speed', .12))
        self.bounds = tuple(map(float, spec['bounds']))
        self.pause = tuple(map(float, spec.get('pause_seconds', [0., .6])))
        values = [self.radius,self.height,self.speed,*self.bounds,*self.pause]
        if (not all(math.isfinite(x) for x in values) or min(self.radius,self.height,self.speed)<=0
                or len(self.bounds)!=4 or self.bounds[0]>=self.bounds[1]
                or self.bounds[2]>=self.bounds[3] or len(self.pause)!=2
                or self.pause[0]<0 or self.pause[1]<self.pause[0]):
            raise ValueError('Invalid moving-disc geometry/speed/bounds')
        self.random = random.Random(int(seed)+7919*index)
        # Optional absolute (time, x, y) keyframes are simulator-only.
        # Repeated positions are genuine dwell periods, including at the end.
        self.keyframes = [tuple(map(float,row)) for row in spec.get('keyframes',[])]
        if self.keyframes:
            if (len(self.keyframes)<2 or any(len(k)!=3 or not all(map(math.isfinite,k))
                    or not self.contains(k[1:]) for k in self.keyframes)
                    or self.keyframes[0][0]!=0):
                raise ValueError('Invalid moving-disc keyframes')
            for a,b in zip(self.keyframes,self.keyframes[1:]):
                if b[0]<=a[0] or 1.875*math.dist(a[1:],b[1:])>self.speed*(b[0]-a[0])+1e-10:
                    raise ValueError('Keyframes must advance time within the speed cap')
            self.times=[k[0] for k in self.keyframes]
            self.position=self.keyframes[0][1:]
            self.velocity=(0.,0.)
            self.time=0.
            return
        self.a = tuple(map(float,spec.get('start',self.pick())))
        if len(self.a)!=2 or not self.contains(self.a):
            raise ValueError('Moving-disc start outside centre bounds')
        self.start = 0.
        self.b, self.duration = self.next_segment(self.a)
        self.position, self.velocity = self.a, (0.,0.)
        self.time = 0.

    def contains(self, p):
        x0,x1,y0,y1=self.bounds
        return x0<=p[0]<=x1 and y0<=p[1]<=y1

    def pick(self):
        x0,x1,y0,y1=self.bounds
        return self.random.uniform(x0,x1),self.random.uniform(y0,y1)

    def next_segment(self, a):
        for _ in range(100):
            b=self.pick()
            if math.dist(a,b)>.08:break
        # max(d/du quintic(u)) = 1.875. The speed bound holds even on diagonals.
        duration=max(.5,1.875*math.dist(a,b)/self.speed)
        return b,duration

    def update(self, elapsed):
        elapsed=float(elapsed)
        if not math.isfinite(elapsed) or elapsed<self.time-1e-8:
            raise ValueError('Dynamic simulation time must be finite and nondecreasing')
        if self.keyframes:
            i=max(0,min(len(self.times)-2,bisect_right(self.times,elapsed)-1))
            self.start,*a=self.keyframes[i]
            self.a,self.b=tuple(a),self.keyframes[i+1][1:]
            self.duration=self.times[i+1]-self.start
        while not self.keyframes and elapsed>self.start+self.duration:
            self.start+=self.duration
            if self.a!=self.b:
                self.a=self.b
                self.duration=self.random.uniform(*self.pause)
                if self.duration>1e-8:continue
            self.b,self.duration=self.next_segment(self.a)
        u=max(0.,min(1.,(elapsed-self.start)/self.duration))
        f=u*u*u*(10.+u*(-15.+6.*u))
        df=30.*u*u*(1.-u)*(1.-u)/self.duration
        self.position=tuple(a+f*(b-a) for a,b in zip(self.a,self.b))
        self.velocity=tuple(df*(b-a) for a,b in zip(self.a,self.b))
        self.time=elapsed


class TriggeredDisc:
    """Simulator-only pedestrian whose motion starts from an observed vehicle
    distance and predicted meeting time.  The trigger uses the simulator's
    vehicle state; no ground truth is sent to the planner.  Trajectories are
    piecewise quintic, continuous, and bounded by max_speed (1.875*d/t)."""

    def __init__(self, spec, seed, index, events):
        self.name = str(spec.get('name', 'triggered_' + str(index)))
        self.radius = float(spec.get('radius', .18))
        self.height = disc_height(spec)
        self.speed = float(spec.get('max_speed', .4))
        self.bounds = tuple(map(float, spec['bounds']))
        self.start = tuple(map(float, spec.get('start', spec['bounds'][:2])))
        trigger = dict(spec.get('trigger') or {})
        self.mode = str(trigger.get('mode', 'yield_on_approach'))
        if self.mode not in ('yield_on_approach', 'stop_then_yield'):
            raise ValueError('Unknown trigger mode: ' + self.mode)
        values = [self.radius, self.height, self.speed, *self.bounds, *self.start]
        if (not all(math.isfinite(x) for x in values) or
                min(self.radius, self.height, self.speed) <= 0 or
                len(self.bounds) != 4 or self.bounds[0] >= self.bounds[1] or
                self.bounds[2] >= self.bounds[3] or not self.contains(self.start)):
            raise ValueError('Invalid triggered-disc geometry/speed/bounds')
        self.station = float(trigger.get('station_x', 0.0))
        self.side = float(trigger.get('side_offset_m', .34))
        self.pass_x = float(trigger.get('pass_x_m', -1.5))
        self.max_trigger_distance = float(trigger.get('max_trigger_distance_m', 4.0))
        self.lead_s = float(trigger.get('trigger_lead_s', 0.0))
        self.hold_s = float(trigger.get('hold_s', 3.0))
        self.stop_x_offset = float(trigger.get('stop_x_offset_m', .55))
        self.side_adaptive = bool(trigger.get('side_adaptive', False))
        self.min_vehicle_lateral = float(trigger.get('min_vehicle_lateral_m', .05))
        self.stop_on_vehicle_side = bool(trigger.get('stop_on_vehicle_side', False))
        self.release_after_stop_s = float(trigger.get('release_after_stop_s', 0.5))
        self.max_hold_s = float(trigger.get('hold_s', 12.0))
        self.events = events
        self.position = self.start
        self.velocity = (0., 0.)
        self.time = 0.0
        self.triggered = False
        self.trigger_time = None
        self.segments = []
        self.phase = 'waiting'
        self.yield_side = None
        self.stop_point = None
        self.released = False
        self.stopped_s = 0.0
        self.last_update_t = None
        self.approach_end = None
        self.stop_x = None

    def contains(self, p):
        x0, x1, y0, y1 = self.bounds
        return x0 <= p[0] <= x1 and y0 <= p[1] <= y1

    def _duration(self, a, b):
        distance = math.dist(a, b)
        return 0.0 if distance <= 1e-9 else 1.875 * distance / self.speed

    def _chosen_side(self, vehicle_y):
        if self.side_adaptive and vehicle_y is not None:
            if abs(vehicle_y) > 1e-9:
                return -math.copysign(abs(self.side), vehicle_y)
        return self.side

    def _plan(self, elapsed, p0, vehicle_y=None):
        segments = []
        t = elapsed
        side = self._chosen_side(vehicle_y)

        def add(a, b, hold=0.0):
            nonlocal t
            duration = hold if hold > 0 else self._duration(a, b)
            if duration > 1e-9:
                segments.append((t, t + duration, tuple(a), tuple(b)))
                t += duration
            return b

        if self.mode == 'yield_on_approach':
            p_side = (p0[0], side)
            add(p0, p_side)
            add(p_side, (self.pass_x, side))
            add((self.pass_x, side), (self.pass_x, side), hold=5.0)
            stop_lane = None
        else:
            stop_x = self.station + self.stop_x_offset
            lane = p0[1]
            if self.stop_on_vehicle_side and vehicle_y is not None:
                lane = min(max(float(vehicle_y), self.bounds[2] + 0.02),
                           self.bounds[3] - 0.02)
            stop_lane = lane
            self.stop_x = stop_x
            self.stop_point = (stop_x, lane)
            add(p0, self.stop_point)
            self.approach_end = segments[-1][1] if segments else elapsed
        return segments, side, stop_lane

    def _ped_time_to_target(self):
        if self.mode == 'yield_on_approach':
            lateral = abs(self.side - self.start[1])
            longitudinal = abs(self.start[0] - self.station)
            return (1.875 / self.speed) * (lateral + longitudinal)
        stop_x = self.station + self.stop_x_offset
        return (1.875 / self.speed) * math.hypot(
            self.start[0] - stop_x, 0.30)

    def _maybe_trigger(self, elapsed, vehicle):
        if vehicle is None:
            return
        try:
            x = float(vehicle['x'])
            y = float(vehicle['y'])
            yaw = float(vehicle.get('yaw', 0.0))
            v = float(vehicle.get('v', 0.0))
        except (KeyError, TypeError, ValueError):
            return
        vx = v * math.cos(yaw)
        if vx <= 0.02:
            return
        station_target = self.station
        if self.mode == 'stop_then_yield':
            station_target = self.station + self.stop_x_offset
        if x >= station_target:
            return
        t_car = (station_target - x) / vx
        distance = math.hypot(self.start[0] - x, self.start[1] - y)
        t_ped = self._ped_time_to_target()
        if t_car > t_ped + self.lead_s + 1e-9:
            return
        if distance > self.max_trigger_distance + 1e-9:
            return
        if self.side_adaptive and abs(y) < self.min_vehicle_lateral:
            return
        self.triggered = True
        self.trigger_time = elapsed
        self.segments, side, stop_lane = self._plan(elapsed, self.start, y)
        self.yield_side = side
        event = dict(
            name=self.name, mode=self.mode, trigger_time=elapsed,
            vehicle_x=x, vehicle_y=y, vehicle_yaw=yaw, vehicle_v=v,
            vehicle_vx=vx, vehicle_distance=distance,
            vehicle_time_to_start=float(t_car),
            pedestrian_time_to_target=float(t_ped),
            side_offset_m=self.side, side_offset_y=side,
            stop_lane_y=stop_lane,
            side_adaptive=self.side_adaptive, station_x=self.station,
            stop_x_offset_m=(self.stop_x_offset
                             if self.mode == 'stop_then_yield' else None),
            hold_s=(self.hold_s if self.mode == 'stop_then_yield' else None),
            release_after_stop_s=(self.release_after_stop_s
                                  if self.mode == 'stop_then_yield' else None))
        self.events.append(event)
        self.phase = ('approaching' if self.mode == 'stop_then_yield'
                      else 'triggered')

    def _release(self, elapsed):
        side = self.yield_side
        stop_x = self.stop_x
        p_stop = self.stop_point
        segments = []
        t = elapsed

        def add(a, b, hold=0.0):
            nonlocal t
            duration = hold if hold > 0 else self._duration(a, b)
            if duration > 1e-9:
                segments.append((t, t + duration, tuple(a), tuple(b)))
                t += duration

        p_side = (stop_x, side)
        add(p_stop, p_side)
        add(p_side, (self.pass_x, side))
        add((self.pass_x, side), (self.pass_x, side), hold=5.0)
        self.segments.extend(segments)
        self.released = True
        self.phase = 'yielding'
        self.events.append(dict(
            name=self.name, mode='yield_start', time=elapsed,
            side_offset_y=side,
            hold_duration=(None if self.approach_end is None
                           else elapsed - self.approach_end)))

    def update(self, elapsed, vehicle=None):
        elapsed = float(elapsed)
        if not math.isfinite(elapsed) or elapsed < self.time - 1e-8:
            raise ValueError('Dynamic simulation time must be finite and nondecreasing')
        if not self.triggered:
            self._maybe_trigger(elapsed, vehicle)
        if not self.triggered:
            self.position = self.start
            self.velocity = (0., 0.)
            self.time = elapsed
            self.last_update_t = elapsed
            return
        if self.mode == 'stop_then_yield' and not self.released:
            dt = 0.0 if self.last_update_t is None else elapsed - self.last_update_t
            speed = 1.0
            if vehicle is not None:
                try:
                    speed = abs(float(vehicle.get('v', 1.0)))
                except (TypeError, ValueError):
                    speed = 1.0
            if self.approach_end is not None and elapsed >= self.approach_end:
                if speed < 0.01:
                    self.stopped_s += dt
                else:
                    self.stopped_s = 0.0
                if (self.stopped_s >= self.release_after_stop_s or
                        elapsed - self.approach_end >= self.max_hold_s):
                    self._release(elapsed)
        self.last_update_t = elapsed
        segment = self.segments[-1]
        for item in self.segments:
            if elapsed <= item[1] + 1e-12:
                segment = item
                break
        start, end, a, b = segment
        duration = max(end - start, 1e-12)
        u = max(0., min(1., (elapsed - start) / duration))
        f = u * u * u * (10. + u * (-15. + 6. * u))
        df = 30. * u * u * (1. - u) * (1. - u) / duration
        self.position = tuple(a[k] + f * (b[k] - a[k]) for k in range(2))
        self.velocity = tuple(df * (b[k] - a[k]) for k in range(2))
        self.time = elapsed


class DynamicObstacles:
    def __init__(self, options=None):
        options=options or {}
        self.seed=int(options.get('seed',20261210))
        self.events=[]
        self.discs=[]
        for i,s in enumerate(options.get('objects',[])):
            if 'trigger' in s:
                self.discs.append(TriggeredDisc(s,self.seed,i,self.events))
            else:
                self.discs.append(MovingDisc(s,self.seed,i))
        self.time=0.

    def update(self, elapsed, vehicle=None):
        for disc in self.discs:
            if isinstance(disc, TriggeredDisc):
                disc.update(elapsed, vehicle)
            else:
                disc.update(elapsed)
        self.time=float(elapsed)

    def circles(self):
        return [(*d.position,d.radius) for d in self.discs]

    def surfaces(self):
        return [(*d.position,d.radius,d.height) for d in self.discs]

    def rows(self):
        return [dict(time=self.time,name=d.name,x=d.position[0],y=d.position[1],
                     vx=d.velocity[0],vy=d.velocity[1],radius=d.radius,height=d.height)
                for d in self.discs]
