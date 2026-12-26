#!/usr/bin/env python3
"""Four-wheel steering timing model for LOCAL simulation.

Body controls are center [forward velocity, yaw rate]. Large steering changes
brake before slewing; zero commands hold wheel angles. Translation never reverses.
"""
from collections import deque
import math


# FW-mini, 2026-12-25. Fixed simulation assumptions, independent of the
# planner's reaction_time and the sensor timestamps. No whole-tick queue.
ACCELERATION_MS = 70
DECELERATION_MS = 50
STEERING_MS = 140


def simulation_timing(finite=True):
    return dict(command_lag_ticks=0, actuator_delay_s=dict(
        acceleration=ACCELERATION_MS / 1000 if finite else 0.,
        deceleration=DECELERATION_MS / 1000 if finite else 0.,
        steering=STEERING_MS / 1000 if finite else 0.))


class CommandDelay:
    """Apply changes at simulated deadlines, including inside a 20 ms tick."""
    def __init__(self):
        self.ns = 0
        self.last = (0., 0.)
        self.speed = self.curvature = 0.
        self.linear = deque()
        self.steering = deque()

    def _schedule(self, queue, delay_ms, value):
        due = self.ns + delay_ms * 1_000_000
        # A shorter braking delay may overtake a pending acceleration.
        # An older speed must never reappear after a newer stop.
        while queue and queue[-1][0] >= due:
            queue.pop()
        queue.append((due, value))

    def segments(self, speed, yaw_rate, dt):
        # Delay steering geometry independently of longitudinal velocity.
        # Mixing an old yaw rate with a newer, lower speed could request an
        # impossible steering angle. Zero speed never commands a pivot.
        if speed < .001:
            speed = curvature = 0.
        else:
            curvature = yaw_rate / speed
        if speed != self.last[0]:
            delay = ACCELERATION_MS if speed > self.last[0] else DECELERATION_MS
            self._schedule(self.linear, delay, speed)
        if curvature != self.last[1]:
            self._schedule(self.steering, STEERING_MS, curvature)
        self.last = speed, curvature
        end = self.ns + max(1, round(dt * 1e9))
        while self.ns < end:
            if self.linear and self.linear[0][0] <= self.ns:
                self.speed = self.linear.popleft()[1]
            if self.steering and self.steering[0][0] <= self.ns:
                self.curvature = self.steering.popleft()[1]
            boundary = end
            if self.linear:
                boundary = min(boundary, self.linear[0][0])
            if self.steering:
                boundary = min(boundary, self.steering[0][0])
            duration = (boundary - self.ns) / 1e9
            self.ns = boundary
            yield (self.speed, self.speed * self.curvature), duration


def wheel_commands(control, limits):
    v,w=control;length=limits.get('axle_distance',.350);track=limits.get('track_width',.250)
    result=[]
    for x,y in ((length/2,track/2),(length/2,-track/2),(-length/2,track/2),(-length/2,-track/2)):
        vx,vy=v-w*y,w*x
        speed=math.hypot(vx,vy);angle=math.atan2(vy,vx) if speed>1e-12 else 0.
        if angle>math.pi/2:angle-=math.pi;speed=-speed
        if angle<-math.pi/2:angle+=math.pi;speed=-speed
        result.append((angle,speed))
    return result


class DualAckermannPlant:
    def __init__(self, robot, *, legacy_replay=False):
        self.robot=robot;self.limits=robot.get('dual_ackermann',{})
        self.legacy_replay = legacy_replay
        self.reset()

    def reset(self):
        self.delay = CommandDelay()
        self.control=(0.,0.);self.acceleration=[0.,0.];self.steering=[0.]*4
        self.wheel_speed=[0.]*4;self.aligning=False;self.phase='stopped'

    def apply(self, request, yaw, dt, emergency=False):
        if dt<=0 or not math.isfinite(dt):raise ValueError('invalid dt')
        if emergency:
            self.delay = CommandDelay()
            self.control=(0.,0.);self.acceleration=[0.,0.];self.wheel_speed=[0.]*4;return self.control
        if not all(math.isfinite(x) for x in request):raise ValueError('invalid four-wheel command')
        desired=[max(0.,min(self.robot['max_speed'][0],request[0])),
                 max(-self.robot['max_speed'][1],min(self.robot['max_speed'][1],request[1]))]
        if self.legacy_replay:
            return self._advance(desired, dt)
        for command, duration in self.delay.segments(*desired, dt):
            self._advance(command, duration)
        return self.control

    def _advance(self, desired, dt):
        if desired[0]<.001:
            desired=[0.,0.]
            targets=self.steering[:]
        else:
            targets=[p[0] for p in wheel_commands(desired,self.limits)]
        limit=self.limits.get('steering_limit',1.1344640138)
        if any(abs(x)>limit+1e-6 for x in targets):raise ValueError('unreachable wheel steering')
        errors=[a-b for a,b in zip(targets,self.steering)]
        moving=abs(self.control[0])>.003 or abs(self.control[1])>.008
        if max(map(abs,errors))>math.radians(12.):self.aligning=True
        if self.aligning and moving:
            desired=[0.,0.];self.phase='brake_for_steering'
        else:
            step=self.limits.get('steering_rate',.8)*dt
            self.steering=[a+max(-step,min(step,e)) for a,e in zip(self.steering,errors)]
            error=max(abs(a-b) for a,b in zip(targets,self.steering))
            if self.aligning and error>math.radians(2.):
                desired=[0.,0.];self.phase='steering_alignment'
            else:
                self.aligning=False;self.phase='moving' if abs(desired[0])+abs(desired[1])>1e-10 else 'stopped'
        orbit=math.hypot(self.limits.get('axle_distance',.35)/2,self.limits.get('track_width',.25)/2)
        bound=desired[0]+orbit*abs(desired[1]);cap=self.limits.get('wheel_speed_limit',.25)
        if bound>cap:desired=[x*cap/bound for x in desired]
        output=[]
        for i,(current,target,amax,jmax) in enumerate(zip(self.control,desired,self.robot['max_acce'],
                [self.limits.get('linear_jerk',.6),self.limits.get('angular_jerk',1.5)])):
            error=target-current;a=self.acceleration[i];sign=1. if error>=0 else -1.
            # Begin reducing acceleration before it would overshoot the target
            # velocity; unlike a direct clamp this preserves normal stop ramps.
            aligned=a*sign
            braking_distance=max(0.,aligned)**2/(2*jmax)+max(0.,aligned)*dt
            wanted=0. if abs(error)<=braking_distance else math.copysign(amax,error)
            next_a=max(-amax,min(amax,max(a-jmax*dt,min(a+jmax*dt,wanted))))
            value=current+next_a*dt
            if abs(error)<2*jmax*dt*dt and abs(next_a)<=2*jmax*dt:
                value=target;next_a=0.
            if i==0 and value<0.:
                value=0.;next_a=(value-current)/dt
            cap=self.robot['max_speed'][i]
            bounded=max(0. if i==0 else -cap,min(cap,value))
            if bounded!=value:
                value=bounded;next_a=(value-current)/dt
            output.append(value);self.acceleration[i]=next_a
        # Independent slew on v and w must not leave yaw at standstill.
        if output[0]<.001:
            output[1]=0.
            self.acceleration[1]=0.
        wheel_bound=output[0]+orbit*abs(output[1])
        if wheel_bound>self.limits.get('wheel_speed_limit',.25):
            ratio=self.limits.get('wheel_speed_limit',.25)/wheel_bound
            output=[x*ratio for x in output]
            self.acceleration=[(value-old)/dt for value,old in zip(output,self.control)]
        self.control=tuple(output)
        self.wheel_speed=[p[1] for p in wheel_commands(self.control,self.limits)]
        return self.control
