"""Map-frame terminal approach and direct-goal route selection for the real 2861 transport."""
from collections import deque
import math
import numpy as np
from scipy.spatial import cKDTree


def body(points, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (points - pose[:2]) @ np.array([[c, -s], [s, c]])


class BodyYawRate:
    """Resolve the Livox gyro about vehicle Z. The bridge always retains raw CAN."""
    def __init__(self, settings):
        self.settings = settings
        self.axis = None
        self.bias = None
        self.rest = deque(maxlen=512)
        self.samples = deque(maxlen=32)
        self.last_stamp = None
        self.reason = "missing_imu"

    def mount(self, xyzw):
        # body_T_base rotates base Z into the built-in IMU's coordinates.
        norm = math.hypot(*xyzw)
        if not .99 < norm < 1.01:
            return
        x, y, z, w = (v/norm for v in xyzw)
        self.axis = (2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y))

    def reject(self, reason):
        self.rest.clear()
        self.samples.clear()
        self.reason = reason

    def observe(self, stamp, now, frame, gyro, accel, parked):
        if self.axis is None:
            return self.reject("mount_unavailable")
        if frame != self.settings["frame"] or not all(map(math.isfinite, (*gyro, *accel))):
            return self.reject("invalid_imu")
        if not -.005 <= now-stamp <= self.settings["max_age_s"] or stamp <= 0.:
            return self.reject("invalid_imu_stamp")
        if self.last_stamp is not None:
            dt = stamp-self.last_stamp
            if dt <= 0.:
                return self.reject("repeated_imu_stamp")
            if dt > self.settings["max_age_s"]:
                self.reject("imu_gap")
        self.last_stamp = stamp
        if math.hypot(*gyro) > 2.:
            return self.reject("gyro_outlier")
        wz = sum(a*b for a,b in zip(self.axis, gyro))
        self.samples.append((stamp,wz))
        while self.samples and stamp-self.samples[0][0] > self.settings["average_s"]:
            self.samples.popleft()
        # Never learn the bias from an apparent chassis zero while driving.
        if not parked or math.hypot(*gyro) > .04:
            self.rest.clear()
            return
        gravity = math.hypot(*accel)
        if (not (.8 <= gravity <= 1.2 or 8. <= gravity <= 12.)
                or sum(a*b for a,b in zip(self.axis, accel)) < .98*gravity):
            return self.reject("mount_mismatch")
        self.rest.append((stamp,wz))
        if stamp-self.rest[0][0] >= self.settings["bias_window_s"]:
            rates = np.array([u for _,u in self.rest])
            if len(rates) >= 100 and rates.std() < .006 and abs(rates.mean()) < .02:
                self.bias = float(rates.mean())
            self.rest.clear()

    def resolve(self, stamp, speed, chassis):
        fields = dict(yaw_source="chassis", yaw_can_rad_s=chassis, yaw_bias_rad_s=self.bias)
        reason = None
        if not self.samples:
            reason = self.reason
        elif self.bias is None:
            reason = "bias_pending"
        elif not -.005 <= stamp-self.samples[-1][0] <= self.settings["max_age_s"]:
            reason = "stale_imu"
        elif len(self.samples) < 3:
            reason = "imu_warmup"
        if reason:
            fields.update(yaw_fallback=reason, yaw_used_rad_s=chassis)
            return chassis, fields
        rate = sum(v for _,v in self.samples)/len(self.samples)-self.bias
        fields.update(yaw_source="livox_imu", yaw_imu_rad_s=rate,
                      yaw_age_s=stamp-self.samples[-1][0])
        # A quiet gyro cannot turn a moving chassis report into a standstill.
        if abs(speed)<.01 and abs(chassis) >= .01 and abs(chassis)>abs(rate):
            rate = chassis
            fields.update(yaw_source="chassis", yaw_fallback="standstill_check")
        fields["yaw_used_rad_s"] = rate
        return rate, fields


class FieldSupervisor:
    """One instance per planner, surviving brief sensor dropouts and replans."""
    def __init__(self, config, direct):
        self.f = config["field"]
        robot, dual = config["robot"], config["dual_ackermann"]
        self.half = np.array([robot["length"], robot["width"]]) / 2.
        self.radius = config["ipath"]["arrive_threshold"]
        self.speed = robot["max_speed"][0]
        self.turn_rate = robot["max_speed"][1]
        tangent = math.tan(dual["rolling_steering_limit"])
        self.curvature = tangent / (.5 * (dual["axle_distance"] + dual["track_width"] * tangent))
        self.direct = direct
        self.revision = self.last_tf = self.last_scan = None
        self.released = -math.inf
        self.was_stopped = False
        if not (config["collision_threshold"] <= self.f["replan_obstacle_margin"] < self.f["detour_clearance"]):
            raise ValueError("invalid detour margins")

    def route(self, revision, path):
        if self.revision == revision:
            return
        self.revision = revision
        p = np.array([entry[:2] for entry in path])
        self.goal = p[-1]
        # Keep the original approach plane even if the last leg is re-anchored.
        delta = self.goal - p[:-1]
        lengths = np.linalg.norm(delta, axis=1)
        candidates = np.flatnonzero(lengths >= min(.45, lengths.max()))
        if lengths.max() < 1e-6:
            raise ValueError("degenerate_route")
        self.normal = delta[candidates[-1]] / lengths[candidates[-1]]
        self.path = p
        self.remaining = np.r_[np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1)[::-1])[::-1], 0.]
        self.best = math.inf
        self.reason = None
        self.reanchored = self.retried = self.bypass = False
        self.witness = deque(maxlen=6)
        self.next_search = -math.inf
        self.detour = None
        self.detour_count = self.off_path = self.blocked = 0
        self.progress = deque(maxlen=60)
        self.detour_reason = "none"
        self.detour_offset = 0.
        self.low_progress_origin = None
        self.stationary = self.diverging = 0
        self.previous_tf = None
        self.status = {}

    def _terminal(self, pose, motion, path, stamp, tf_stamp):
        vector = self.goal - pose[:2]
        distance = float(np.linalg.norm(vector))
        beyond = -float(vector @ self.normal)
        x, y = body(self.goal, pose)
        self.status = dict(goal_distance_m=round(distance, 4), past_goal_m=round(beyond, 4))
        if self.previous_tf is not None:
            dt = tf_stamp - self.previous_tf[0]
            old = self.previous_tf[1]
            dyaw = math.remainder(pose[2]-old[2], 2.*math.pi)
            if (dt < 0. or np.linalg.norm(pose[:2]-old[:2]) > self.f["maximum_pose_jump"]+self.speed*dt
                    or abs(dyaw) > .4 + self.turn_rate*dt):
                self.reason = "localization_jump_hold"
        self.previous_tf = (tf_stamp, pose.copy())
        if tf_stamp != self.last_tf:
            self.stationary = self.stationary + 1 if abs(motion[0]) < .01 and abs(motion[1]) < .025 else 0
            self.last_tf = tf_stamp
        # A path that comes near the goal before its final leg must not be cut.
        final_leg = self.direct or self.remaining[np.argmin(np.linalg.norm(self.path-pose[:2], axis=1))] < 1.25
        if not final_leg:
            return None
        self.best = min(self.best, distance)
        if distance > self.radius and beyond > 0. and self.reason is None:
            self.diverging = self.diverging + 1 if distance > self.best+self.f["miss_growth"] and x < 0. else 0
            if self.diverging >= 2 or beyond >= self.f["maximum_overrun"]:
                self.reason = "goal_missed_hold"
                self.stationary = 0
        else:
            self.diverging = 0
        # Retry only a forward-reachable direct approach, never reverse, spin or
        # cut through a saved-map route. An infeasible miss needs a new goal.
        reachable = (distance > self.radius and x > .5*distance
                     and 2.*abs(y) <= .9*self.curvature*distance**2)
        if self.direct and self.reason == "goal_missed_hold" and self.stationary >= 3:
            if reachable and not self.retried and not self.was_stopped:
                self.reason = None
                self.retried = self.reanchored = True
                self.best = distance
                self.normal = vector / distance
                self.released = stamp
                return (tuple(pose), path[-1])
        lateral = abs(vector[0]*self.normal[1] - vector[1]*self.normal[0])
        if (self.direct and not self.reason and not self.reanchored and not self.was_stopped and not self.bypass
                and reachable and lateral > .14 and distance <= self.f["reanchor_range"] and beyond < -.2):
            self.reanchored = True
            return (tuple(pose), path[-1])
        return None

    def _replan_reason(self, pose, points, stamp):
        """Check the remaining curve, without allowing a single scan to switch sides."""
        if self.detour is None:
            return "initial"
        f = self.f
        xy, angles = self.detour
        diff = np.linalg.norm(xy-pose[:2],axis=1)
        ix = int(np.argmin(diff))
        deviation = float(diff[ix])
        self.off_path = self.off_path+1 if deviation >= f["replan_deviation"] else 0
        ahead = slice(ix, ix+36)
        gap = self._curve_gap(cKDTree(points), points, xy[ahead], angles[ahead])
        self.blocked = self.blocked+1 if gap < f["replan_obstacle_margin"] else 0
        self.progress.append((stamp, pose[:2].copy()))
        window = f["progress_window_s"]
        while len(self.progress)>1 and stamp-self.progress[1][0]>=window:
            self.progress.popleft()
        when, start = self.progress[0]
        stalled = stamp-when>=window and np.linalg.norm(pose[:2]-start)<f["minimum_progress"]
        self.status.update(route_deviation_m=round(deviation,4), route_blocked_frames=self.blocked)
        if self.off_path>=f["replan_frames"]:
            return "off_path"
        if self.blocked>=f["replan_frames"]:
            return "obstructed"
        if stalled and (self.low_progress_origin is None or
                        np.linalg.norm(pose[:2]-self.low_progress_origin) >= self.half[0]):
            return "low_progress"
        return None

    def _curve_gap(self, tree, points, xy, angle):
        # Rectangular footprint, including both overhanging corners.
        margin = max(.23, self.f["detour_clearance"])
        radius = np.linalg.norm(self.half)+margin
        pairs = tree.sparse_distance_matrix(cKDTree(xy),radius,output_type='coo_matrix')
        if not pairs.nnz:
            return margin
        a,b = (points[pairs.row]-xy[pairs.col]).T
        c,s = np.cos(angle[pairs.col]),np.sin(angle[pairs.col])
        return np.hypot(np.maximum(0.,abs(c*a+s*b)-self.half[0]),
                        np.maximum(0.,abs(c*b-s*a)-self.half[1])).min()

    def _approach_path(self, pose, points, stamp, path):
        """Refresh a direct approach when tracking, clearance or progress fails.

        The proposal must fit the rolling curvature and swept rectangle.
        No changes to a saved path, no new goal, no motion authorization.
        """
        if not self.direct or self.reason or self.was_stopped:
            self.witness.clear()
            self.progress.clear()
            return None
        reason = self._replan_reason(pose, points, stamp)
        if reason is None:
            self.witness.clear()
            return None
        if stamp < self.next_search:
            return None
        delta = self.goal-pose[:2]
        length = np.linalg.norm(delta)
        if not 1.9 <= length <= 5.6:
            return None
        axis = delta/length
        lateral = np.array([-axis[1],axis[0]])
        phi = math.remainder(math.atan2(*axis[::-1])-pose[2],2.*math.pi)
        if abs(phi) > .6:
            return None
        local = (points-pose[:2]) @ np.column_stack((axis,lateral))
        mask = ((local[:,0] > .8) & (local[:,0] < min(length-.45,3.1))
                & (np.abs(local[:,1]) < self.half[1]+self.f["replan_obstacle_margin"]))
        if mask.sum() < 4:
            self.witness.clear()
            return None
        hit = points[mask]
        self.witness.append((stamp,hit))
        if len(self.witness)<5 or stamp-self.witness[0][0]<.4:
            return None
        self.next_search = stamp+.45
        previous = list(self.witness)[:-1]
        if stamp-previous[0][0] > .9:
            self.witness.clear()
            return None
        common = np.ones(len(hit),dtype=bool)
        for _, cloud in previous:
            common &= cKDTree(cloud).query(hit)[0] < .045
        if common.sum()<4:
            return None
        obstacle = np.median(local[mask][common,0])
        tree = cKDTree(points)
        # Smooth rise with matched entry tangent and a rolling return to
        # the original goal. Terminal yaw follows the path, not a spin.
        u = np.linspace(0.,length,1+math.ceil(length/.055))
        best, score = None, (math.inf,math.inf)
        for peak in np.clip(obstacle + np.array([.18,-.1,.45,-.35]),1.30,length-.65):
            t = np.minimum(1.,u/peak)
            fall = np.maximum(0.,(u-peak)/(length-peak))
            for offset in (.45,-.45,.65,-.65,.85,-.85,1.05,-1.05):
                if abs(offset) > score[0] or (abs(offset)==score[0] and reason!="off_path"):
                    continue
                y = offset*(t*t*(3.-2.*t)-fall**2) - math.tan(phi)*peak*t*(1.-t)**2
                heading = np.arctan(np.gradient(y,u))
                ds = np.hypot(np.diff(u),np.diff(y))
                if (ds.sum() > 1.32*length or
                        np.max(np.abs(np.diff(heading))/ds) > .94*self.curvature):
                    continue
                # Equal offsets after a drift: prefer the smaller steering
                # correction over the first half metre, not a fixed side.
                cost = (abs(offset), float(np.max(np.abs(heading[u<=.5]+phi))))
                if cost >= score:
                    continue
                xy = pose[:2]+u[:,None]*axis+y[:,None]*lateral
                angle = heading+math.atan2(*axis[::-1])
                gap = self._curve_gap(tree,points,xy,angle)
                if gap < self.f["detour_clearance"]:
                    continue
                # Reissuing an equivalent route on each timeout destroys progress.
                if self.detour is not None and np.max(self.detour_tree.query(xy)[0]) < .12:
                    continue
                # Low progress by itself is not a reason to keep alternating
                # between two widths of the same clear passage.
                if reason == "low_progress" and offset*self.detour_offset > 0.:
                    continue
                score = cost
                chosen = (xy,angle,offset)
                best = [tuple(row) for row in np.column_stack([xy,angle])[:-1:2]]+[path[-1]]
        if best:
            self.bypass = True
            self.detour = chosen[:2]
            self.detour_tree = cKDTree(chosen[0])
            self.detour_offset = chosen[2]
            self.detour_reason = reason
            self.detour_count += 1
            self.low_progress_origin = pose[:2].copy() if reason == "low_progress" else None
            self.next_search = stamp+self.f["replan_cooldown_s"]
            self.off_path = self.blocked = 0
            self.progress.clear()
            self.witness.clear()
        return best

    def prepare(self, revision, path, pose, motion, points, stamp, tf_stamp):
        self.route(revision, path)
        p = np.asarray(pose)
        reroute = self._terminal(p, motion, path, stamp, tf_stamp)
        self.status.update(goal_reanchored=self.reanchored, goal_retry=self.retried)
        if self.last_scan is not None and stamp <= self.last_scan:
            self.reason = "scan_clock_hold"
        self.last_scan = stamp
        if reroute is None:
            reroute = self._approach_path(p,points,stamp,path)
        self.status.update(static_approach=self.bypass, detour_count=self.detour_count,
                           detour_reason=self.detour_reason, detour_offset_m=self.detour_offset)
        return reroute

    def apply(self, action, held, arrived, status):
        """Relay the backend stop and departure decisions. Keep terminal and fault checks."""
        status.update(self.status)
        if arrived and self.status["goal_distance_m"] > self.radius:
            self.reason = "arrival_disagreement_hold"
        if self.reason:
            status["reason"] = self.reason
            return (0.,0.), True, False
        if held:
            self.was_stopped = True
            return (0.,0.), True, False
        if arrived:
            if self.stationary < 3:
                status["reason"] = "waiting_for_standstill"
                return (0.,0.), True, False
            return (0.,0.), False, True
        if self.was_stopped:
            self.released = self.last_scan
            self.was_stopped = False
        cap = min(self.speed, self.f["restart_speed"] +
                  self.f["restart_acceleration"]*(self.last_scan-self.released))
        status["restart_speed_cap"] = round(cap,4)
        if action[0] > cap:
            action = tuple(z*cap/action[0] for z in action)
            status["reason"] = "restart_ramp"
        return action, False, False
