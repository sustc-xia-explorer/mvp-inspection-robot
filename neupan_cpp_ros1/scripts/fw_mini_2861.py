#!/usr/bin/env python3
"""ROS 1 transport for the pinned 2861 planner. No CAN access or simulated plant."""
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import select
import subprocess
import threading
import time

import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
ELF = "neupan_ros1_sim_backend"
ELF_HASH = "17dd01ef676aa709705ff2cb7a4922258971554dd128bc710be6283c6957e0e6"
CONFIG_HASH = "d260bb57207d0df7590f2375b7ea7f09cea9dbb265d43ebfaf037d84cada62b2"
FIELD_CONFIG_HASH = "498fa39f68a60bfe0068a33bb15110fca04249f7ea654bfbb8bdc5f65edec975"
FIELD_ELF = "neupan_ros1_field_backend"
FIELD_ELF_HASH = "578073cf14d71949d6d8dd31eaa96974c636abc541566ed38425f41253e6e34c"
MODEL_HASH = "dd98ab315040042e52ddb8405552e7e6e681ddf2088f7793b25b2de27445f2d8"
VERSIONS = ("3.10.12", "1.21.5", "1.8.0", "5.4.1")
PERIOD = .1
MAX_AGE = .3


def check_hash(path, expected):
    if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
        raise RuntimeError("2861 checksum mismatch " + str(path))


def verify_installation(pkg, config, model):
    import scipy
    import tf2_py
    import netifaces
    import sqlite3
    import scipy.ndimage
    from scipy.spatial.transform import Rotation
    rt = pkg.parent / "runtime"
    versions = (platform.python_version(), np.__version__, scipy.__version__, yaml.__version__)
    if versions != VERSIONS or any(not Path(m.__file__).resolve().is_relative_to(rt)
                                  for m in (np, scipy, yaml, tf2_py, netifaces)):
        raise RuntimeError("Incorrect Python environment " + str(versions))
    field = hashlib.sha256(config.read_bytes()).hexdigest() == FIELD_CONFIG_HASH
    if field:
        check_hash(rt / "local_runtime" / FIELD_ELF, FIELD_ELF_HASH)
        from fw_mini_field import FieldSupervisor
        FieldSupervisor(yaml.safe_load(config.read_bytes()), True)
    else:
        check_hash(config, CONFIG_HASH)
    check_hash(model, MODEL_HASH)
    check_hash(rt / "local_runtime" / ELF, ELF_HASH)
    for name, folder, digest in (
        ("py310/SHA256SUMS", "py310", "5bab3dc743abb7968a2487d46055a75dbd4ddc4bf821695887cbedd43df7b350"),
        ("cpp.sha256", "local_runtime", "c48292fb5546045c181b58f507dd0a822426c8fe4fc3b9b98e1c62334d18adff"),
        ("ros310.sha256", ".", "cdf5c8109142872a1b31cc1ddb3f968006c22e2d6fd52cbd3798d218f72e6f8b"),
    ):
        check_hash(rt / name, digest)
        subprocess.run(["sha256sum", "--quiet", "-c", str(rt / name)], cwd=rt / folder,
                       timeout=20, check=True)
    tf2_py.BufferCore()
    Rotation.identity()
    with Backend(rt / "local_runtime", config, model) as probe:
        probe.call("COVERAGE 0", "ACK", timeout=2.)
    print("2861 /", "MAP-FIELD" if field else "HeldDeparture",
          (FIELD_ELF_HASH if field else ELF_HASH)[:12], "Python, NumPy, SciPy, PyYAML", *versions)


class Backend:
    """Communicate with the same ELF used by the validators, with bounded pipe I/O."""
    def __init__(self, lib, config, model):
        field = hashlib.sha256(config.read_bytes()).hexdigest() == FIELD_CONFIG_HASH
        elf = FIELD_ELF if field else ELF
        check_hash(config, FIELD_CONFIG_HASH if field else CONFIG_HASH)
        check_hash(lib / elf, FIELD_ELF_HASH if field else ELF_HASH)
        env = {k: v for k, v in os.environ.items() if not k.startswith(("LD_", "NEUPAN_"))}
        self.proc = subprocess.Popen([lib / "ld-linux-x86-64.so.2", "--inhibit-cache",
                                     "--library-path", lib, lib / elf, config, model,
                                     "--extended-diagnostics"], stdin=subprocess.PIPE,
                                    stdout=subprocess.PIPE, bufsize=0, env=env)
        for stream in (self.proc.stdin, self.proc.stdout):
            os.set_blocking(stream.fileno(), False)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.proc.stdin.close()
        try:
            self.proc.wait(timeout=.4)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
        finally:
            self.proc.stdout.close()

    def call(self, line, expect=None, timeout=.15):
        end = time.monotonic() + timeout
        src, dst = self.proc.stdout, self.proc.stdin
        data = memoryview((line + "\n").encode("ascii"))
        while data:
            if not select.select([], [dst], [], max(0., end-time.monotonic()))[1]:
                raise TimeoutError("2861 input timeout")
            data = data[os.write(dst.fileno(), data):]
        buf = bytearray()
        while not buf.endswith(b"\n"):
            if len(buf) > 8_000_000 or not select.select([src], [], [], max(0., end-time.monotonic()))[0]:
                raise TimeoutError("2861 reply timeout")
            chunk = os.read(src.fileno(), 65536)
            if not chunk:
                raise RuntimeError("2861 backend exited")
            buf.extend(chunk)
        answer = buf.decode("utf8").strip()
        if expect is not None and answer != expect:
            raise RuntimeError("2861 protocol error " + answer[:120])
        return answer

    def path(self, route, pose=None):
        header = "PATH" if pose is None else "REPATH " + " ".join(map(str, pose))
        points = " ".join(" ".join(map(str, p)) for p in route)
        self.call(f"{header} {len(route)} {points}", "READY")

    def step(self, pose, points, velocity, interval, age):
        v, w = velocity
        self.call(f"SCAN_AGE {age}", "ACK")
        self.call("COVERAGE 0", "ACK")
        self.call(f"MEASURED {v} {w} {interval}", "ACK")
        xy = " ".join(f"{x} {y}" for x, y in points)
        values = self.call("STEP " + " ".join(map(str, pose)) + f" {len(points)} {xy}")
        reply = list(map(float, values.split()))
        if len(reply) != 19 or not all(math.isfinite(x) for x in reply[:5]):
            raise RuntimeError("Invalid 2861 command")
        v, w, solved, stop, arrived = reply[:5]
        status = json.loads(self.call("STATUS"))
        plan = json.loads(self.call("PLAN"))
        if not 0 <= v <= .82001 or abs(w) > .95001 or reply[10] == 2:
            raise RuntimeError("Rejected 2861 motion outside rolling envelope")
        # The stopped terminal branch returns before running a QP.
        held = bool(stop or status["proximity_stop"] or (not solved and not reply[9] and not arrived))
        if held or arrived:
            v, w = 0., 0.
        return (v, w), held, bool(arrived), status, plan


def planar(t, q):
    values = (t.x, t.y, t.z, q.x, q.y, q.z, q.w)
    if not all(map(math.isfinite, values)) or abs(sum(x*x for x in values[3:]) - 1.) > .01:
        raise ValueError("bad_pose")
    return t.x, t.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


def project(scan, pose):
    """The 2861 profile consumes actual fused hits in map at the scan timestamp."""
    if (scan.header.frame_id != "base_link" or len(scan.ranges) != 720 or
            abs(scan.angle_min + math.pi) > .001 or abs(scan.angle_increment*720 - 2*math.pi) > .001 or
            abs(scan.range_min-.05) > .001 or abs(scan.range_max-10.) > .001 or
            not all(map(math.isfinite, (scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)))):
        raise ValueError("scan_geometry")
    r = np.asarray(scan.ranges, dtype=float)
    mask = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
    if not mask.any():
        raise ValueError("scan_empty")
    x, y, yaw = pose
    a = scan.angle_min + np.flatnonzero(mask) * scan.angle_increment + yaw
    return np.column_stack((x+r[mask]*np.cos(a), y+r[mask]*np.sin(a)))


def main():
    import rospy
    import tf2_ros
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from geometry_msgs.msg import Twist, TwistStamped, PoseStamped, PolygonStamped, Point32
    from nav_msgs.msg import Path as Route
    from sensor_msgs.msg import Imu, LaserScan, PointCloud2
    from sensor_msgs.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Bool, Header
    from std_srvs.srv import Trigger, TriggerResponse

    rospy.init_node("neupan_node")
    direct = rospy.get_param("~direct_goal", False)
    speed_limit = float(rospy.get_param("~speed_limit"))
    if rospy.get_param("/use_sim_time", False) or not 0. < speed_limit <= .82:
        raise RuntimeError("2861 hardware requires wall clock and verified speed profile")
    config = Path(rospy.get_param("~config_file"))
    model = Path(rospy.get_param("~dune_checkpoint"))
    verify_installation(PACKAGE, config, model)
    profile = yaml.safe_load(config.read_bytes())
    body = profile["robot"]
    policy = yaw_sensor = None
    if "field" in profile:
        from fw_mini_field import BodyYawRate, FieldSupervisor
        policy = FieldSupervisor(profile, direct)
        yaw_sensor = BodyYawRate(profile["field"]["yaw_feedback"])
    tf = tf2_ros.Buffer(rospy.Duration(5.))
    listener = tf2_ros.TransformListener(tf)
    lock = threading.Lock()
    inputs = {}
    state = dict(route=None, revision=0, enabled=False, allowed=False, generation=0)

    def set_direct_route(route):
        # Caller holds lock. A single RViz goal owns a fixed start/goal pair.
        # The 2861 backend densifies it just like InitialPath::updateInitialPathFromGoal.
        state.update(route=route, revision=state["revision"]+1)
        publish_path(reference, route or (), rospy.Time.now())

    def receive(msg, key):
        received = time.monotonic()
        with lock:
            if key == "route":
                try:
                    route = tuple(planar(p.pose.position, p.pose.orientation) for p in msg.poses
                                  if p.header.frame_id in ("", "map"))
                    if msg.header.frame_id != "map" or len(route) != len(msg.poses) or not 2 <= len(route) <= 10000:
                        route = None
                except ValueError:
                    route = None
                if route != state["route"]:
                    state.update(route=route, revision=state["revision"]+1)
            elif key in ("enabled", "allowed") and state[key] != msg.data:
                state[key] = msg.data
                state["generation"] += 1
                if direct and not msg.data and state["route"]:
                    set_direct_route(None)
            inputs[key] = (msg, received)

    def receive_imu(msg):
        now = rospy.Time.now().to_sec()
        with lock:
            if msg.angular_velocity_covariance[0] < 0:
                yaw_sensor.reject("imu_unavailable")
                return
            # Collect only while the independently guarded bridge is disabled.
            parked = False
            if "motion" in inputs and "enabled" in inputs:
                motion, at = inputs["motion"]
                enabled, since = inputs["enabled"]
                tick = time.monotonic()
                parked = (not enabled.data and tick-since < .5 and tick-at < .1
                          and abs(motion.twist.linear.x)<.004 and abs(motion.twist.angular.z)<.008)
            w, a = msg.angular_velocity, msg.linear_acceleration
            yaw_sensor.observe(msg.header.stamp.to_sec(),now,msg.header.frame_id,
                               (w.x,w.y,w.z),(a.x,a.y,a.z),parked)

    cmd = rospy.Publisher("cmd", Twist, queue_size=1)
    hold = rospy.Publisher("/neupan_proximity_stop", Bool, queue_size=1)
    arrive = rospy.Publisher("/neupan_arrive", Bool, queue_size=1, latch=True)
    diag = rospy.Publisher("/neupan_diagnostics", DiagnosticArray, queue_size=1)
    confirmed = rospy.Publisher("/neupan/confirmed_obstacles", PointCloud2, queue_size=1)
    predicted = rospy.Publisher("/neupan_plan", Route, queue_size=1)
    local = rospy.Publisher("/neupan_local_route", Route, queue_size=1)
    footprint = rospy.Publisher("/neupan/footprint", PolygonStamped, queue_size=1)
    box = PolygonStamped()
    box.header.frame_id = "base_link"
    box.polygon.points = [Point32(sx*body["length"]/2, sy*body["width"]/2, .03)
                          for sx, sy in [(1,1), (1,-1), (-1,-1), (-1,1)]]

    def send(reason, blocked=True, reached=False, action=(0., 0.), status=None):
        vel = Twist()
        if not blocked and not reached:
            scale = min(1.,speed_limit/max(action[0],1.e-12))
            vel.linear.x, vel.angular.z = action[0]*scale,action[1]*scale
        hold.publish(Bool(blocked or reached))
        cmd.publish(vel)
        arrive.publish(Bool(reached))
        box.header.stamp = rospy.Time.now()
        footprint.publish(box)
        info = DiagnosticStatus(name="NeuPAN 2861", hardware_id="FW-mini", message=reason,
                                level=DiagnosticStatus.WARN if blocked else DiagnosticStatus.OK)
        fields = dict(backend=(FIELD_ELF_HASH if policy else ELF_HASH)[:12], period_s=PERIOD)
        if status:
            for k in ("proximity_stop", "proximity_departure", "proximity_clear_frames", "dynamic_tracks",
                      "proximity_departure_reason", "proximity_departure_frames", "proximity_dip_m",
                      "goal_speed_cap", "planning_pose", "tf_stamp", "scan_age_s", "goal_distance_m",
                      "past_goal_m", "goal_reanchored", "goal_retry", "restart_speed_cap",
                      "static_approach",
                      "control_interval_s", "feedback_grid_samples", "steering_estimate_valid",
                      "steering_estimate_held", "steering_aligning", "steering_synced",
                      "steering_angles_rad", "steering_band", "steering_rolling_sync",
                      "detour_count", "detour_reason", "detour_offset_m", "route_deviation_m",
                      "route_blocked_frames", "yaw_source", "yaw_fallback", "yaw_used_rad_s",
                      "yaw_can_rad_s", "yaw_imu_rad_s", "yaw_age_s", "yaw_bias_rad_s"):
                if k in status:
                    fields[k] = status[k]
        info.values = [KeyValue(k, str(v)) for k, v in fields.items()]
        diag.publish(DiagnosticArray(header=Header(stamp=box.header.stamp), status=[info]))

    def publish_path(pub, points, stamp):
        path = Route(header=Header(stamp=stamp, frame_id="map"))
        for point in points:
            p = PoseStamped(header=path.header)
            p.pose.position.x, p.pose.position.y = point[:2]
            yaw = point[2] if len(point) > 2 else 0.
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            path.poses.append(p)
        pub.publish(path)

    def pose(stamp, with_time=False):
        tr = tf.lookup_transform("map", "base_link", stamp, rospy.Duration(.045))
        if tr.header.stamp.is_zero() or not -.02 <= (rospy.Time.now()-tr.header.stamp).to_sec() <= MAX_AGE:
            raise ValueError("stale_pose")
        value = planar(tr.transform.translation, tr.transform.rotation)
        return (value,tr.header.stamp.to_sec()) if with_time else value

    def fresh(samples, key, limit):
        msg, received = samples[key]
        if time.monotonic()-received > limit:
            raise ValueError("stale_" + key)
        if hasattr(msg, "header"):
            lag = (rospy.Time.now()-msg.header.stamp).to_sec()
            if msg.header.stamp.is_zero() or not -.02 <= lag <= limit:
                raise ValueError("bad_stamp_" + key)
        return msg

    def goal(msg):
        with lock:
            try:
                if not fresh(inputs, "enabled", .5).data or not fresh(inputs, "allowed", MAX_AGE).data:
                    raise ValueError("enable the bridge before selecting a goal")
                stamp = msg.header.stamp
                if (msg.header.frame_id != "map" or stamp.is_zero() or
                        not -.02 <= (rospy.Time.now()-stamp).to_sec() <= 1.2):
                    raise ValueError("expected a fresh goal in map")
                target = planar(msg.pose.position, msg.pose.orientation)
                start = pose(rospy.Time(0))
                # Bound allocation in the line interpolator, including malformed RViz inputs.
                distance = math.hypot(target[0]-start[0], target[1]-start[1])
                if not .001 <= distance <= 100.:
                    raise ValueError("invalid direct goal distance")
                set_direct_route((start, target))
            except (KeyError, ValueError, tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException) as exc:
                set_direct_route(None)
                rospy.logwarn("Direct goal rejected: %s", exc)

    def cancel(_req):
        with lock:
            set_direct_route(None)
        return TriggerResponse(True, "Direct goal cancelled")

    subs = [rospy.Subscriber(topic, typ, receive, key, queue_size=1, tcp_nodelay=True)
            for topic, typ, key in (("scan", LaserScan, "scan"),
                                    ("/fw_mini/measured_cmd_vel", TwistStamped, "motion"),
                                    ("/fw_mini/bridge_enabled", Bool, "enabled"),
                                    ("/fw_mini/proximity_guard_alive", Bool, "allowed"))]
    if yaw_sensor:
        subs.append(rospy.Subscriber(yaw_sensor.settings["topic"], Imu, receive_imu,
                                     queue_size=16, tcp_nodelay=True))
    if direct:
        reference = rospy.Publisher("/initial_path", Route, queue_size=1, latch=True)
        subs.extend(rospy.Subscriber(topic, PoseStamped, goal, queue_size=1)
                    for topic in ("/neupan_goal", "/move_base_simple/goal"))
        cancel_service = rospy.Service("~cancel", Trigger, cancel)
    else:
        subs.append(rospy.Subscriber("/initial_path", Route, receive, "route",
                                     queue_size=1, tcp_nodelay=True))

    with Backend(PACKAGE.parent / "runtime/local_runtime", config, model) as core:
        loaded, finished, last_stamp, previous = None, None, 0, None
        deadline = time.monotonic()
        while not rospy.is_shutdown():
            if core.proc.poll() is not None:
                raise RuntimeError("2861 backend unavailable")
            # Use a monotonic 10 Hz clock and never burst to catch up a missed tick.
            time.sleep(max(0., deadline-time.monotonic()))
            if rospy.is_shutdown():
                break
            tick = time.monotonic()
            deadline = deadline + PERIOD if tick < deadline + PERIOD else tick + PERIOD
            if yaw_sensor and yaw_sensor.axis is None:
                try:
                    transform = tf.lookup_transform("body", "base_link", rospy.Time(0))
                    q = transform.transform.rotation
                    with lock:
                        yaw_sensor.mount((q.x,q.y,q.z,q.w))
                except (tf2_ros.LookupException,tf2_ros.ConnectivityException,tf2_ros.ExtrapolationException):
                    pass  # No calibrated mount yet. Keep the original chassis channel.
            with lock:
                samples, s = inputs.copy(), state.copy()
            try:
                if not s["enabled"] or not fresh(samples, "enabled", .5).data:
                    raise ValueError("bridge_disabled")
                if not s["allowed"] or not fresh(samples, "allowed", MAX_AGE).data:
                    raise ValueError("proximity_guard_missing")
                if not direct:
                    fresh(samples, "route", 1.2)
                if not s["route"]:
                    raise ValueError("waiting_path")
                if finished == s["revision"]:
                    raise ValueError("arrived")
                scan = fresh(samples, "scan", MAX_AGE)
                stamp = scan.header.stamp.to_nsec()
                if stamp == last_stamp:
                    continue  # Never count the same measurement twice as clearance.
                if stamp < last_stamp:
                    raise ValueError("scan_clock_reversed")
                motion = fresh(samples, "motion", MAX_AGE)
                v, w = motion.twist.linear.x, motion.twist.angular.z
                if motion.header.frame_id != "base_link" or not all(map(math.isfinite, (v, w))):
                    raise ValueError("invalid_feedback")
                if yaw_sensor:
                    with lock:
                        w, yaw_status = yaw_sensor.resolve(rospy.Time.now().to_sec(),v,w)
                pts = project(scan, pose(scan.header.stamp))
                current, tf_stamp = pose(rospy.Time(0), with_time=True)
                reroute = policy.prepare(s["revision"],s["route"],current,(v,w),pts,
                                         scan.header.stamp.to_sec(),tf_stamp) if policy else None
            except (KeyError, ValueError, tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException) as exc:
                if loaded is not None:
                    core.call("RESET_HISTORY", "ACK")
                    loaded, previous = None, None
                send(str(exc), reached=str(exc) == "arrived")
                continue
            if loaded != s["revision"]:
                core.path(s["route"], current if loaded is not None else None)
                loaded = s["revision"]
            elif reroute:
                core.path(reroute, current)
            now = rospy.Time.now()
            age = (now-scan.header.stamp).to_sec()
            interval = PERIOD if previous is None else (now-previous).to_sec()
            if not 0 <= age <= MAX_AGE or not 0 < interval <= MAX_AGE:
                send("clock_or_scan_stale")
                core.call("RESET_HISTORY", "ACK")
                previous, loaded = None, None
                continue
            last_stamp, previous = stamp, now
            action, held, reached, detail, plan = core.step(current, pts, (v, w), interval, age)
            if policy:
                detail.update(tf_stamp=tf_stamp, scan_age_s=round(age,4), **yaw_status)
                action, held, reached = policy.apply(action,held,reached,detail)
                if held and policy.reason:
                    core.call("RESET_HISTORY", "ACK")
            with lock:
                invalidated = state["generation"] != s["generation"] or state["revision"] != loaded
            lag = (rospy.Time.now()-now).to_sec()
            if (invalidated or not 0 <= lag <= .18 or time.monotonic()-tick > .18 or
                    age+lag > MAX_AGE or (rospy.Time.now()-motion.header.stamp).to_sec() > MAX_AGE):
                send("input_changed_or_late")
                core.call("RESET_HISTORY", "ACK")
                previous, loaded = None, None
                continue
            if reached:
                finished = loaded
            send("arrived" if reached else detail["reason"], held, reached, action, detail)
            publish_path(predicted, plan, now)
            publish_path(local, detail["route"], now)
            if confirmed.get_num_connections():
                header = Header(frame_id="map", stamp=scan.header.stamp)
                confirmed.publish(create_cloud_xyz32(header, [(x, y, 0.) for x, y in pts]))


if __name__ == "__main__":
    main()
