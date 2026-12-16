#!/usr/bin/env python3
"""One stationary FW-mini integration check. No motor driver or velocity targets.

Reads vendor feedback via SocketCAN on an already configured interface.
Only the isolated ROS graph sees the decoded feedback and bridge output.
"""
from collections import Counter
from functools import reduce
from pathlib import Path
import fcntl
import hashlib
import json
import operator
import os
import signal
import socket
import struct
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import fw_mini_bringup as bringup


def feedback(interface):
    import rospy
    from yhs_can_msgs.msg import ctrl_fb, io_fb
    ctrl = rospy.Publisher('/ctrl_fb', ctrl_fb, queue_size=2)
    io = rospy.Publisher('/io_fb', io_fb, queue_size=2)
    ids = (0x98C4D1EF, 0x98C4DAEF)
    can = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    # Match extended data frames only. CAN_ERR_FLAG selects error frames.
    mask = 0x80000000 | 0x40000000 | 0x1fffffff
    can.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                   b''.join(struct.pack('=II', value, mask) for value in ids))
    can.bind((interface,))
    can.settimeout(.1)
    counts = Counter()
    gears = Counter()
    max_speed = [0., 0., 0.]
    def receive():
        try:
            address, length, payload = struct.unpack('=IB3x8s', can.recv(16))
        except socket.timeout:
            return
        if length != 8 or reduce(operator.xor, payload):
            counts['invalid'] += 1
            return
        if address == ids[0]:
            data = int.from_bytes(payload[:7], 'little')
            def signed(offset):
                return (((data >> offset) & 65535) ^ 32768) - 32768
            msg = ctrl_fb()
            msg.ctrl_fb_gear = data & 15
            msg.ctrl_fb_x_linear = signed(4)/1000.
            msg.ctrl_fb_z_angular = signed(20)/100.
            msg.ctrl_fb_y_linear = signed(36)/1000.
            gears[msg.ctrl_fb_gear] += 1
            for i, val in enumerate((msg.ctrl_fb_x_linear, msg.ctrl_fb_y_linear, msg.ctrl_fb_z_angular)):
                max_speed[i] = max(max_speed[i], abs(val))
            ctrl.publish(msg)
            counts['ctrl_fb'] += 1
        if address == ids[1]:
            msg = io_fb()
            # Only these two IO fields are consumed by the bridge.
            msg.io_fb_estop = bool(payload[5] & 1)
            msg.io_fb_joypad_ctrl = bool(payload[5] & 2)
            io.publish(msg)
            counts['io_fb'] += 1
    return can, receive, counts, gears, max_speed


def run():
    # Use the perception-only supervisor for maps/TF. Start just the planner
    # and bridge separately on this master, with nowhere to deliver commands.
    opts = bringup.arguments(['--indoor-v7', '--global-navigation', '--perception-only',
                              '--no-rviz', '--no-record', '--timeout', '35'])
    if os.environ.get('_FW_READBACK') != str(Path(__file__).resolve()):
        env = bringup.load_environment(opts)
        env['_FW_READBACK'] = str(Path(__file__).resolve())
        os.execve(sys.executable, [sys.executable, str(Path(__file__).resolve())], env)
    import rospy
    from geometry_msgs.msg import TwistStamped
    from yhs_can_msgs.msg import ctrl_cmd
    from std_msgs.msg import Bool
    cache = Path.home()/'.cache/neupan'
    cache.mkdir(parents=True, exist_ok=True)
    lock = (cache/'fw_mini_bringup.lock').open('a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    if bringup.master_alive(os.environ.get('ROS_MASTER_URI', 'http://localhost:11311')):
        raise RuntimeError('An existing ROS master is active. No changes made.')
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    uri = 'http://127.0.0.1:' + str(port)
    folder = opts.log_root / time.strftime('stationary_v7e_%Y%m%d_%H%M%S')
    folder.mkdir(parents=True)
    os.environ.update(ROS_IP='127.0.0.1', ROS_HOSTNAME='127.0.0.1',
                      ROS_MASTER_URI=uri, ROS_LOG_DIR=str(folder/'roslogs'))
    bringup.preflight(opts)
    interface = bringup.peak_interface()
    if not bringup.can_state(interface)['up']:
        raise RuntimeError('CAN is down, leaving it unchanged')
    tx_counter = Path('/sys/class/net') / interface / 'statistics/tx_packets'
    tx_before = int(tx_counter.read_text())
    manager = bringup.Supervisor(folder)
    health = can = None
    result = dict(ok=False, driver_started=False, output_topic='/stationary_check/isolated_output',
                  profile=opts.profile_name, interface=interface,
                  config_sha256=hashlib.sha256((opts.package_root / opts.profile).read_bytes()).hexdigest())
    def stop(sig, frame):
        raise KeyboardInterrupt
    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, stop)
    try:
        manager.start('master', ['roscore', '-p', str(port)])
        manager.wait('private master', lambda: bringup.master_alive(uri), 15)
        health = bringup.RosHealth()
        bringup.bringup(opts, manager, health, None)
        can, receive, counters, gears, max_speed = feedback(interface)
        ctrl_topic = result['output_topic']
        commands = []
        enabled = []
        def output(msg):
            commands.append(max(abs(msg.ctrl_cmd_x_linear), abs(msg.ctrl_cmd_y_linear),
                                abs(msg.ctrl_cmd_z_angular)))
        subs = [rospy.Subscriber(ctrl_topic, ctrl_cmd, output, queue_size=20),
                rospy.Subscriber('/fw_mini/bridge_enabled', Bool, lambda m:enabled.append(m.data), queue_size=10),
                rospy.Subscriber('/fw_mini/measured_cmd_vel', TwistStamped, health._callback,
                                 callback_args='/fw_mini/measured_cmd_vel', queue_size=2)]
        plan = bringup.commands(opts, folder, interface)['hardware']
        manager.start('hardware', plan+['driver_command_topic:='+ctrl_topic])
        end = time.monotonic()+14
        check = 0.
        while time.monotonic() < end:
            receive()
            if time.monotonic() >= check:
                manager.check()
                if health.publishers('/ctrl_cmd') or health.publishers('/neupan_goal'):
                    raise RuntimeError('Unexpected control endpoint')
                if any(enabled) or any(commands):
                    raise RuntimeError('Unexpected active output on isolated topic')
                check = time.monotonic()+.5
        topics = ['/livox/lidar','/livox/imu','/neupan/obstacle_cloud','/scan',
                  '/cloud_registered_body','/fw_mini/global_map','/fw_mini/global_diagnostics',
                  '/neupan_cmd_vel','/ctrl_fb','/io_fb','/fw_mini/diagnostics','/fw_mini/bridge_enabled']
        samples = {t:health.sample(t)[2] for t in topics}
        stale = [t for t in topics if not health.fresh(t, age=2 if 'global' in t else .7)]
        diag = health.sample('/fw_mini/diagnostics')[0]
        fields = {v.key:v.value for v in diag.status[0].values} if diag and diag.status else {}
        profiles = {name:health.param('/'+name+'/config_file') for name in
                    ('neupan_node','fw_mini_global_planner','fw_mini_bridge')}
        profile_ok = all(path and Path(path).resolve()==(opts.package_root/opts.profile).resolve()
                         for path in profiles.values())
        stamp = health.sample('/scan')[0].header.stamp
        tf_valid = health.buffer.can_transform('map','base_link',stamp,rospy.Duration(.25))
        result.update(samples=samples, stale=stale, scan_tf=bool(tf_valid),
                      ctrl_publishers=health.publishers('/ctrl_cmd'), feedback=dict(counters),
                      gear_counts=dict(gears), measured_messages=health.sample('/fw_mini/measured_cmd_vel')[2],
                      max_abs_measured_vx_vy_w_deg=max_speed, feedback_problem=fields.get('feedback_problem'),
                      estop=fields.get('chassis_estop'), remote_control=fields.get('joypad_control'),
                      enabled=any(enabled), bridge_samples=len(enabled), output_samples=len(commands),
                      max_abs_output=max(commands, default=None), matching_profiles=profile_ok, configs=profiles)
        result['ok'] = bool(not stale and tf_valid and profile_ok and enabled and not any(enabled)
                            and commands and not any(commands) and not result['ctrl_publishers']
                            and not any(max_speed) and result['measured_messages']>0
                            and result['feedback_problem']=='none' and not counters['invalid'])
    except (Exception, KeyboardInterrupt) as exc:
        result['error'] = str(exc)
        raise
    finally:
        for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        if can is not None:
            can.close()
        if health is not None:
            rospy.signal_shutdown('stationary capture complete')
        manager.close()
        result['can_tx_delta'] = int(tx_counter.read_text()) - tx_before
        result['ok'] = result['ok'] and result['can_tx_delta'] == 0
        (folder/'check.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        print('Evidence',folder/'check.json',flush=True)
        print(json.dumps(result,ensure_ascii=False),flush=True)
    return 0 if result['ok'] else 1


if __name__ == '__main__':
    sys.exit(run())
