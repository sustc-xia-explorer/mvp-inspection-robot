#!/usr/bin/env python3
"""Short, attended CAN encoding probe while firmware reports manual parking.

Temporarily pauses the normal bridge and its startup supervisor, sends real
/ctrl_cmd requests, then sends zero and resumes both. Never releases parking.
"""
import argparse
import functools
import json
import math
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import threading
import time


def start_id(pid):
    return (Path('/proc') / str(pid) / 'stat').read_text().rsplit(')', 1)[1].split()[19]


def process_for(filename):
    found = []
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():
            continue
        try:
            args = (proc / 'cmdline').read_bytes().split(b'\0')
        except OSError:
            continue
        if any(Path(a.decode(errors='replace')).name == filename for a in args if a):
            found.append(int(proc.name))
    if len(found) != 1:
        raise RuntimeError('Expected exactly one running ' + filename + ': ' + str(found))
    return found[0]


def signed16(value):
    return value - 65536 if value >= 32768 else value


def decode(data):
    x = signed16((data[0] >> 4) | (data[1] << 4) | ((data[2] & 15) << 12)) / 1000.
    z = signed16((data[2] >> 4) | (data[3] << 4) | ((data[4] & 15) << 12)) / 100.
    y = signed16((data[4] >> 4) | (data[5] << 4) | ((data[6] & 15) << 12)) / 1000.
    return dict(gear=data[0] & 15, vx=x, vy=y, wz_deg=z,
                checksum_ok=functools.reduce(lambda a, b: a ^ b, data[:7], 0) == data[7])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--can-interface', default='can0')
    parser.add_argument('--turn-rate', type=float, required=True, help='Current goal turn request, rad/s')
    args = parser.parse_args()
    if not math.isfinite(args.turn_rate) or abs(args.turn_rate) > .4:
        raise ValueError('turn-rate must be finite and within the current model range')
    args.output.mkdir(parents=True, exist_ok=False)
    import rospy
    import rosgraph
    from yhs_can_msgs.msg import ctrl_cmd, ctrl_fb, io_fb, lf_wheel_fb, lr_wheel_fb, rf_wheel_fb, rr_wheel_fb
    from std_msgs.msg import Bool

    rospy.init_node('parked_can_velocity_probe', anonymous=True, disable_signals=True)
    lock = threading.Lock()
    latest, history, frames = {}, [], []
    stopped, paused = threading.Event(), []
    pub = None
    can = None
    watchdog = None
    thread = None
    result = dict(passed=False, software_output_guards_temporarily_bypassed=True,
                  physical_parking_released=False, normal_bridge_restored=False)
    root = process_for('fw_mini_bringup.py')
    bridge = process_for('fw_mini_hardware_bridge.py')
    processes = [(root, start_id(root)), (bridge, start_id(bridge))]
    for pid, birth in processes:
        state = (Path('/proc') / str(pid) / 'stat').read_text().rsplit(')', 1)[1].split()[0]
        if state in ('T', 't'):
            raise RuntimeError('Process was already paused; do not take ownership')

    def receive(message, topic):
        value = message.data if isinstance(message, Bool) else {s: getattr(message, s) for s in message.__slots__}
        with lock:
            latest[topic] = (time.monotonic(), value)
            history.append(dict(t=time.monotonic(), topic=topic, value=value))

    pairs = [('/ctrl_fb', ctrl_fb), ('/io_fb', io_fb), ('/fw_mini/bridge_enabled', Bool),
             ('/lf_wheel_fb', lf_wheel_fb), ('/lr_wheel_fb', lr_wheel_fb),
             ('/rf_wheel_fb', rf_wheel_fb), ('/rr_wheel_fb', rr_wheel_fb)]
    subs = [rospy.Subscriber(t, typ, receive, callback_args=t, queue_size=100) for t, typ in pairs]

    def manual_parking():
        now = time.monotonic()
        with lock:
            for topic, _ in pairs:
                if topic == '/fw_mini/bridge_enabled':
                    continue  # This publisher is deliberately paused during the probe.
                if topic not in latest or now - latest[topic][0] > .25:
                    raise RuntimeError('Feedback not fresh: ' + topic)
            ctrl = latest['/ctrl_fb'][1]
            io = latest['/io_fb'][1]
            if ctrl['ctrl_fb_gear'] != 0 or not io['io_fb_joypad_ctrl'] or io['io_fb_estop']:
                raise RuntimeError('Manual parking state changed; end probe')
            if any(abs(ctrl[k]) > .001 for k in ('ctrl_fb_x_linear', 'ctrl_fb_y_linear', 'ctrl_fb_z_angular')):
                raise RuntimeError('Nonzero chassis feedback; end probe')
            for topic, _ in pairs:
                if 'wheel_fb' in topic:
                    if abs(next(v for k, v in latest[topic][1].items() if k.endswith('_velocity'))) > .001:
                        raise RuntimeError('Nonzero wheel velocity; end probe')

    def send(v, w):
        msg = ctrl_cmd()
        msg.ctrl_cmd_gear = 6  # Keep the same request gear as the original bridge.
        msg.ctrl_cmd_x_linear = v
        msg.ctrl_cmd_y_linear = 0.
        msg.ctrl_cmd_z_angular = math.degrees(w)
        pub.publish(msg)

    def phase(name, seconds, v, w):
        print('PHASE', name, 'vx=', v, 'wz_rad=', w, flush=True)
        began = time.monotonic()
        while time.monotonic() - began < seconds:
            manual_parking()
            send(v, w)
            time.sleep(.02)
        return dict(name=name, vx=v, wz_rad=w, seconds=seconds)

    def interrupted(signum, frame):
        raise KeyboardInterrupt('probe interrupted')

    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, interrupted)
    try:
        time.sleep(.6)
        manual_parking()
        with lock:
            if '/fw_mini/bridge_enabled' not in latest or latest['/fw_mini/bridge_enabled'][1]:
                raise RuntimeError('Normal bridge must already be disabled')
        publishers = dict(rosgraph.Master(rospy.get_name()).getSystemState()[0]).get('/ctrl_cmd', [])
        if publishers != ['/fw_mini_bridge']:
            raise RuntimeError('Unexpected ctrl_cmd publisher: ' + str(publishers))
        can = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        can.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                       struct.pack('=II', 0x98C4D1D0, 0x9FFFFFFF))
        can.bind((args.can_interface,))
        can.settimeout(.1)

        def capture():
            while not stopped.is_set():
                try:
                    packet = can.recv(16)
                except socket.timeout:
                    continue
                ident, size, payload = struct.unpack('=IB3x8s', packet)
                if size == 8:
                    frames.append(dict(t=time.monotonic(), id=hex(ident), data=payload.hex(), **decode(payload)))

        thread = threading.Thread(target=capture, daemon=True)
        thread.start()
        pub = rospy.Publisher('/ctrl_cmd', ctrl_cmd, queue_size=1, tcp_nodelay=True)
        deadline = time.monotonic() + 3
        while pub.get_num_connections() == 0 and time.monotonic() < deadline:
            time.sleep(.02)
        if pub.get_num_connections() == 0:
            raise RuntimeError('No ctrl_cmd subscribers')
        # Independent recovery if SSH disappears or this probe is interrupted.
        watchdog_code = r'''
import os,sys,time,signal,json
from pathlib import Path
owner=int(sys.argv[1]);pids=json.loads(sys.argv[2]);done=Path(sys.argv[3])
time.sleep(8)
if done.exists():raise SystemExit(0)
try:os.kill(owner,signal.SIGTERM)
except ProcessLookupError:pass
time.sleep(.7)
for pid,birth in reversed(pids):
 try:
  if Path('/proc',str(pid),'stat').read_text().rsplit(')',1)[1].split()[19]==birth:os.kill(pid,signal.SIGCONT)
 except OSError:pass
'''
        watchdog = subprocess.Popen(['/usr/bin/python3', '-c', watchdog_code, str(os.getpid()),
                                     json.dumps(processes), str(args.output / 'done.json')],
                                    start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for pid, birth in processes:
            if start_id(pid) != birth:
                raise RuntimeError('Control process changed')
            os.kill(pid, signal.SIGSTOP)
            paused.append((pid, birth))
        result['phases'] = [phase('zero_before', .16, 0., 0.),
                            phase('current_rear_goal_turn', .8, 0., args.turn_rate),
                            phase('zero_between', .16, 0., 0.),
                            phase('forward_encoding_probe_not_current_goal', .8, .15, 0.)]
        result['passed'] = True
    except BaseException as exc:
        result['error'] = str(exc)
        print('PROBE_STOPPED', str(exc), flush=True)
    finally:
        if pub is not None:
            try:
                until = time.monotonic() + .32
                while time.monotonic() < until:
                    send(0., 0.)
                    time.sleep(.02)
            except Exception as exc:
                result.update(passed=False, cleanup_publish_error=str(exc))
            try:
                pub.unregister()
            except Exception:
                pass
        # Restore the bridge first, then let the supervisor see its fresh status.
        for pid, birth in reversed(paused):
            try:
                if start_id(pid) == birth:
                    os.kill(pid, signal.SIGCONT)
                    time.sleep(.3)
            except OSError:
                pass
        result['normal_bridge_restored'] = True
        stopped.set()
        if thread is not None:
            thread.join(timeout=.3)
        if can is not None:
            can.close()
        with lock:
            (args.output / 'feedback.json').write_text(json.dumps(history, ensure_ascii=False) + '\n')
        (args.output / 'can_frames.json').write_text(json.dumps(frames, ensure_ascii=False, indent=2) + '\n')
        result['can_frames'] = len(frames)
        result['turn_frame_count'] = sum(abs(f['wz_deg']) > 1. and abs(f['vx']) < .001 for f in frames)
        result['forward_frame_count'] = sum(abs(f['vx']-.15) < .001 and abs(f['wz_deg']) < .01 for f in frames)
        result['all_can_checksums_ok'] = all(f['checksum_ok'] for f in frames)
        result['chassis_feedback_gears'] = sorted({s['value']['ctrl_fb_gear'] for s in history if s['topic'] == '/ctrl_fb'})
        result['max_measured_chassis_x'] = max((abs(s['value']['ctrl_fb_x_linear']) for s in history if s['topic'] == '/ctrl_fb'), default=0.)
        result['max_measured_wheel_speed'] = max((abs(v) for s in history if 'wheel_fb' in s['topic'] for k,v in s['value'].items() if k.endswith('_velocity')), default=0.)
        result['passed'] = result['passed'] and result['turn_frame_count'] > 10 and result['forward_frame_count'] > 10 and result['all_can_checksums_ok']
        (args.output / 'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
        (args.output / 'done.json').write_text('{}\n')
        if watchdog is not None and watchdog.poll() is None:
            watchdog.terminate()
            watchdog.wait(timeout=3)
        print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
