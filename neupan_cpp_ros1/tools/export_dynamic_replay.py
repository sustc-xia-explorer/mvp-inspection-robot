#!/usr/bin/env python3
"""Generate a portable, offline replay from time-aligned ROS observations."""
import argparse
from bisect import bisect_right
import csv
import json
import math
from pathlib import Path
import time
import yaml


SCENES = dict(corridor='长廊', square='室内', crossing='单人横穿', opposing='双向横穿',
              reversal='停留折返', occlusion='遮挡后出现', gate='封堵后放行', blocked='持续封堵',
              indoor_static='货架 162 cm · 推车', indoor_mixed='货架 162 cm · 推车与行人',
              indoor_triple='三辆静止推车', indoor_empty='货架空道')

STATE_LABELS = {
    'observing': '减速观察', 'passing_stopped': '确认占道 · 低速绕行',
    'waiting': '等待通行', 'recovering': '恢复接回', 'detour': '局部绕行',
    'braking': '制动让行', 'stalled': '无理由卡死', 'solver_failure': '求解失败',
    'tracking': '跟踪路线', 'arrived': '到达', 'passage': '低速会车',
}
REASON_LABELS = {
    'proximity_stop': '近距停车', 'no_forward_route_in_window': '窗口内无前向路线',
    'rejoin_anchor_blocked': '回接锚点被占',
    'start_inside_stop_clearance': '起点在停车净距内',
    'search_budget_exhausted': '搜索预算耗尽', 'passage_occupied': '通道被占',
    'close_crossing_pause': '近距横穿者暂时停步',
    'crossing_conflict': '横穿冲突', 'crossing_occupied': '横穿占用',
    'paused_inside_gate': '门洞两侧空间不足，等待行人通过',
    'crossing_clearance_check': '横穿净距检查',
    'passage_braking_distance': '进入制动范围',
    'solver_failure': '求解失败', 'emergency_stop': '急停',
    'waiting': '等待', 'recovering': '恢复',
    'repaired': '已修复路线', 'rejoined_original': '已回接原路',
}
IGNORED_REASONS = {'', '-', 'missing', 'none', 'None', 'clear'}


def state_label(diag, collision=False, arrived=False):
    """Prefer explicit avoidance_state/stop_reason over inferred markers."""
    if collision:
        return '接触'
    if arrived:
        return '到达'
    state = str(diag.get('avoidance_state', '') or '')
    label = STATE_LABELS.get(state)
    if not label:
        phase = str(diag.get('motion_phase', '') or '')
        label = {'local_avoidance_waiting': '等待通行',
                 'local_avoidance_recovering': '恢复接回',
                 'proximity_stop_wait': '等待通行'}.get(phase)
    if not label:
        if diag.get('local_avoidance_blocked') == 'true':
            label = '等待通行'
        elif diag.get('approach_limited') == 'true':
            label = '减速让行'
        elif diag.get('local_avoidance_active') == 'true':
            label = '局部绕行'
        else:
            label = '跟踪路线'
    reason = str(diag.get('stop_reason', '') or '').strip()
    if reason in IGNORED_REASONS:
        reason = str(diag.get('local_avoidance_reason', '') or '').strip()
    if reason not in IGNORED_REASONS:
        label += ' · ' + REASON_LABELS.get(reason, reason)
    return label


def timeline(entries, default, lifetime=None):
    records = sorted(entries, key=lambda item: item[0])
    stamps = [item[0] for item in records]

    def sample(t):
        i = bisect_right(stamps, t)-1
        if i < 0 or (lifetime and t-stamps[i] > lifetime):
            return default
        return records[i][1]
    return sample


def mm(x):
    return round(1000*float(x))


def points(rows, stride=1):
    keep = rows[::stride]
    if rows and keep[-1] != rows[-1]:
        keep.append(rows[-1])
    return [mm(v) for row in keep for v in row[:2]]


def load_run(folder, compact=False):
    world = folder/'world'
    result = json.loads((folder/'verification.json').read_text())
    planner = yaml.safe_load((world/'planner.yaml').read_text())
    scenario = yaml.safe_load((world/'scenario.yaml').read_text())
    scene = yaml.safe_load((world/'map.yaml').read_text())
    live = json.loads((folder/'replay.json').read_text())
    diagnostics = json.loads((folder/'diagnostics.json').read_text())
    scenario_path = json.loads((world/'run.json').read_text())['scenario_file']
    # The validator places randomized seed overrides in its own directory.
    name = Path(scenario_path).stem.replace('scenario_dynamic_', '')
    if name == 'scenario':
        name = 'square' if 'square' in scenario['map_file'] else 'corridor'
    movers = scenario['dynamic_obstacles']['objects']
    tracks = {obj['name']: [] for obj in movers}
    with (world/'dynamic_obstacles.csv').open() as stream:
        for r in csv.DictReader(stream):
            tracks[r['name']].append((float(r['time']), [mm(r['x']), mm(r['y'])]))
    obstacles = [timeline(track, track[0][1]) for track in tracks.values() if track]
    stationary = [bool(obj.get('keyframes')) and
                  len({tuple(point[1:]) for point in obj['keyframes']})==1 for obj in movers]
    routes = [points(row, 3 if compact else 1) for _, row in live['routes']]
    route = timeline([(t, i) for i, (t, _) in enumerate(live['routes'])], -1)
    plan = timeline(live['plans'], [], 300000000)
    forecast = timeline(live['forecasts'], [], 300000000)
    scan = timeline(live['confirmed'], [], 300000000)
    diag = timeline([(round(d['time']*1e9), d) for d in diagnostics], {}, 500000000)
    goal = result['world']['goals'][0]
    frames = []
    with (world/'trajectory.csv').open() as stream:
        rows = [r for r in csv.DictReader(stream) if float(r['wall_seconds']) >= goal['wall_seconds']]
    closest = min(range(len(rows)), key=lambda i: float(rows[i]['true_clearance']))
    keep = sorted(set(range(0, len(rows), 10 if compact else 5)) | {closest, len(rows)-1})
    for i in keep:
        r = rows[i]
        t = float(r['wall_seconds'])-goal['wall_seconds']
        stamp = int(r['ros_stamp_ns'])
        d = diag(stamp)
        state = state_label(d, r['collision'] == 'True', r['arrived'] == 'True')
        frames.append([mm(t), mm(r['x']), mm(r['y']), mm(r['yaw']), mm(r['applied_v']),
                       mm(r['true_clearance']), state, route(stamp), points(plan(stamp)),
                       [v for get in obstacles for v in get(t)],
                       [[mm(v) for v in a] for a in forecast(stamp)],
                       points(scan(stamp), 4 if compact else 1)])
    # Fixed map cylinders do not appear in dynamic_obstacles.csv. Append
    # their centres after the measured tracks, preserving mover indices.
    radii = [mm(obj['radius']) for obj in movers]
    walls = []
    for obstacle in scene['obstacles']:
        p, shape = obstacle['pose'], obstacle['shape']
        if shape['type'] == 'circle':
            stationary.append(True)
            radii.append(mm(shape['radius']))
            for frame in frames:
                frame[9].extend([mm(p['x']), mm(p['y'])])
            continue
        if shape['type'] != 'rectangle':
            raise ValueError('Replay expects rectangles or circles')
        walls.append([mm(p['x']), mm(p['y']), p.get('yaw', 0.), mm(shape['length']), mm(shape['width'])])
    label = scenario.get('replay_name', SCENES.get(name, name))
    label = label.replace('货架 ', '').replace(' · 推车与行人',' 推车与行人').replace(' · 推车',' 推车')
    profile = {'FW-4WS-BALANCED-DYNAMIC-V2':'V2','FW-4WS-INDOOR-DYNAMIC-V3':'V3',
               'test_compact':'半径27','test_compact16':'试验16','probe_16':'净距16'}.get(planner['profile'],planner['profile'])
    return dict(name=profile+' · '+label, seed=result['world']['dynamic_seed'], stationary=stationary,
                scripted=any('keyframes' in obj for obj in movers),
                passed=result['passed'], expected=result['expected_arrival'],
                minGap=round(result['world']['min_true_clearance']*100, 1), closest=keep.index(closest),
                width=mm(scene['world']['width']), height=mm(scene['world']['height']),
                vehicle=[mm(planner['robot'][k]) for k in ('length','width')],
                radii=radii, walls=walls, frames=frames, routes=routes,
                globalPath=points(json.loads((world/'goal_001_path.json').read_text()), 3))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('inputs', type=Path, nargs='+')
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--fragment', action='store_true')
    args = parser.parse_args()
    runs = []
    for directory in args.inputs:
        folders = [directory] if (directory/'verification.json').is_file() else [
            directory/name for name in SCENES if (directory/name/'verification.json').is_file()]
        runs.extend(load_run(folder, args.fragment) for folder in folders)
    if not runs:
        parser.error('No completed dynamic ROS runs with replay data')
    template = Path(__file__).with_name('dynamic_replay.html').read_text()
    data = json.dumps(runs, ensure_ascii=False, allow_nan=False, separators=(',',':')).replace('<', r'\u003c')
    page = template.replace('REPLAY_DATA_HERE', data)
    if not args.fragment:
        page = Path(__file__).with_name('replay_page.html').read_text().replace('REPLAY_BODY_HERE', page)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime('%Y-%m-%d %H:%M:%S')
    sources = ', '.join(r['name'] for r in runs[:6])
    if len(runs) > 6:
        sources += ' ... (%d runs)' % len(runs)
    page = ('<!-- replay exported %s sources=%s -->\n' % (stamp, sources)) + page
    args.output.write_text(page)
    print(args.output)


if __name__ == '__main__':
    main()
