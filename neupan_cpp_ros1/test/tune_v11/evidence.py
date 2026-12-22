"""Read immutable offline logs. No controller, ROS graph, or live transport."""
import csv
import json
import math
import sys
from functools import lru_cache
from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PKG / "scripts"))
from dynamic_obstacles import DynamicObstacles

E = PKG / 'test/results/v11_tuning_20261221'
OUT = PKG.parent / 'docs/validation/v11_f04_20261221'

COUNTS = dict(static=32, matched=147, speed=69, aligned=147, original=147, lag=147,
              **{'lag-speed': 69, 'extra': 80, 'extra-lag': 80, 'more': 120, 'more-lag': 120, 'edge': 80, 'edge-lag': 80, 'paced': 3})
TITLES = dict(static='静态导航与保护', matched='高速相遇', speed='速度专项',
              aligned='统一时钟偏移', original='历史原时序', lag='高速相遇 · 有限执行器',
              **{'lag-speed': '速度专项 · 有限执行器', 'extra': '新种子',
                 'extra-lag': '新种子 · 有限执行器',
                 'more': '独立复测', 'more-lag': '独立复测 · 有限执行器',
                 'edge': '近穿和折返', 'edge-lag': '近穿和折返 · 有限执行器', 'paced': '100 ms 定时'})
PHASE_GROUPS = {'phase': (252, '行人错时'), 'fine': (120, '错时加密'),
                'alternate': (300, '错时复测'), 'dense': (85, '遮挡加密'),
                'blind': (110, '遮挡新种子'), 'lateral': (108, '横穿 0.6 m/s 加密')}
for group_name,(size,title) in PHASE_GROUPS.items():
    COUNTS[group_name] = COUNTS[group_name+'-lag'] = size
    TITLES[group_name] = title
    TITLES[group_name+'-lag'] = title+' · 有限执行器'
LOCAL76 = {k: '76_'+k for k in ('static', 'matched', 'speed', 'aligned', 'original')}
LOCAL76.update({'lag': '76_matched_lag', 'lag-speed': '76_plant',
                **{k: '76_add/'+k for k in ('extra', 'extra-lag', 'paced')}})

def load(file):
    return json.loads(file.read_text())

def table(file):
    with file.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))

def locate(root, suite):
    # Standard validation produces suite/ directories. Keep the names of
    # earlier independent optimization runs, without copying or modifying them.
    if (root / suite / 'summary.json').exists():
        return root / suite
    if root.name == 'local':
        return root / LOCAL76[suite]
    return root / suite

def group(root, suite):
    d = locate(root, suite)
    results = load(d / 'summary.json')
    key = 'case' if suite == 'static' else 'name'
    assert len(results) == len({r[key] for r in results}) == COUNTS[suite], d
    assert all('error' not in r for r in results), d
    return d, results

def traces(d, result):
    if 'hold_expected' in result:
        rows = table(d / (result['case'] + '.csv'))
        return rows, rows
    p = d / result['name']
    rows, timing = table(p / 'trace.csv'), table(p / 'timing.csv')
    assert len(rows) == len(timing) == result['frames'], p
    assert all(int(b['tick']) == i and abs(float(a['t'])-.1*i) < 1e-6
               for i, (a,b) in enumerate(zip(rows, timing))), p
    return rows, timing

@lru_cache(None)
def cases(d):
    return {x['name']: x for x in load(d / 'cases.json')}

@lru_cache(None)
def config(d):
    return yaml.safe_load((d / 'planner.yaml').read_text())

def static_map(d, name):
    # Absolute paths captured on the IPC are resolved to the local evidence.
    case = cases(d)[name]
    src = d / 'maps' / Path(case['scenario']).name
    spec = yaml.safe_load(src.read_text())
    m = yaml.safe_load((src.parent / Path(spec['map_file']).name).read_text())
    discs, walls, rectangles = [], [], []
    for obj in m['obstacles']:
        pose, shape = obj['pose'], obj['shape']
        x, y = pose['x'], pose['y']
        if shape['type'] == 'circle':
            discs.append([x, y, shape['radius']])
        else:
            assert shape['type'] == 'rectangle'
            a = pose.get('yaw', 0.)
            c, s = math.cos(a), math.sin(a)
            l, w = shape['length']/2., shape['width']/2.
            vertices = [[x+u*c-v*s,y+u*s+v*c] for u,v in
                        [(-l,-w), (l,-w), (l,w), (-l,w)]]
            rectangles.append(vertices)
            walls.extend([a+b for a,b in zip(vertices,vertices[1:]+vertices[:1])])
    path = load(d / (name + '_path.json'))
    replanned = d / (name + '_replanned_path.json')
    return dict(walls=walls, rects=rectangles, static=discs, actors=[], path=path,
                next=load(replanned) if replanned.exists() else [],
                switch=case.get('switch_at'), start=case['start'])

def geometry(d, result):
    if 'hold_expected' in result:
        return static_map(d, result['case'])
    folder=d / result['name']
    scene=load(folder/'scene.json')
    phase=folder/'phase.json'
    if phase.is_file():
        offset=load(phase)['advance_ms']/1000.
        assert result['clock_advance']==offset and scene['initial_actor_time']==0.
        scene['initial_actor_time']=offset
    return scene

def positions(scene, result, rows):
    """Actor truth at each sample. Never derive a track from truth."""
    if 'actors' in rows[0]:
        xy = [json.loads(r['actors']) for r in rows]
        assert all(len(row) == len(scene['actors']) for row in xy)
        return xy
    if not scene['actors']:
        return [[] for _ in rows]
    # The supplementary speed validator stores only the first participant.
    # Evaluate the recorded open-loop keyframes for every actor and compare
    # the first against the independent trace. No reactive actor uses this.
    assert all('keyframes' in a for a in scene['actors'])
    actors = DynamicObstacles(dict(objects=scene['actors'], seed=result['seed']))
    trigger = result['trigger_s']
    xy = []
    for i, row in enumerate(rows):
        t = i*.1
        clock = max(0., t-trigger) if trigger is not None else t+scene['initial_actor_time']
        actors.update(clock)
        points = [list(disc.position) for disc in actors.discs]
        assert math.dist(points[0], [float(row['px']),float(row['py'])]) < 1e-6, (result['name'],i)
        xy.append(points)
    return xy

def telemetry(d, result, rows):
    static = 'hold_expected' in result
    log = d / (result['case'] + '.log') if static else d / result['name'] / 'backend.log'
    with log.open() as stream:
        records = [json.loads(line[6:]) for line in stream if line.startswith('FRAME ')]
    if records:
        assert len(records) == len(rows), log
        return records
    # Baseline and wall-clock tests have no instrumented frame logger.
    return [dict(phase=r.get('phase', 'unlogged'), reason=r.get('reason',''),
                 wait=int(r.get('wait', 0))) for r in rows]

def lane_rows(scene, actor_xy, rows, ctl):
    """Recover a separate occupancy channel for the straight speed suites.

    Match validate_traffic_matrix's +X corridor. Never apply it to curved
    paths, replace primary measurements, or feed truth to the optimizer.
    """
    assert len(rows)==len(actor_xy) and 'occupied' not in rows[0]
    if scene['actors']:
        assert scene['path'][0][0]<scene['path'][-1][0] and scene['path'][-1][1]==0.
    moving=[i for i,a in enumerate(scene['actors'])
            if len({tuple(p[1:]) for p in a['keyframes']})>1]
    tail=ctl['robot']['length']/2
    width=ctl['robot']['width']/2 + ctl['collision_threshold']
    virtual=[]
    prev=set()
    for row,xy in zip(rows,actor_xy):
        x=float(row['x'])
        active={j for j in moving if x-tail<=xy[j][0]<=x+3. and
                abs(xy[j][1])<=width+scene['actors'][j]['radius']}
        reasons=set()
        if prev and not active:
            for j in prev:
                if abs(xy[j][1])>width+scene['actors'][j]['radius']:
                    reasons.add('lateral')
                if xy[j][0]<x-tail:
                    reasons.add('behind')
                if xy[j][0]>x+3.:
                    reasons.add('ahead')
            assert reasons
        virtual.append(dict(row,occupied=int(bool(active)),exit='+'.join(sorted(reasons))))
        prev=active
    return virtual

def recoveries(rows,stopped=None):
    if stopped is None:
        stopped=[False]*len(rows)
    # Use the unmodified occupancy transition and speed/yaw limits. Separate
    # pedestrians who release while the robot is already in motion.
    entry=0
    out=[]
    for i in range(1,len(rows)):
        old=int(rows[i-1]['occupied'])
        now=int(rows[i]['occupied'])
        if not old and now:
            entry=i
        if old and not now:
            j=next((k for k in range(i,len(rows)) if float(rows[k]['v'])>=.05
                    and math.cos(float(rows[k]['yaw']))>=math.cos(math.radians(10))),None)
            z=next((k for k in range(i-1,entry-1,-1) if stopped[k]),None)
            # A negative offset means that the robot started to roll before
            # the footprint corridor cleared. Never replace the original
            # speed AND heading recovery time with this diagnostic.
            roll=None if z is None else next((k for k in range(z+1,len(rows))
                    if float(rows[k]['v'])>=.05),None)
            out.append(dict(enter_s=entry/10,clear_s=i/10,v_at_clear=float(rows[i]['v']),
                yaw_deg_at_clear=math.degrees(math.remainder(float(rows[i]['yaw']),2*math.pi)),
                stopped_during=z is not None,stopped_at_clear=bool(stopped[i]),
                stopped_before_s=None if z is None else z/10,
                roll_relative_to_clear_s=None if roll is None else (roll-i)/10,
                recovery_s=None if j is None else (j-i)/10))
    return out
