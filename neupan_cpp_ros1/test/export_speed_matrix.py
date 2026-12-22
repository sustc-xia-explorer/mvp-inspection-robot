#!/usr/bin/env python3
"""Export a standalone timeline for validate_speed, validate_traffic_matrix and 32 static cases."""
import argparse
import csv
import json
from pathlib import Path

import yaml


def read(path):
    return json.loads(path.read_text())


def static_scene(root, entry):
    name = entry['name']
    folder = root/'maps'
    src = yaml.safe_load((folder/Path(entry['scenario']).name).read_text())
    model = yaml.safe_load((root/'planner.yaml').read_text())['robot']
    data = dict(body=[model['length'], model['width']], static=[], boxes=[], walls=[], actors=[],
                path=read(root/(name+'_path.json')))
    for obstacle in yaml.safe_load((folder/Path(src['map_file']).name).read_text())['obstacles']:
        shape, pose = obstacle['shape'], obstacle['pose']
        xy = [pose['x'], pose['y']]
        if shape['type'] == 'rectangle':
            data['boxes'].append(xy+[pose.get('yaw', 0), shape['length'], shape['width']])
        else:
            data['static'].append(xy+[shape['radius']])
    replanned = root/(name+'_replanned_path.json')
    if replanned.exists():
        data.update(change=entry['switch_at'], second=read(replanned))
    return data


def frames(path):
    recovering = False
    detour = False
    with path.open() as f:
        for row in csv.DictReader(f):
            a = json.loads(row.get('actors', '[]'))
            if row.get('px'):
                a.append([float(row['px']), float(row['py'])])
            pos = [round(float(row[k]), 4) for k in ('t', 'x', 'y', 'yaw', 'v')]
            gap = float(row.get('gap', row.get('clearance')))
            tracks = int(row.get('tracked', row.get('tracks', row.get('dynamic_tracks', 0))))
            mode = row.get('reason', row.get('phase', ''))
            if mode == 'repaired':
                detour = True
            if mode == 'rejoined_original':
                detour = False
            if int(row.get('wait', 0)):
                recovering = True
                mode = ('制动 · ' if abs(pos[4]) >= .01 else '等待 · ')+mode
            elif row.get('arrive', row.get('arrived')) in ('1', 'True'):
                mode = '已到达'
            elif recovering and pos[4] < .25:
                mode = '恢复起步'
            else:
                recovering = False
                if int(row.get('bypass', 0)) or detour:
                    mode = '绕行'
                elif int(row.get('observing', 0)):
                    mode = '对向观察' if int(row.get('oncoming', 0)) else '减速观察'
            yield pos+[round(gap, 4), tracks, mode, [[round(x, 4), round(y, 4)] for x, y in a]]


def runs(root):
    cases = root/'cases.json'
    static = {e['name']: e for e in read(cases)} if cases.exists() else {}
    for item in read(root/'summary.json'):
        name = item['case']
        if static:
            scene = static_scene(root, static[name])
            trace = root/(name+'.csv')
            passed = item['continuous_pass']
            group = '静态 32'
        else:
            if 'kind' in item:
                group = '提前相遇' if root.name.startswith('aligned') else '历史 147'
            else:
                name += '_'+str(item['seed'])
                group = '速度专项'
            scene = read(root/name/'scene.json')
            if 'body' not in scene:
                model = yaml.safe_load((root/name/'planner.yaml').read_text())['robot']
                scene['body'] = [model['length'], model['width']]
            trace = root/name/'trace.csv'
            passed = item['passed']
        yield dict(group=group, name=name, passed=passed, hold=item.get('hold_expected', False),
                   collision=item['collision'], s=scene, rows=list(frames(trace)))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('runs', type=Path, nargs='+')
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--metrics', type=Path, help='Audited metrics.json for recovery and in-motion speed alerts')
    args = p.parse_args()
    entries = [r for root in args.runs for r in runs(root)]
    if len({(r['group'], r['name']) for r in entries}) != len(entries):
        raise ValueError('Duplicate trial')
    if not entries or not all(r['rows'] for r in entries):
        raise ValueError('Missing trace')
    if args.metrics:
        labels = dict(speed='速度专项', original='历史 147', aligned='提前相遇', static='静态 32')
        audit = {(labels[m['group']], m['trial']): m for m in read(args.metrics)}
        for r in entries:
            m = audit[r['group'], r['name']]
            if (m['passed'] != r['passed'] or
                    abs(min(row[5] for row in r['rows'])-m['clearance']) > .0002):
                raise ValueError('Inconsistent metrics for '+r['name'])
            r.update(recovery=m['recovery_s'], dip=m['rolling_dip_s'], minimum=m['rolling_min'])
    raw = json.dumps(entries, separators=(',', ':'), ensure_ascii=False, allow_nan=False)
    html = Path(__file__).with_name('traffic_replay.html').read_text()
    args.output.write_text(html.replace('/*TRIALS*/[]', raw.replace('<', r'\u003c')))
    print(args.output, len(entries))


if __name__ == '__main__':
    main()
