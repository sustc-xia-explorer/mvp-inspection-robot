#!/usr/bin/env python3
"""Build offline, self-contained HTML from captured trial paths and telemetry."""
import argparse
import base64
import gzip
import json
import math
from pathlib import Path

from actuator_audit import executed, LABELS
from evidence import (E, OUT, TITLES, config, geometry, group, load, positions, table,
                      telemetry, traces, lane_rows, recoveries)

BUNDLES = {'replay': ['matched', 'static', 'speed'],
           'clocks': ['aligned', 'original', 'paced'],
           'actuators': ['lag', 'lag-speed'],
           'seeds': ['extra', 'extra-lag','more','more-lag'],
           'edge': ['edge','edge-lag'],
           'phase': ['phase','phase-lag'],
           'fine': ['fine','fine-lag','lateral','lateral-lag'],
           'alternate': ['alternate','alternate-lag'],
           'occluded': ['dense','dense-lag','blind','blind-lag']}
BUNDLE_LABELS = dict(replay='主测与基线', clocks='时序对照', actuators='执行器延迟', seeds='新种子',
                     edge='近穿与折返', phase='行人错时', fine='时刻加密', alternate='错时复测', occluded='遮挡边界')

def pack(obj):
    return json.dumps(obj, separators=(',', ':'), ensure_ascii=False, allow_nan=False)

def mm(v):
    return round(float(v)*1000)

def points(xys):
    return [[mm(p[0]),mm(p[1])] for p in xys]

def index(values, val):
    if val not in values:
        values.append(val)
    return values.index(val)

def motion_samples(rows, static, item):
    """Use unrounded measured samples for event jumps and the original jerk RMS."""
    v = [float(r['v']) for r in rows]
    moving = next((i for i, speed in enumerate(v) if speed >= .1), len(v))
    stopped = [i >= moving and abs(v[i]) < .01 and
               float(r['goal_distance' if static else 'goal']) > .2
               for i, r in enumerate(rows)]
    starts = [i for i, flag in enumerate(stopped) if flag and (not i or not stopped[i-1])]
    if static:
        a = [math.hypot(float(r['ax']), float(r['ay'])) for r in rows]
        j = [float(r['jerk']) for r in rows]
    else:
        dv = [(b-a)/.1 for a,b in zip(v,v[1:])]
        a = [None] + [abs(x) for x in dv]
        j = [None,None] + [abs(y-x)/.1 for x,y in zip(dv,dv[1:])]
    measured = [x for x in j if x is not None]
    rms = math.sqrt(sum(x*x for x in measured)/len(measured))
    assert abs(rms-item['rms_xy_jerk' if static else 'rms_jerk']) < 5.01e-5
    return starts, j, a

def encode(d, item, device, suite):
    static = 'hold_expected' in item
    name = item['case'] if static else item['name']
    hold = item.get('hold_expected', False)
    base = config(d)
    scene = geometry(d, item)
    rows, timing = traces(d, item)
    starts, jerk, acceleration = motion_samples(rows, static, item)
    frames = telemetry(d, item, rows)
    actors = positions(scene, item, rows)
    derived = not static and 'occupied' not in rows[0]
    rec = item.get('recovery', [])
    if derived:
        rows = lane_rows(scene, actors, rows, base)
        rec = [event['recovery_s'] for event in recoveries(rows)]
    # Keep the complete measured path and chart series as plain JSON so
    # they also render in older offline browsers without DecompressionStream.
    phases, reasons, seq, optional = [], [], [], []
    for i, (row, tm, f, xy) in enumerate(zip(rows, timing, frames, actors)):
        assert abs(float(row['t'])-.1*i)<1e-5, (name,i)
        seq.append([
            *[mm(row[k]) for k in ('x','y','yaw','v','w')],
            mm(row['command_v' if static else 'request']),
            mm(row['clearance' if static else 'gap']),
            *[round(float(tm[k])*100) for k in
              ('solve_ms' if static else 'ms','dune_ms','nrmp_ms','osqp_ms')],
            index(phases, f['phase']), index(reasons, f['reason']),
            int(tm['solver_status' if static else 'status']),
            int(row.get('occupied',-1)), int(f['wait']), points(xy),
            int(row['stop' if static else 'hard']),
            mm(f.get('offset',0.)), int(row['arrived' if static else 'arrive']),
            int(row.get('steering_alignment',0)), int(f.get('dune_count',0)),
            mm(row['tracking_error']) if static else None,
            mm(jerk[i]) if jerk[i] is not None else None,
            mm(acceleration[i]) if acceleration[i] is not None else None,
        ])
        if 'plan' in f:
            optional.append([points(f['plan']), points(f['ref']), points(f['nrmp']),
                             [[*[mm(v) for v in a[:5]], int(a[5]), *[mm(v) for v in a[6:8]]]
                              for a in f['tracks']]])
    layers = ''
    if optional:
        assert len(optional) == len(seq)
        layers = base64.b64encode(gzip.compress(pack(optional).encode(), compresslevel=3, mtime=0)).decode()
    result = dict(name=name, device=device, suite=suite, phases=phases, reasons=reasons, seq=seq,
                  layers=layers, length=base['robot']['length'], width=base['robot']['width'],
                  dt=base['step_time'], path=points(scene['path']), swap=scene.get('switch'),
                  stops=starts, peakJerk=max(range(len(rows)), key=lambda k: jerk[k] if jerk[k] is not None else -1),
                  newPath=points(scene.get('next', [])),
                  walls=[[mm(v) for v in p] for p in scene['walls']],
                  rects=[points(v) for v in scene.get('rects', [])],
                  fixed=[[mm(v) for v in p] for p in scene['static']],
                  actors=[[mm(a['radius']), int(a.get('stationary',False))] for a in scene['actors']],
                  hold=hold, arrived=item['arrived'], collision=item['collision'],
                  passed=item['continuous_pass' if static else 'passed'],
                  gap=item['min_clearance' if static else 'gap_exact'],
                  total=item['seconds' if static else 'time'],
                  jerk=item['rms_xy_jerk' if static else 'rms_jerk'],
                  err=item.get('max_path_error_without_braking_extension',item.get('max_offset')),
                  stall=item['max_unplanned_stall_seconds' if static else 'unplanned_all_phases'],
                  qp=item['solver_failed_cycles' if static else 'qp_fail'],
                  rec=rec, derived=derived, fastest=item.get('peak_v',item.get('peak',max(float(r['v']) for r in rows))),
                  nearest=min(range(len(rows)),key=lambda k:float(rows[k]['clearance' if static else 'gap'])),
                  seed=item.get('seed'),advance=item.get('clock_advance') if (d/name/'phase.json').exists() else None)
    if 'lag' in suite:
        # This is feedback from re-integrating the recorded requests, never
        # an indication that a real wheel position sensor was available.
        samples,_=executed(rows,timing,base)
        result['wheel']=[[status,mm(v),mm(w)] for status,v,w in samples]
    if suite=='paced':
        samples=table(d/name/'wall_clock.csv')
        assert len(samples)==len(seq)
        result['wall']=[[None if not r[k] else round(float(r[k]),3)
                         for k in ('interval_ms','previous_active_ms','rpc_ms')] for r in samples]
    # Static clearance is minimized over 5 subsamples, row values are endpoints.
    # Use the true minimum in the summary and identify the sampled nearest frame.
    return result

def write_page(dst, bundle, meta, trials):
    template = Path(__file__).with_name("viewer.html").read_text()
    dest = dst / (bundle+'.html')
    tmp = dest.with_suffix('.tmp')
    top, bottom = template.replace('__META__',pack(meta)).split('__TRIALS__')
    count = 0
    with tmp.open('w') as stream:
        stream.write(top)
        for trial in trials:
            if count:
                stream.write(',\n')
            stream.write(pack(trial).replace('<','\\u003c'))
            count += 1
        stream.write(bottom)
    tmp.replace(dest)
    print(dest.name, count, 'trials', round(dest.stat().st_size/1048576,2),'MiB', flush=True)

def build(dst, bundle, groups):
    meta = dict(title=BUNDLE_LABELS[bundle], groups=TITLES, bundle=bundle, pages=BUNDLE_LABELS, wheel=LABELS)
    def trials():
        for device,root in groups:
            for suite in BUNDLES[bundle]:
                if device=='F04' and (bundle!='replay' or suite=='speed'):
                    continue
                if device=='F04-IPC':
                    if suite!='static':
                        continue
                    d=root
                    items=load(d/'summary.json')
                    assert len(items)==32 and len({r['case'] for r in items})==32
                else:
                    d, items = group(root,suite)
                for item in items:
                    yield encode(d,item,device,suite)
    write_page(dst,bundle,meta,trials())

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,default=OUT)
    parser.add_argument('--local',type=Path,default=E/'final/candidate245')
    parser.add_argument('--ipc',type=Path,default=E/'ipc/candidate245/evidence')
    parser.add_argument('--baseline',type=Path,default=E/'baseline')
    parser.add_argument('--historical-ipc',type=Path,help='Retained IPC static_f04 directory')
    parser.add_argument('--local-only',action='store_true')
    parser.add_argument('--bundle',choices=list(BUNDLES)+['all'],default='all')
    args=parser.parse_args()
    groups=[('本机', args.local)]
    if not args.local_only:
        groups.append(('工控机', args.ipc))
    if (args.baseline / 'static' / 'summary.json').exists():
        groups.append(('F04', args.baseline))
    if args.historical_ipc:
        groups.append(('F04-IPC',args.historical_ipc))
    args.out.mkdir(exist_ok=True, parents=True)
    for bundle in BUNDLES if args.bundle=='all' else [args.bundle]:
        build(args.out,bundle,groups)

if __name__=='__main__':
    main()
