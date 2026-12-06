#!/usr/bin/env python3
"""Same-frame compute comparison, NOT a closed-loop navigation validation.

Each profile receives the same path, 100 world-frame points, poses and applied
forward velocity. Native forward() timings exclude Python and pipe overhead.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import platform
import random
import subprocess

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--repeats', type=int, default=3)
    parser.add_argument('--frames', type=int, default=90)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    profiles = dict(dual_ackermann=ROOT/'config/fw_mini_dual_ackermann.yaml',
        omni_v2=ROOT/'config/profiles/ros1/fw_mini_omni_light_turn_v2.yaml',
        diff_balanced=ROOT/'config/fw_mini_balanced.yaml')
    points = [[float(x), float(y)] for y in (-.85, .85) for x in np.linspace(-.5, 4., 50)]
    frames = [[i*.01, 0., 0.] for i in range(args.frames)]
    dataset = dict(path=[[0., 0., 0.], [3., 0., 0.]], points=points,
                   frames=frames, applied=[.1, 0.], warmup_frames=20)
    (args.output/'inputs.json').write_text(json.dumps(dataset, indent=2)+'\n')
    manifests = {}
    for name, path in profiles.items():
        config = yaml.safe_load(path.read_text())
        (args.output/(name+'.yaml')).write_bytes(path.read_bytes())
        manifests[name] = dict(sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            kinematics=config['robot']['kinematics'], T=config['receding'], pan=config['pan'])
    (args.output/'manifest.json').write_text(json.dumps(dict(profiles=manifests,
        binary_sha256=hashlib.sha256(args.binary.read_bytes()).hexdigest(),
        model_sha256=hashlib.sha256((ROOT/'models/fw_mini.bin').read_bytes()).hexdigest(),
        input_sha256=hashlib.sha256((args.output/'inputs.json').read_bytes()).hexdigest(),
        host=platform.node(), interpretation='Same inputs; compute replay only. No control integration or hardware.'), indent=2)+'\n')
    rows = []
    order = []
    rng = random.Random(20261123)
    for repeat in range(args.repeats):
        names = list(profiles)
        rng.shuffle(names)
        order.append(names)
        for name in names:
            with (args.output/(name+'_'+str(repeat)+'.log')).open('w') as errors:
                child = subprocess.Popen([str(args.binary), str(profiles[name]), str(ROOT/'models/fw_mini.bin')],
                    stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=errors, text=True, bufsize=1)
                def query(line):
                    child.stdin.write(line+'\n')
                    child.stdin.flush()
                    result = child.stdout.readline().strip()
                    if not result:
                        raise RuntimeError(name+' backend closed')
                    return result
                try:
                    query('PATH 2 0 0 0 3 0 0')
                    if name == 'dual_ackermann':
                        query('COVERAGE 1')
                    flat = ' '.join(str(x) for p in points for x in p)
                    for i in range(20+len(frames)):
                        query('APPLIED 0.1 0')
                        state = frames[0] if i < 20 else frames[i-20]
                        result = list(map(float, query('STEP '+' '.join(map(str, state))+' 100 '+flat).split()))
                        if i >= 20:
                            rows.append(dict(profile=name, repeat=repeat, frame=i-20, planner_ms=result[6],
                                             solved=int(result[2]), stop=int(result[3]), u0=result[0], u1=result[1]))
                finally:
                    child.stdin.close()
                    child.wait(timeout=10)
    with (args.output/'timings.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary = {}
    for name in profiles:
        values = [r for r in rows if r['profile'] == name]
        ms = np.array([r['planner_ms'] for r in values])
        summary[name] = dict(samples=len(values), average_ms=float(ms.mean()),
            p95_ms=float(np.percentile(ms, 95)), max_ms=float(ms.max()),
            failed=sum(not r['solved'] for r in values), stops=sum(r['stop'] for r in values))
    (args.output/'summary.json').write_text(json.dumps(dict(order=order, profiles=summary), indent=2)+'\n')
    print(json.dumps(summary, indent=2), flush=True)
    return 0 if all(s['failed'] == 0 and s['stops'] == 0 for s in summary.values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())
