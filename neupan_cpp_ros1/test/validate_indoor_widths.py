#!/usr/bin/env python3
"""Matched IPC tests of aisle width, scan-only carts and a crossing pedestrian."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
import json
import math
from pathlib import Path
import yaml
import validate_dynamic_avoidance as sim


CONFIG = sim.PACKAGE / 'config'
PROFILES = {
    'v2': CONFIG / 'fw_mini_dual_ackermann.yaml',
    'v3': CONFIG / 'profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v3.yaml',
}


def prepare(root, width_cm, kind, delay=0):
    """Move both banks symmetrically, including projections and cross-aisle."""
    if not 110 <= width_cm <= 200:
        raise ValueError('Use 110 to 200 cm for the shelf fixture')
    scene = yaml.safe_load((CONFIG / 'scenario_dynamic_indoor_mixed.yaml').read_text())
    world = yaml.safe_load((CONFIG / scene['map_file']).read_text())
    for obstacle in world['obstacles']:
        pose = obstacle['pose']
        # Only the two shelf faces and the six end panels move. Outer walls
        # and the x coordinates of the crossing remain fixed.
        if abs(pose['y']) in (.87, .74):
            pose['y'] = round(pose['y'] + math.copysign(1.,pose['y'])*(width_cm-162)/200., 4)
    map_path = root / f'shelves_{width_cm}.yaml'
    if not map_path.exists():
        map_path.write_text(yaml.safe_dump(world, sort_keys=False))
    scene['map_file'] = str(map_path)
    objects = scene['dynamic_obstacles']['objects']
    if kind == 'mixed':
        for k in objects[1]['keyframes'][1:]:
            k[0] += delay
    elif kind == 'static':
        del objects[1:]
    elif kind == 'empty':
        objects.clear()
    else:
        raise ValueError(kind)
    scene['validation']['require_motion'] = kind == 'mixed'
    case = f'{kind}_{width_cm}' + (f'_t{delay:+d}' if delay else '')
    scene['replay_name'] = f'货架 {width_cm} cm · ' + {'empty':'空道','static':'推车','mixed':'推车与行人'}[kind]
    (root / f'{case}.yaml').write_text(yaml.safe_dump(scene, sort_keys=False, allow_unicode=True))
    return case, scene


def evaluate(backend, root, seconds, tag, config, case, scene, width):
    sim.Probe.backend = backend
    name = tag + '_' + case
    try:
        report = sim.run(name, scene, config, sim.PACKAGE/'models/fw_mini.bin',
                         root, seconds, plot=False)
        with (root/name/'trajectory.csv').open() as f:
            rows = list(csv.DictReader(f))
        statuses = json.loads((root/name/'local_routes.json').read_text())
        report.update(final_x_m=float(rows[-1]['x']), frames=len(rows),
                      last_route_reason=statuses[-1]['reason'] if statuses else None)
    except (ValueError, RuntimeError) as exc:
        report = dict(name=name, passed=False, error=str(exc))
    report.update(profile=tag, case=case, width_cm=width, pinch_cm=width-28,
                  beside_cart_cm=None if case.startswith('empty') else width/2+8)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backend', type=Path)
    parser.add_argument('--prepare-only', action='store_true', help='Write matched maps and ROS scenarios only')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--widths', default='162,150,142,134,126,118,110', help='Shelf face spacing in cm')
    parser.add_argument('--kinds', default='mixed,static,empty')
    parser.add_argument('--delays', default='0', help='Shift pedestrian crossing time, seconds')
    parser.add_argument('--profiles', default='v2,v3', help='Names or paths to additional YAML configs')
    parser.add_argument('--jobs', type=int, default=2)
    parser.add_argument('--seconds', type=float, default=120.)
    args = parser.parse_args()
    if not args.prepare_only and (not args.backend or not args.backend.is_file()):
        parser.error('Provide a compiled --backend to run the core test')
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=False)
    jobs = []
    for width in map(int,args.widths.split(',')):
        for kind in args.kinds.split(','):
            for delay in (map(int,args.delays.split(',')) if kind=='mixed' else [0]):
                case, scene = prepare(root, width, kind, delay)
                if args.prepare_only:
                    continue
                for name in args.profiles.split(','):
                    config = PROFILES.get(name, Path(name).resolve())
                    if not config.is_file():
                        parser.error(f'Missing {config}')
                    jobs.append((args.backend.resolve(), root, args.seconds,
                                 Path(name).stem, config, case, scene, width))
    if args.prepare_only:
        return 0
    reports = []
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        for future in as_completed([pool.submit(evaluate,*job) for job in jobs]):
            reports.append(future.result())
            reports.sort(key=lambda r: (-r['width_cm'], r['case'], r['profile']))
            tmp = root/'summary.tmp'
            tmp.write_text(json.dumps(reports, indent=2)+'\n')
            tmp.replace(root/'summary.json')
    passed = sum(r['passed'] for r in reports)
    print('PASS',passed,'of',len(reports))
    return 0 if passed==len(reports) else 1


if __name__=='__main__':
    raise SystemExit(main())
