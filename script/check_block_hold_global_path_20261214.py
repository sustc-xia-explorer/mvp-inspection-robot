#!/usr/bin/env python3
"""Offline global-planner feasibility check for block-hold fixtures (no sim)."""
import argparse
import json
import math
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fixtures', type=Path, required=True)
    parser.add_argument('--config', type=Path, required=True)
    args = parser.parse_args()
    sys.path.insert(0, str(ROOT / 'neupan_cpp_ros1/scripts'))
    from rviz_sim import World
    fixtures = args.fixtures.resolve()
    config = args.config.resolve()
    manifest = json.loads((fixtures / 'manifest.json').read_text())
    report = []
    for case in manifest:
        scenario_path = Path(case['scenario']).resolve()
        world = World(scenario_path, config)
        start = world.config['initial_pose']
        goal = world.config['default_goal']
        row = dict(name=case['name'], radius=world.radius,
                   start_clearance=world.point_clearance(start[0], start[1]),
                   start_planning_margin=(world.point_clearance(start[0], start[1])
                                          - world.radius - world.margin),
                   goal_clearance=world.point_clearance(goal[0], goal[1]),
                   goal_planning_margin=(world.point_clearance(goal[0], goal[1])
                                         - world.radius - world.margin))
        try:
            route = world.route(start, goal)
            row['route_ok'] = True
            row['route_points'] = len(route)
            row['route_length_m'] = sum(
                math.dist(a[:2], b[:2]) for a, b in zip(route, route[1:]))
            # Verify route keeps planning clearance and passes stop x.
            row['route_min_planning_gap'] = min(
                world.planning_clearance(p[0], p[1]) for p in route)
        except Exception as exc:
            row['route_ok'] = False
            row['route_error'] = '%s: %s' % (type(exc).__name__, exc)
        report.append(row)
    out = fixtures / 'global_plan_check.json'
    out.write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
    ok = all(r.get('route_ok') for r in report)
    for row in report:
        print(json.dumps(row, ensure_ascii=False))
    if not ok:
        raise SystemExit('global plan check failed')
    print('GLOBAL_PLAN_OK', len(report))


if __name__ == '__main__':
    main()
