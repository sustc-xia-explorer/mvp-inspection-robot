"""Compact readout for screening an immutable set of candidate runs."""
import json,sys,statistics as stats
from pathlib import Path
def short(f):
    b=json.loads((f/'summary.json').read_text())
    if any('error' in v for v in b):
        print(f.name,'ERROR',','.join(v.get('name',v.get('case')) for v in b if 'error'in v));return
    if 'hold_expected'in b[0]:
        c=[r for r in b if not r['hold_expected']]
        # The original V2 validation does not poll dynamic tracking. Keep
        # missing observations distinct from a measured zero count.
        false=sum(r["false_motion_frames"] for r in b) if all("false_motion_frames" in r for r in b) else 'n/a'
        errors=[r["max_path_error_without_braking_extension"] for r in c]
        tracking=(f'emax={max(errors):.4f} eavg={stats.mean(errors):.4f} '
                  f'j={stats.mean(r["rms_xy_jerk"] for r in c):.3f} t={sum(r["seconds"] for r in c):.1f}'
                  if c else 'emax=n/a eavg=n/a j=n/a t=n/a')
        print(f'{f.name:22} nav={sum(r["arrived"] for r in c):2}/{len(c)} '
              f'hold={sum(r["hold_expected"] and r["continuous_pass"] for r in b)} '
              f'strict={sum(r["continuous_pass"]for r in b)} gap={min(r["min_clearance"] for r in b):.3f} '
              f'{tracking} false={false} q={sum(r["solver_failed_cycles"]for r in b)}/{sum(r["pan_not_solved"]for r in b)}')
    else:
        print(f'{f.name:22} pass={sum(r["passed"]for r in b)}/{len(b)} gap={min(r["gap"] for r in b):.4f} q={sum(r["qp_fail"] for r in b)}/{sum(r["pan_fail"]for r in b)} j={stats.mean(r["rms_jerk"] for r in b):.3f} slow={max(r.get("unplanned_all_phases",r["solved_stall"])for r in b):.1f} hard={sum(r["hard"]for r in b)} failed={",".join(r["name"]for r in b if not r["passed"])}')
if __name__=='__main__':
    for n in sys.argv[1:]:
        if (Path(n)/'summary.json').exists():short(Path(n))
