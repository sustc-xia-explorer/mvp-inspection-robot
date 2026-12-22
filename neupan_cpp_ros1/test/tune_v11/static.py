#!/usr/bin/env python3
"""Parallelize the original static evaluation across isolated planner processes."""
import os
for key in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS','NUMEXPR_NUM_THREADS'):
    os.environ[key]='1'
import argparse, csv, concurrent.futures as cf, json, sys, shutil, hashlib, time, traceback
from pathlib import Path
import numpy as np
import yaml
PKG=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(PKG/'test'))
from validate_dual_continuous import make_cases,run_case,quality
import fw_mini_sim_sensor as mid

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()

def run(pair):
    folder,case=pair
    try:
        result,_=run_case(folder/'neupan_ros1_sim_backend',folder/'planner.yaml',PKG/'models/fw_mini.bin',case,folder,240.,True)
        quality(folder,case,result)
        with (folder/(case['name']+'.csv')).open() as stream:
            frames=list(csv.DictReader(stream))
        def col(k):return np.array([float(f[k]) for f in frames])
        speed=col('v')
        result.update(peak_v=float(max(speed)),fast_s=float((speed>.5).sum()*.1),mean_v=float(speed.mean()),
                      p99_ms=float(np.percentile(col('solve_ms'),99)),over100=int((col('solve_ms')>100).sum()),
                      pan_not_solved=sum(st[-1]!=1 for row in frames for st in json.loads(row['pan_stages'])),
                      qp_near_zero=int(((col('solved')==1)&(col('goal_distance')>.2)&(abs(col('command_v'))<.01)).sum()))
        print(f"{case['name']:23} {'hold' if result['hold_expected'] and result['continuous_pass'] else 'ok' if result['arrived'] else 'FAIL'}  {result['seconds']:5.1f}s g={result['min_clearance']*100:5.1f} e={result['max_path_error_without_braking_extension']*100:5.1f} j={result['rms_xy_jerk']:.2f} st={result['max_unplanned_stall_seconds']:.1f} qp={result['solver_failed_cycles']}/{result['pan_not_solved']} spin={result['spin_maneuvers']} align={result['steering_alignment_seconds']:.1f} v={speed.mean():.3f}",flush=True)
        return result
    except Exception:
        traceback.print_exc()
        return dict(case=case['name'],error=traceback.format_exc(),continuous_pass=False,arrived=False)

def main():
    p=argparse.ArgumentParser()
    p.add_argument('binary',type=Path);p.add_argument('config',type=Path);p.add_argument('out',type=Path)
    p.add_argument('--cases',default='all')
    p.add_argument('-j',type=int,default=1)
    p.add_argument('--trace',action='store_true')
    p.add_argument('--capture',action='store_true',help='Save frame telemetry for offline replay')
    a=p.parse_args()
    mid.check_pause()
    if a.capture:os.environ['NEUPAN_FRAME_TRACE']='1'
    else:os.environ.pop('NEUPAN_FRAME_TRACE',None)
    if a.trace:os.environ['NEUPAN_QP_TRACE']='1'
    else:os.environ.pop('NEUPAN_QP_TRACE',None)
    start=time.monotonic()
    out=a.out.resolve()
    out.mkdir(parents=True,exist_ok=False)
    binary=out/'neupan_ros1_sim_backend'
    shutil.copy2(a.binary,binary)
    shutil.copy2(a.config,out/'planner.yaml')
    cases=make_cases(out)
    fixture=json.loads((PKG/'test/data/dual_rolling_recorded.json').read_text())
    mp=out/'maps/ipc_recorded_map.yaml'
    mp.write_text(yaml.safe_dump(fixture['map'],sort_keys=False))
    for rec in fixture['cases']:
        sp=out/'maps'/(rec['name']+'_scenario.yaml')
        sp.write_text(yaml.safe_dump({**fixture['scenario'],'sensor':mid.sensor_config(),'map_file':str(mp),
                                      'initial_pose':rec['start'],'default_goal':rec['goal']},sort_keys=False))
        cases.append({**rec,'scenario':str(sp)})
    assert len(cases)==32
    if a.cases!='all':
        lookup={c['name']:c for c in cases}
        cases=[lookup[n] for n in a.cases.split(',')]
    assert len(set(c['name'] for c in cases))==len(cases)
    (out/'cases.json').write_text(json.dumps(cases,indent=2))
    checks=['test/validate_dual_continuous.py','test/validate_dual_ackermann.py','test/data/dual_rolling_recorded.json','scripts/rviz_sim.py','scripts/dual_ackermann_plant.py','models/fw_mini.bin','test/tune_v11/static.py']
    (out/'run.json').write_text(json.dumps(dict(vehicle_connected=False,sensor_model=mid.metadata(),trace=a.trace,workers=a.j,capture=a.capture,
        binary_sha256=sha(binary),config_sha256=sha(a.config),inputs={k:sha(PKG/k) for k in checks}),indent=2))
    results={}
    with cf.ProcessPoolExecutor(max_workers=a.j) as pool:
        for f in cf.as_completed(pool.submit(run,(out,c)) for c in cases):
            x=f.result();results[x['case']]=x
            rows=[results[c['name']] for c in cases if c['name'] in results]
            (out/'summary.tmp').write_text(json.dumps(rows,indent=2))
            (out/'summary.tmp').replace(out/'summary.json')
    print('arrived',sum(r['arrived'] for r in rows),'strict',sum(r['continuous_pass'] for r in rows),'elapsed',round(time.monotonic()-start,2))
    if any('error' in r for r in rows):return 2
    return int(not all(r['continuous_pass'] for r in rows))
if __name__=='__main__':sys.exit(main())
