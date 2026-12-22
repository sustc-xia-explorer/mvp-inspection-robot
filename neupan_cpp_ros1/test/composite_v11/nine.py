"""Offline scoring supplement for the fixed nine straight composite trials.
The original pass flag, timing, jerk and gap are never recalculated differently.
"""
from pathlib import Path
import argparse,sys,csv,json,math,statistics
import numpy as np
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent/'tune_v11'))
import evidence as ev

names=[f'{kind}_{seed}' for kind in ['weave','promenade','atrium'] for seed in (7,19,42)]
suites=['speed','lag-speed']

def review(p):
    results=[]
    for it in ev.load(p/'summary.json'):
        if it['name'] not in names: continue
        scene=ev.geometry(p,it)
        rows,tm=ev.traces(p,it)
        people=ev.positions(scene,it,rows)
        lane=ev.lane_rows(scene,people,rows,ev.config(p))
        events=ev.recoveries(lane)
        x,y,yaw,v,w=np.array([[float(r[k]) for k in ('x','y','yaw','v','w')] for r in rows]).T
        (sx,sy),(gx,gy)=scene['path']
        length=np.hypot(np.diff(x),np.diff(y)).sum()
        error=((y-sy)*(gx-sx)-(x-sx)*(gy-sy))/math.dist((sx,sy),(gx,gy))
        offsets=[]
        for cx,cy,r in scene['static']:
            if abs(cy)<r+.28 and x.min()<=cx<=x.max():
                ix=np.argmin(abs(x-cx))
                offsets.append((cx,float(y[ix]-cy),float(y[ix])))
        crossings=''.join('L' if d>0 else 'R' for _,d,_ in sorted(offsets))
        extra=dict(name=it['name'],pass_test=it['passed'],length=length,avg=length/it['time'],
                   elapsed=it['time'],mid=np.mean(v[abs(x)<=5]) if np.any(abs(x)<=5) else 0.,
                   gap_cm=it['gap_exact']*100,offset_cm=100*np.max(abs(error)),rms_offset_cm=100*np.sqrt(np.mean(error**2)),
                   turn_deg=np.degrees(np.abs(np.diff(np.unwrap(yaw))).sum()),
                   peak_heading_deg=np.degrees(np.max(abs(yaw))),peak_rate=max(abs(w)),jerk=it['rms_jerk'],
                   yaw_accel_rms=np.sqrt(np.mean((np.diff(w)*10)**2)),
                   lateral_jerk_rms=np.sqrt(np.mean((np.diff(w*v)*10)**2)),
                   stop=it['stop_s'],emergency=it['hard'],collision=it['collision'],qp=it['qp_fail'],pan=it['pan_fail'],
                   zero=it['solved_stall'],sides=crossings,events=events,
                   recover=[e['recovery_s'] for e in events],
                   cruise=it['over_half_s'],p99_ms=it['p99'],max_ms=it['max_ms'])
        results.append(extra)
    return results

def show(p,detail=False):
    rows=review(p)
    if detail:
        print('scene           time   avg   mid   gap   err    m  turn   yaw  vJerk  latJ   wAcc  stops qp/hard  pass  sides  rec')
        for r in rows:
            print(('{name:15} {elapsed:4.1f} {avg:.3f} {mid:.3f} {gap_cm:5.1f} {offset_cm:5.1f} {length:.2f} '
                '{turn_deg:5.1f} {peak_heading_deg:4.1f}  {jerk:.3f} {lateral_jerk_rms:.3f} {yaw_accel_rms:.3f} '
                '{stop:5.1f}   {qp}/{emergency}  {pass_test!s:5}   {sides:3} {recover}').format(**r))
    avg=lambda k:statistics.mean(r[k] for r in rows)
    rec=[a for r in rows for a in r['recover']]
    print(f'{p.parent.name}/{p.name} {sum(r["pass_test"] for r in rows)}/{len(rows)}',
          'gap %.2f off %.2f avg %.4f >.5 %d turn %.1f jerk %.3f latJ %.3f wAcc %.3f stops %.1f fails %d maxRec %s'%(
            min(r['gap_cm'] for r in rows),max(r['offset_cm'] for r in rows),avg('avg'),sum(r['avg']>.5 for r in rows),
            avg('turn_deg'),avg('jerk'),avg('lateral_jerk_rms'),avg('yaw_accel_rms'),sum(r['stop'] for r in rows),
            sum(r['pan']+r['emergency']+r['qp'] for r in rows),('missing' if None in rec else max(rec or [0]))))
    return rows

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('roots',type=Path,nargs='+')
    ap.add_argument('--detail',action='store_true')
    ap.add_argument('--save',action='store_true')
    args=ap.parse_args()
    for root in args.roots:
        for suite in suites:
            p=root/suite
            if (p/'summary.json').is_file():
                rows=show(p,args.detail)
                if args.save:
                    with (root/(suite+'_nine.csv')).open('x',newline='') as f:
                        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
