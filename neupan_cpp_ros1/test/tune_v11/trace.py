"""Summarize QP first step, costs and active constraints from explicit trace runs."""
import csv,sys,math,json,itertools
from pathlib import Path
keys='frame pan stage target v w d gap rx ry ryaw x y yaw pose speed smooth slack reward bound accel angular jerk jerk_w neg pos d_box fx fy lo hi cost'.split()
def load(f):
    with f.open() as stream:
        for row in csv.reader(stream):
            if row[0]=='QP':
                assert len(row)==len(keys)+1
                yield dict(zip(keys,map(float,row[1:])))
def report(path):
    p=Path(path)
    rows=[]
    for name in json.loads((p/'cases.json').read_text()):
        key=name['name']
        with (p/(key+'.csv')).open() as stream: data=list(csv.DictReader(stream))
        for frame,group in itertools.groupby(load(p/(key+'.log')),lambda r:int(r['frame'])):
            stages=list(group)
            stages=[r for r in stages if r['pan']==stages[-1]['pan']]
            s=stages[0];end=stages[-1]
            trace=data[frame-1];yaw=float(trace['yaw'])
            rows.append(dict(case=key,t=trace['t'],pan=int(s['pan']),vref=s['target'],v=s['v'],w=s['w'],
                vact=float(trace['v']),maxv=max(r['v'] for r in stages),maxref=max(r['target'] for r in stages),
                drift=math.dist((end['x'],end['y']),(end['rx'],end['ry'])),min_gap=min(r['gap'] for r in stages),
                lo=s['lo'],hi=s['hi'],vdual=s['bound'],cone=s['neg']+s['pos'],angular=s['angular'],brake=s['accel'],
                box=sum(r['d_box']<-.001 for r in stages),gap_force=sum(math.cos(yaw)*r['fx']+math.sin(yaw)*r['fy'] for r in stages),
                **{k:sum(r[k] for r in stages) for k in ['pose','speed','smooth','slack','reward']},cost=s['cost']))
        print(key,' '.join(f'{k}={v:.4g}' for k,v in rows[-1].items() if k not in ('case','t')))
    with (p/'qp.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
if __name__=='__main__':report(sys.argv[1])
