import csv,json,sys,math
from pathlib import Path
base=Path(sys.argv[1]);start=float(sys.argv[2]);end=float(sys.argv[3]);step=int(sys.argv[4]);labels=sys.argv[5:]
for name in labels:
    print(name, 't x y yaw v w req wreq gap tracked seen m_solver obs_xy')
    p=base/name
    with (p/'trace.csv').open() as f:rows=list(csv.DictReader(f))
    with (p/'timing.csv').open() as f:tim=list(csv.DictReader(f))
    for i,(r,s) in enumerate(zip(rows,tim)):
        if i%step!=0 or float(r['t'])<start or float(r['t'])>end:continue
        xy=json.loads(r.get('actors','[]'))
        print(' '.join('%.2f'%float(x) for x in [r['t'],r['x'],r['y'],r['yaw'],r['v'],r['w'],r['request'],s['w_request'],r['gap']]),r.get('tracked',r.get('tracks','')),round(float(s['sensed_gap']),2),s['status'],' '.join('%.2f,%.2f'%tuple(v) for v in (xy[-1:] if name.startswith('V5') else xy[:(3 if 'square' in name else 1)])),r.get("reason",""))
