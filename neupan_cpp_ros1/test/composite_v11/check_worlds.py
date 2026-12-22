"""Validate physical schedules before a navigation trial, without any planner."""
import argparse, json, math
from itertools import combinations
from pathlib import Path
import numpy as np
from worlds import KINDS,SEEDS,scene,scripted

def check(w,verbose=False):
    people=w['actors']
    if w['mode']=='script':
        for actor in people:
            frames=actor['keyframes']
            assert frames[0][0]==0 and all(a[0]<b[0] for a,b in zip(frames,frames[1:]))
        end=max(actor['keyframes'][-1][0] for actor in people)
        t=np.arange(0,end+.02,.02)
        xy=np.array([[scripted(a,s) for s in t] for a in people],dtype=float)
        speed=np.linalg.norm(np.diff(xy,axis=1)/.02,axis=2)
        assert np.all(speed.max(axis=1)>.1) and speed.max()<=1.01
    else:
        t=[0.];xy=np.array([[a['start']] for a in people])
    r=[a['radius'] for a in people]
    minima=[]
    def sample(d,what):
        ix=int(np.argmin(d))
        minima.append((round(float(d[ix]),5),what,round(t[ix],2)))
    for i,j in combinations(range(len(people)),2):
        sample(np.linalg.norm(xy[i]-xy[j],axis=1)-r[i]-r[j],f'actor{i}-actor{j}')
    for i,p in enumerate(xy):
        for j,(x,y,a) in enumerate(w['static']):
            sample(np.linalg.norm(p-[x,y],axis=1)-r[i]-a,f'actor{i}-fixed{j}')
        for j,(x,y,u,v) in enumerate(w['walls']):
            d=np.array([u-x,v-y])
            q=p-[x,y]
            sample(np.linalg.norm(q-np.outer(np.clip(q@d/(d@d),0,1),d),axis=1)-r[i],f'actor{i}-wall{j}')
    if verbose or min(minima)[0]<.025:
        print(w['kind'],w['seed'],'min gap m, pair, s',min(minima),[p for p in minima if p[0]<.025])
    return dict(min_m=min(minima)[0],pair=min(minima)[1],time=min(minima)[2])

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--out',type=Path)
    ap.add_argument('--seeds',default=','.join(map(str,SEEDS)))
    ap.add_argument('--verbose',action='store_true')
    args=ap.parse_args()
    data={};scores={}
    for kind in KINDS:
        for seed in map(int,args.seeds.split(',')):
            key=f'{kind}_{seed}'
            w=scene(kind,seed)
            scores[key]=check(w,args.verbose);data[key]=w
    assert min(s['min_m'] for s in scores.values())>=.025
    if args.out:
        args.out.mkdir(parents=True,exist_ok=False)
        for key,w in data.items():(args.out/(key+'.json')).write_text(json.dumps(w,indent=2))
        (args.out/'geometry_checks.json').write_text(json.dumps(scores,indent=2))
    print(len(data),'physical schedules verified, scripted motion sampled every 0.02 s, wandering checked here at initialisation only')
