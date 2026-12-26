"""Physical worlds for offline NeuPAN comparisons with simulated sensors.

All dimensions in metres and clocks in seconds. Scripts are open loop unless
the scene explicitly says 'wander'. No planner or planner outputs imported.
"""
import math, random, sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts'))
import fw_mini_sim_sensor as mid
from itertools import combinations

SEEDS=(7,19,42)
KINDS=('plaza20','confluence','arcade','blind','foyer','market20')
ROUTE=[[10.,42.],[23.,30.],[41.,28.],[30.,38.],[10.,19.],[29.,18.]]
TAU=2*math.pi

def boundary(x0,y0,x1,y1):
    return [[x0,y0,x1,y0],[x1,y0,x1,y1],[x1,y1,x0,y1],[x0,y1,x0,y0]]

def plaza(seed):
    """Upstream dyna_obs/omni scale and polyline. Distinct reproducible samples."""
    rng=random.Random(seed)
    def sample():
        return [rng.uniform(10.,40.),rng.uniform(10.,40.)]
    walkers=[]
    for i,r in enumerate([.5,1.,1.]+[.4]*17):
        for _ in range(1000):
            p=sample()
            if all(math.dist(p,a['start'])>r+a['radius']+.32 for a in walkers):break
        else:raise RuntimeError("Could not place wandering discs")
        walkers.append(dict(radius=r,start=p,heading=rng.uniform(-3.14,3.14),
                            wander_seed=rng.randrange(1<<31)))
    return dict(start=[10.,42.,1.57],path=ROUTE,walls=boundary(5.,5.,47.,47.),static=[],
        actors=walkers,kind='plaza20',seed=seed,mode='wander',range_m=mid.SPEC["range_max"],fov_deg=360,
        rays=mid.BINS,timeout_s=360,description='原图尺度 · 20 个游走圆障碍')

class Wander:
    """Sampled reciprocal velocity obstacles with differential heading limits.

    Other agents share the avoidance effort. A car participates as a moving
    disc with its *current* executed velocity only. No future control or path is
    exposed to the walkers. This approximates RVO rather than replaying IR-Sim.
    """
    def __init__(self,scene,car_radius):
        self.actors=scene['actors']
        self.rng=[random.Random(a['wander_seed']) for a in self.actors]
        self.goals=[self.goal(i) for i in range(len(self.actors))]
        self.pos=[tuple(a['start']) for a in self.actors]
        self.yaw=[a['heading'] for a in self.actors]
        self.vel=[(0.,0.)]*len(self.actors)
        self.radii=[a['radius'] for a in self.actors]
        self.car_radius=car_radius
    def goal(self,i):
        rng=self.rng[i]
        return rng.uniform(10.,40.),rng.uniform(10.,40.)
    def advance(self,state,velocity):
        dt=.1
        xyv=list(zip(self.pos,self.vel,self.radii))
        vx=velocity[0]*math.cos(state[2])
        vy=velocity[0]*math.sin(state[2])
        xyv.append((state[:2],(vx,vy),self.car_radius))
        nxt=[];angles=[]
        for i,((x,y),(u,v),radius) in enumerate(xyv[:-1]):
            gx,gy=self.goals[i]
            if math.hypot(gx-x,gy-y)<.3:
                gx,gy=self.goals[i]=self.goal(i)
            angle=math.atan2(gy-y,gx-x)
            desired=min(.5/max(abs(math.sin(angle)),abs(math.cos(angle))),math.hypot(gx-x,gy-y))
            wx,wy=desired*math.cos(angle),desired*math.sin(angle)
            yaw=self.yaw[i]
            limit=3.14*dt
            turn=min(limit,max(-limit,math.remainder(angle-yaw,TAU)))
            neighbours=[]
            for j,((a,b),(du,dv),rr) in enumerate(xyv):
                if i==j:continue
                dx,dy=a-x,b-y
                if abs(dx)>5 or abs(dy)>5:continue
                car=(j==len(self.pos))
                r=radius+rr+(.14 if car else .08)
                horizon=1.9 if car else 2.7
                if dx*dx+dy*dy<(r+1.65*horizon)**2:
                    neighbours.append((dx,dy,du,dv,r,horizon,car))
            best=(math.inf,None,None)
            for yaw_next in ([yaw+turn] if not neighbours else
                             [yaw+turn,yaw,yaw-limit,yaw+limit,yaw-limit*.5,yaw+limit*.5]):
                cs,sn=math.cos(yaw_next),math.sin(yaw_next)
                top=.5/max(abs(cs),abs(sn))
                aim=max(0.,min(top,cs*wx+sn*wy))
                for speed in ([aim] if not neighbours else (aim,top,top*.55,top*.22,0.)):
                    ux,uy=speed*cs,speed*sn
                    score=(ux-wx)**2+(uy-wy)**2+.09*((ux-u)**2+(uy-v)**2)
                    score+=.055*(math.remainder(yaw_next-angle,TAU))**2
                    if score>=best[0]:continue
                    for dx,dy,du,dv,r,horizon,car in neighbours:
                        # Enlarged relative velocity for two reciprocating
                        # disc agents, conventional VO for the vehicle.
                        rx,ry=(ux-du,uy-dv) if car else (2*ux-u-du,2*uy-v-dv)
                        t=min(horizon,max(0.,(dx*rx+dy*ry)/(rx*rx+ry*ry+1e-12)))
                        d2=(dx-t*rx)**2+(dy-t*ry)**2
                        if d2<r*r:
                            score+=(.60+8.*(r-math.sqrt(d2)))/(t+.15)
                    if score<best[0]:best=(score,(ux,uy),yaw_next)
            nxt.append(best[1]);angles.append(best[2])
        # Finite-step non-penetration between pedestrians, never against
        # the car. Any car contact remains in the recorded ground truth.
        for _ in range(len(nxt)):
            changed=False
            for i,j in combinations(range(len(nxt)),2):
                x,y=self.pos[i];a,b=self.pos[j]
                if abs(x-a)>2.5 or abs(y-b)>2.5:continue
                dx=x-a+dt*(nxt[i][0]-nxt[j][0])
                dy=y-b+dt*(nxt[i][1]-nxt[j][1])
                if dx*dx+dy*dy<(self.radii[i]+self.radii[j]+.01)**2 and (
                        nxt[i]!=(0.,0.) or nxt[j]!=(0.,0.)):
                    nxt[i]=nxt[j]=(0.,0.)
                    changed=True
            if not changed:break
        self.vel=nxt;self.yaw=angles
        self.pos=[(x+dt*u,y+dt*v) for (x,y),(u,v) in zip(self.pos,nxt)]
        return self.pos

def indoors(kind,seed):
    rng=random.Random(seed)
    walkers=[];fixed=[]
    walls=boundary(-8.6,-4.5,8.6,4.5)
    start=[-7.45,rng.uniform(-.035,.035),0.]
    path=[start[:2],[7.45,0.]]
    def post(x,y,r=.21):
        fixed.append([x+rng.uniform(-.035,.035),y+rng.uniform(-.025,.025),r])
    def move(points,r=.19):
        delta=rng.uniform(-.24,.24)
        frames=[[max(0.,t+delta),x,y] for t,x,y in points]
        if frames[0][0]>0:frames.insert(0,[0.,*frames[0][1:]])
        walkers.append(dict(keyframes=frames,radius=r))
    def cross(x,mid,sign=1,speed=.7,y=2.7,r=.19):
        half=y/speed+.28
        move([(mid-half,x,-sign*y),(mid+half,x,sign*y)],r)
    if kind=='confluence':
        title='双向汇流 · 交错岛台'
        for p in [(-5.5,.43),(-5.5,-1.55),(-2.1,-.34),(-2.1,1.78),
                  (1.8,.36),(1.8,-1.8),(5.3,-.48),(5.3,1.55)]:post(*p)
        for j,x in enumerate([-4.1,-3.37,-.86,.03,.85,3.3,4.07,6.62]):
            cross(x,[5.9,7.4,10.,13.15,14.7,17.2,19.65,24.4][j],
                  (-1)**j,[.79,.68,.61,.82,.62,.7,.76,.64][j])
        move([(1,7.25,3.35),(23,-6.6,3.35)])
        move([(.4,-6.9,-3.35),(18,6.75,-3.35)])
    elif kind=='arcade':
        title='双向会车 · 穿越两道门'
        for x in [-4.95,.05,4.75]:
            for y in [-1.04,1.04]:post(x,y,.21)
        post(-3.8,-1.65);post(2.75,1.72)
        move([(.3,5.8,.57),(16.7,-7.75,.57)],.175)
        move([(.5,7.7,.56),(20.6,-6.96,.56)],.175)
        move([(11.,7.65,-.56),(31,-7.75,-.56)],.175)
        cross(-3.,6.85,1,.76)
        cross(-1.1,10.97,-1,.72)
        cross(1.52,15.2,1,.75)
        cross(3.62,18.65,-1,.74)
        cross(5.92,23.7,1,.62)
    elif kind=='blind':
        title='屏风遮挡 · 横穿与折返'
        walls.extend([[-4.65,-3.85,-4.65,-.87],[-.45,.82,-.45,3.65],[3.,-.88,3.,-3.7]])
        for p in [(-5.25,.55),(-2.45,-.42),(-2.48,1.43),(1.28,.41),(4.95,-.46),(5.1,1.64)]:post(*p)
        cross(-3.92,6.55,1,.79)
        move([(6.,.22,2.7),(10.8,.22,-.42),(11.7,.22,-.42),(16.9,.22,2.7)])
        cross(3.71,18.1,1,.74)
        cross(6.,22.7,-1,.72)
        move([(3.,6.7,3.44),(16.3,1.46,3.44),(27.,6.72,3.44)])
        move([(0.,-7.1,2.92),(11.4,-1.05,2.92)])
        move([(6.3,2.38,-2.75),(15.,.97,-2.75),(26.,2.38,-2.75)])
    elif kind=='foyer':
        title='临停占道 · 放行与再汇入'
        for p in [(-5.9,.43),(-5.8,-1.47),(-1.45,-.35),(-1.32,1.55),
                  (2.3,.38),(2.35,-1.45),(5.9,-.35),(5.85,1.6)]:post(*p)
        move([(.55,-3.54,-2.3),(4.55,-3.54,.02),(8.55,-3.54,.02),(12.7,-3.54,2.46)],.21)
        cross(-2.65,10.4,-1,.62)
        cross(.14,15.,1,.74)
        move([(11.,3.8,2.48),(16.,3.8,-.04),(19.3,3.8,-.04),(23.6,3.8,-2.53)],.21)
        cross(4.82,24.5,1,.7)
        cross(6.87,27.,-1,.8)
        move([(.7,5.2,1.04),(9.,.95,1.04),(18.,2.92,1.04)])
        move([(6.5,-2.,-3.37),(21.,4.,-3.37)])
    elif kind=='market20':
        title='集市 · 20 人连续横穿'
        for x,y in [(-5.25,.38),(-1.75,-.34),(1.75,.42),(5.25,-.39)]:
            post(x,y);post(x,-math.copysign(1.63,y))
        for j,x in enumerate([-6.48,-4.29,-3.5,-2.71,-.79,0.,.79,2.71,3.5,4.29,6.48]):
            crossing_time=1.4+(x-start[0])/.63
            cross(x,crossing_time+(.7 if j%3==0 else -.25),(-1)**j,.68+.05*(j%4),2.05,.18)
        for j,x in enumerate([-4.28,-3.51,-2.72,-.79,0.,.79,2.71,3.5,4.28]):
            # A second wave follows the first in its lane. The first
            # pedestrian steps on to the outer perimeter before the next.
            prev=walkers[1+j]['keyframes']
            sign=(-1)**(j+1)
            old=prev[-1]
            prev.append([old[0]+2.,old[1],sign*3.26])
            cross(x,1.4+(x-start[0])/.63+6.55,sign,.76,2.75,.18)
    else:raise ValueError(kind)
    return dict(start=start,path=path,walls=walls,static=fixed,actors=walkers,kind=kind,seed=seed,
                mode='script',range_m=mid.SPEC["range_max"],fov_deg=360,rays=mid.BINS,timeout_s=135,description=title)

def scene(kind,seed):
    if kind=='plaza20':return plaza(seed)
    return indoors(kind,seed)

def scripted(actor,t):
    """Straight segments with a short acceleration and braking ramp."""
    keys=actor['keyframes']
    for (a,x,y),(b,u,v) in zip(keys,keys[1:]):
        if t>b:continue
        span=b-a
        ramp=min(.56,span*.5)
        h=max(0.,t-a)
        if h<ramp:s=h*h/(2*ramp)
        elif h>span-ramp:s=span-ramp-(span-h)**2/(2*ramp)
        else:s=h-.5*ramp
        f=s/(span-ramp)
        return x+(u-x)*f,y+(v-y)*f
    return tuple(keys[-1][1:])
