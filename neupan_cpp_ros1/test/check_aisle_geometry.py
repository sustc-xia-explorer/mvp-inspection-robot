#!/usr/bin/env python3
"""Offline geometric witness, strictly independent of the controller.

Use the known stationary cart and rectangular shelves to ask if a smooth
forward path exists. A failed fit does not prove the aisle impassable.
"""
import argparse
import json
from pathlib import Path
import sys
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import minimize

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from rviz_sim import World


def fit(world, config):
    robot, dual = world.robot, world.robot['dual_ackermann']
    a,b = robot['length']/2,robot['width']/2
    axle,track = dual['axle_distance']/2,dual['track_width']/2
    tangent = np.tan(dual['rolling_steering_limit'])
    curvature_limit = tangent/(axle+track*tangent)
    cart, = world.dynamic.discs
    xc,yc = cart.position
    knots = np.array([-3.,-2.55,-2.1,-1.8,-1.55,-1.25,-1.,-.75,-.5,-.2,.15,.65,1.4,2.2,3.])
    start = -.29*np.exp(-((knots[1:-1]+1.)/.85)**2)
    def spline(z):
        return CubicSpline(knots,np.r_[0.,z[:-1],0.],bc_type='clamped')
    def shape(s,x):
        dy = s(x,1)
        curvature = s(x,2)/(1.+dy**2)**1.5
        wheel = np.arctan2(axle*curvature, 1.-track*np.abs(curvature))
        speed = config['ref_speed']
        rate = np.diff(wheel)/np.hypot(np.diff(x),np.diff(s(x)))*speed
        return s(x),np.arctan(dy),curvature,rate
    x = np.linspace(-3.,3.,151)
    def constraints(z):
        y,yaw,k,rate = shape(spline(z),x)
        c,s = np.cos(yaw),np.sin(yaw)
        dx,dy = xc-x,yc-y
        gap = np.hypot(np.maximum(0.,np.abs(c*dx+s*dy)-a),
                       np.maximum(0.,np.abs(c*dy-s*dx)-b))-cart.radius
        # Separating axes give a conservative clearance bound to each shelf.
        for px,py,angle,length,width in world.rectangles:
            if abs(py)>1.2 or abs(px)>3.5:
                continue
            assert angle == 0.
            dx,dy = px-x,py-y
            u,v = length/2,width/2
            bound = np.maximum.reduce([np.abs(dx)-u-a*np.abs(c)-b*np.abs(s),
                np.abs(dy)-v-b*np.abs(c)-a*np.abs(s),
                np.abs(c*dx+s*dy)-a-u*np.abs(c)-v*np.abs(s),
                np.abs(c*dy-s*dx)-b-v*np.abs(c)-u*np.abs(s)])
            gap = np.minimum(gap,bound)
        return np.r_[gap-z[-1], .95*curvature_limit-np.abs(k),
                     .9*dual['steering_rate']-np.abs(rate)]
    result = minimize(lambda z:-z[-1]+.002*np.sum(z[:-1]**2),np.r_[start,.12],
                      method='SLSQP', constraints=dict(type='ineq',fun=constraints),
                      bounds=[(-.42,.06)]*len(start)+[(0.,.3)], options=dict(maxiter=70,ftol=1e-8))
    # Independently verify with the original rectangle-to-segment and
    # rectangle-to-circle distances at 5 mm longitudinal spacing.
    axis = np.linspace(-3.,3.,1201)
    yy,heading,kk,rates = shape(spline(result.x),axis)
    gaps = [world.clearance(p) for p in zip(axis,yy,heading)]
    return dict(fit_converged=bool(result.success), knots=knots.tolist(),
                offsets=spline(result.x)(knots).tolist(), longitudinal_step_m=.005,
                min_gap_m=float(min(gaps)), peak_curvature=float(max(abs(kk))),
                curvature_limit=float(curvature_limit), peak_steer_rate=float(max(abs(rates))),
                steer_rate_limit=dual['steering_rate'], speed_for_rate_mps=config['ref_speed'],
                controller_input=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('scenes',nargs='+',type=Path)
    p.add_argument('--config',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    records={}
    for scene in args.scenes:
        w=World(scene,args.config)
        records[scene.stem]=fit(w,w.planner)
        print(scene.stem,records[scene.stem]['min_gap_m'],flush=True)
        args.output.write_text(json.dumps(records,indent=2)+'\n')
