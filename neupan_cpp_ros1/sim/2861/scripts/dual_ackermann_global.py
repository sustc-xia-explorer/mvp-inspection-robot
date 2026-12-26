#!/usr/bin/env python3
"""Orientation-grid fallback for local simulation's known STATIC map.

Each graph edge advances to another cell. Changes of heading are checked
along the edge, and the forward start connector is checked against the map.
"""
import heapq
import math


def _length(path):
    return sum(math.dist(a,b) for a,b in zip(path,path[1:]))


def _curve_free(world,points,yaws):
    # The oriented-grid fallback exists because an all-yaw circle can reject
    # a corridor that the actual rectangle fits. Certify the actual tangent
    # poses for rolling connectors, with dense samples and a small buffer.
    if hasattr(world, 'check_budget'): world.check_budget()
    # A rolling shortcut should never cut inside the local replan buffer.
    # Do not globally inflate the entire orientation grid for this check.
    margin=world.margin
    planner=getattr(world,'planner',{})
    if planner.get('dynamic_avoidance',{}).get('adaptive_yield'):
        margin=max(margin,planner['collision_threshold']+planner['local_avoidance']['replan_margin'])
    return all(world.clearance([float(p[0]),float(p[1]),float(yaw)])>=margin+.001
               for p,yaw in zip(points,yaws))


def _round_oriented_route(world,path):
    """Finite-radius fillets for the sparse orientation-grid fallback."""
    limits=world.robot['dual_ackermann'];tan=math.tan(limits.get('rolling_steering_limit',math.radians(35.)))
    minimum=(limits.get('axle_distance',.35)/2+limits.get('track_width',.25)/2*tan)/tan
    result=[path[0]]
    for a,b,c in zip(path,path[1:],path[2:]):
        one,two=math.dist(a,b),math.dist(b,c)
        before=math.atan2(b[1]-a[1],b[0]-a[0]);after=math.atan2(c[1]-b[1],c[0]-b[0])
        angle=math.remainder(after-before,2*math.pi)
        if abs(angle)<1e-6 or abs(angle)>math.radians(100.):result.append(b);continue
        cut=min(1.04*minimum*math.tan(abs(angle)/2),.49*one,.49*two)
        radius=cut/math.tan(abs(angle)/2)
        if radius<minimum*.99:result.append(b);continue
        sign=1. if angle>0 else -1.
        begin=(b[0]-cut*math.cos(before),b[1]-cut*math.sin(before))
        arc=[];yaws=[]
        for i in range(max(12,math.ceil(abs(angle)*radius/.025))+1):
            count=max(12,math.ceil(abs(angle)*radius/.025));yaw=before+angle*i/count
            arc.append((begin[0]+sign*radius*(math.sin(yaw)-math.sin(before)),
                        begin[1]+sign*radius*(math.cos(before)-math.cos(yaw))))
            yaws.append(yaw)
        if _curve_free(world,arc,yaws):result.extend(arc)
        else:result.append(b)
    result.append(path[-1]);return result


def _start_curve(world,start,path,allow_arc=True):
    """G1 cubic connector checked against steering curvature and the map.

    Unlike a sideways first A* edge, the first tangent follows body X. None
    means that a forward rolling connector could not be certified; it does
    not silently authorize a small-angle stationary turn.
    """
    import numpy as np
    direction=math.atan2(path[1][1]-path[0][1],path[1][0]-path[0][0])
    error=abs(math.remainder(direction-start[2],2*math.pi))
    if error<math.radians(8.):
        return path
    limits=world.robot['dual_ackermann']
    tangent=math.tan(limits.get('rolling_steering_limit',math.radians(35.)))
    curvature=tangent/(limits.get('axle_distance',.35)/2+limits.get('track_width',.25)/2*tangent)
    points=np.asarray(path,dtype=float);lengths=np.linalg.norm(np.diff(points,axis=0),axis=1)
    arc=np.r_[0.,np.cumsum(lengths)];total=arc[-1]
    candidates=[];t=np.linspace(0.,1.,65)[:,None];p0=np.array(start[:2]);front=np.array([math.cos(start[2]),math.sin(start[2])])
    for distance in sorted(set(min(total,d) for d in (.75,1.,1.3,1.6,2.,2.5))):
        index=min(len(lengths)-1,int(np.searchsorted(arc,distance,side='right')-1))
        if lengths[index]<1e-8:continue
        fraction=(distance-arc[index])/lengths[index];end=points[index]+fraction*(points[index+1]-points[index])
        forward=(points[index+1]-points[index])/lengths[index];span=float(np.linalg.norm(end-p0))
        for one in (.35,.55,.8,1.1,1.5):
            p1=p0+front*span*one
            for two in (.35,.55,.8,1.1):
                p2=end-forward*span*two
                derivative=3*((1-t)**2*(p1-p0)+2*(1-t)*t*(p2-p1)+t*t*(end-p2))
                second=6*((1-t)*(p2-2*p1+p0)+t*(end-2*p2+p1))
                speeds=np.linalg.norm(derivative,axis=1)
                if speeds.min()<1e-5:continue
                bend=np.abs(derivative[:,0]*second[:,1]-derivative[:,1]*second[:,0])/speeds**3
                if bend.max()>curvature*.92:continue
                curve=(1-t)**3*p0+3*(1-t)**2*t*p1+3*(1-t)*t*t*p2+t**3*end
                # Circle clearance is conservative for every body orientation.
                yaws=np.arctan2(derivative[:,1],derivative[:,0])
                if not _curve_free(world,curve,yaws):continue
                result=[tuple(p) for p in curve]+[tuple(p) for p in points[index+1:] if math.dist(p,end)>1e-8]
                candidates.append((_length(result),result))
    if candidates:return min(candidates,key=lambda v:v[0])[1]
    if not allow_arc:return None
    # A single cubic is insufficient for a short sideways goal: first roll an
    # arc, then merge with another G1 curve. This avoids inventing a >100 deg
    # stopped turn in otherwise open space merely to reach a 90 deg target.
    sign=1. if math.remainder(direction-start[2],2*math.pi)>=0. else -1.
    for radius in (1.10/curvature,1.45/curvature):
        for degrees in (45.,70.,90.,120.,150.,180.,-90.,-120.,-150.,-180.):
            angle=sign*math.radians(degrees)
            curve=[]
            for theta in np.linspace(0.,angle,25):
                curve.append((start[0]+sign*radius*(math.sin(start[2]+theta)-math.sin(start[2])),
                              start[1]+sign*radius*(math.cos(start[2])-math.cos(start[2]+theta))))
            yaws=np.linspace(start[2],start[2]+angle,len(curve))
            if not _curve_free(world,curve,yaws):continue
            for distance in (.75,1.3,2.):
                j=min(len(points)-1,max(1,int(np.searchsorted(arc,min(total,distance)))))
                tail=[curve[-1]]+[tuple(p) for p in points[j:]]
                if len(tail)<2 or math.dist(tail[0],tail[1])<1e-6:continue
                tail_direction=math.atan2(tail[1][1]-tail[0][1],tail[1][0]-tail[0][0])
                if abs(math.remainder(tail_direction-start[2]-angle,2*math.pi))>math.radians(90.):continue
                merged=_start_curve(world,[*curve[-1],start[2]+angle],tail,allow_arc=False)
                if merged is None:continue
                if merged is tail:
                    # The small-angle shortcut in _start_curve returns its
                    # input. Here that input contains a NEW chord, which has
                    # never been checked by A* or the rolling-arc certificate.
                    step=min(world.resolution/2,world.global_options.get('path_spacing',.04))
                    count=max(1,math.ceil(math.dist(tail[0],tail[1])/step))
                    bridge=np.linspace(tail[0],tail[1],count+1)
                    if not _curve_free(world,bridge,[tail_direction]*(count+1)):continue
                    merged=[tuple(p) for p in bridge]+tail[2:]
                result=curve+merged[1:]
                candidates.append((_length(result),result))
    return min(candidates,key=lambda v:v[0])[1] if candidates else None


def _tangent_start(world, start, path, steering):
    """Forward CSC connections to the original path with an exact end tangent.

    Test both left and right turns. A heading reversal cannot be certified
    by looking for zero speed only at sampled parameters of a cubic.
    """
    limits = world.robot['dual_ackermann']
    rolling = limits.get('rolling_steering_limit', math.radians(35))
    if not rolling <= steering < limits.get('steering_limit', math.radians(65)):
        raise ValueError('Connector steering must fit inside mechanical limits')
    def radius(theta):
        return limits.get('track_width', .25)/2 + limits.get('axle_distance', .35)/(2*math.tan(theta))
    r0, r1 = radius(rolling), radius(steering)
    spacing = min(.02, world.global_options.get('path_spacing', .04))
    def circle(p, yaw, signed_radius):
        return (p[0]-signed_radius*math.sin(yaw), p[1]+signed_radius*math.cos(yaw))
    def tangent(center, yaw, signed_radius):
        return circle(center, yaw, -signed_radius)
    length = _length(path)
    trials = []
    for distance in sorted({min(length, v) for v in (.55, .75, 1., 1.3, 1.6, 2., 2.5, 3.)}):
        left = distance
        for j,(a,b) in enumerate(zip(path,path[1:])):
            span = math.dist(a,b)
            if span < 1e-8:
                continue
            if left > span+1.e-7:
                left -= span
                continue
            end = tuple(a[k]+(b[k]-a[k])*min(1.,left/span) for k in range(2))
            yaw = math.atan2(b[1]-a[1], b[0]-a[0])
            suffix = [v for v in path[j+1:] if math.dist(v,end)>1e-8]
            break
        else:
            continue
        for r in sorted({r0*1.15,r0,(r0+r1)/2,r1}, reverse=True):
            for first, last in ((1,-1),(-1,1),(1,1),(-1,-1)):
                c0 = circle(start, start[2], first*r)
                c1 = circle(end, yaw, last*r)
                d = math.dist(c0,c1)
                if d < abs(first-last)*r+1.e-7:
                    continue
                beta = math.atan2(c1[1]-c0[1], c1[0]-c0[0])+math.asin((first-last)*r/d)
                alpha = first*((first*(beta-start[2]))%(2*math.pi))
                gamma = last*((last*(yaw-beta))%(2*math.pi))
                angle = abs(alpha)+abs(gamma)
                if angle>2*math.pi or abs(gamma)>math.pi:
                    continue
                p = tangent(c0,beta,first*r)
                q = tangent(c1,beta,last*r)
                cost = r*angle + math.dist(p,q)-distance+.06*angle
                # Prefer a normal rolling start whenever it fits.
                cost += 3.*max(0.,r0/r-1.)
                trials.append((cost,r,first,last,c0,c1,alpha,gamma,beta,p,q,suffix))
    for _,r,first,last,c0,c1,alpha,gamma,beta,p,q,suffix in sorted(trials,key=lambda z:z[0]):
        curve, headings = [tuple(start[:2])], [start[2]]
        def arc(c, sign, yaw, delta):
            count = math.ceil(abs(delta)*r/spacing)
            for k in range(1,count+1):
                theta = yaw+delta*k/count
                headings.append(theta)
                curve.append(tangent(c,theta,sign*r))
        arc(c0,first,start[2],alpha)
        n = math.ceil(math.dist(p,q)/spacing)
        for k in range(1,n+1):
            curve.append(tuple(p[i]+(q[i]-p[i])*k/n for i in (0,1)))
            headings.append(beta)
        arc(c1,last,beta,gamma)
        if _curve_free(world,curve,headings):
            return curve+suffix
    return None


def connect_forward_start(world,start,path):
    """Reject starts without a checked, forward rolling connector."""
    if len(path)<2:return path
    steering = getattr(world,'planner',{}).get('local_avoidance',{}).get('connector_steering',0.)
    if steering:
        direction = math.atan2(path[1][1]-path[0][1],path[1][0]-path[0][0])
        angle = abs(math.remainder(direction-start[2],2*math.pi))
        joined = _start_curve(world,start,path,allow_arc=False) if angle<math.pi/2 else None
        if joined is None:
            joined = _tangent_start(world,start,path,steering)
    else:
        joined=_start_curve(world,start,path)
    if joined is not None:return joined
    raise ValueError('No collision-free forward start connector within the steering limit')


def route(world,start,goal):
    heading_offset=getattr(world,'heading_offset',0.)
    directions=[(1,0),(1,1),(0,1),(-1,1),(-1,0),(-1,-1),(0,-1),(1,-1)]
    margin=world.margin;source=world.cell(start);target=world.cell(goal)
    gaps={};free_cache={}
    def in_map(c):return 0<=c[0]<world.nx and 0<=c[1]<world.ny
    def gap(c):
        if c not in gaps:gaps[c]=world.point_clearance(*world.point(c))
        return gaps[c]
    obstacles=[(cx,cy,math.cos(yaw),math.sin(yaw),length/2,width/2)
               for cx,cy,yaw,length,width in world.rectangles]
    def pose_gap(x,y,heading):
        yaw=heading*math.pi/4+heading_offset
        if hasattr(world, 'pose_clearance'):
            return world.pose_clearance(x,y,yaw)
        c,s=math.cos(yaw),math.sin(yaw);hx,hy=world.robot['length']/2,world.robot['width']/2
        fx=abs(c)*hx+abs(s)*hy;fy=abs(s)*hx+abs(c)*hy
        result=min(world.width/2-abs(x)-fx,world.height/2-abs(y)-fy)
        # Separating-axis gap is a conservative lower bound on Euclidean OBB
        # separation. It avoids four-body-edge x every-wall-edge Python loops.
        for cx,cy,oc,os,ox,oy in obstacles:
            dx,dy=cx-x,cy-y;cc=abs(c*oc+s*os);ss=abs(c*os-s*oc)
            sep=max(abs(dx*c+dy*s)-hx-cc*ox-ss*oy,
                    abs(-dx*s+dy*c)-hy-ss*ox-cc*oy,
                    abs(dx*oc+dy*os)-ox-cc*hx-ss*hy,
                    abs(-dx*os+dy*oc)-oy-ss*hx-cc*hy)
            result=min(result,sep)
            if result<margin:return result
        for cx,cy,radius in world.scene['circles']:
            dx,dy=cx-x,cy-y;qx,qy=abs(dx*c+dy*s)-hx,abs(-dx*s+dy*c)-hy
            result=min(result,math.hypot(max(qx,0),max(qy,0))+min(max(qx,qy),0)-radius)
        return result
    def free(c,h):
        key=(*c,h)
        if key not in free_cache:
            free_cache[key]=in_map(c) and (gap(c)-world.radius>=margin or pose_gap(*world.point(c),h)>=margin)
        return free_cache[key]
    initial=round((start[2]-heading_offset)/(math.pi/4))%8
    if not free(source,initial):raise ValueError('No route for the oriented FW-mini footprint: initial pose')
    # Quantization is only for static path search; the actual plant yaw is continuous.
    states=[(*source,initial)]
    costs={s:abs(math.atan2(math.sin(s[2]*math.pi/4+heading_offset-start[2]),math.cos(s[2]*math.pi/4+heading_offset-start[2])))*.25 for s in states}
    parent={s:None for s in states}
    heuristic=lambda c:math.dist(world.point(c),goal)
    queue=[(costs[s]+heuristic(s[:2]),costs[s],s) for s in states];heapq.heapify(queue)
    found=None;expanded=0
    while queue:
        if hasattr(world, 'check_budget'): world.check_budget()
        _,g,s=heapq.heappop(queue)
        if g>costs[s]+1e-10:continue
        expanded+=1
        if s[:2]==target:found=s;break
        c=s[:2];h=s[2]
        candidates=[]
        for turn in (0,1,-1):
            hh=(h+turn)%8
            dx,dy=directions[hh];n=(c[0]+dx,c[1]+dy)
            if not free(n,hh):continue
            a,b=world.point(c),world.point(n)
            if all(pose_gap(a[0]+(b[0]-a[0])*f,a[1]+(b[1]-a[1])*f,h+turn*f)>=margin
                   for f in (.25,.5,.75)):
                distance=math.hypot(dx,dy)*world.resolution
                cost=distance*world.planning_penalty(max(0.,min(gap(c),gap(n))-world.radius))
                candidates.append(((*n,hh),cost+.60*abs(turn)))
        for successor,step in candidates:
            candidate=g+step
            if candidate<costs.get(successor,float('inf')):
                costs[successor]=candidate;parent[successor]=s
                heapq.heappush(queue,(candidate+heuristic(successor[:2]),candidate,successor))
    if found is None:raise ValueError('No route for the oriented FW-mini footprint')
    chain=[]
    while found is not None:chain.append(found);found=parent[found]
    chain.reverse();points=[tuple(start[:2])]
    for s in chain:
        p=world.point(s[:2])
        if math.dist(p,points[-1])<1e-8:continue
        while len(points)>1:
            a,b=points[-2],points[-1];ux,uy=b[0]-a[0],b[1]-a[1];vx,vy=p[0]-b[0],p[1]-b[1]
            if abs(ux*vy-uy*vx)>1e-9 or ux*vx+uy*vy<=0:break
            points.pop()
        points.append(p)
    if math.dist(points[-1],goal)>1e-8:points[-1]=tuple(goal)
    if len(points)<2:points.append(tuple(goal))
    # Remove the artificial 2.5cm start-to-cell-center diagonal if the first
    # real straight segment is safe. Otherwise a narrow corridor would demand
    # a pointless 45-degree spin solely to visit the grid center.
    if len(points)>2 and math.dist(points[0],points[1])<world.resolution*1.1:
        a,b=points[0],points[2];yaw=math.atan2(b[1]-a[1],b[0]-a[0]);h=yaw/(math.pi/4)
        count=max(1,math.ceil(math.dist(a,b)/(world.resolution/2)))
        if all(pose_gap(a[0]+(b[0]-a[0])*i/count,a[1]+(b[1]-a[1])*i/count,h)>=margin for i in range(count+1)):
            points.pop(1)
    world.route_expanded_states=expanded
    points=_round_oriented_route(world,points)
    world.route_backend='orientation_grid_forward_rolling'
    points=connect_forward_start(world,start,points)
    return points
