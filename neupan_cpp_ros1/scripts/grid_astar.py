#!/usr/bin/env python3
"""Shared eight-neighbour A*, clearance costs and checked Bezier smoothing.

Used unchanged by the analytic simulator and real OccupancyGrid adapter.
Vehicle-specific forward connectors and orientation fallback live in
``dual_ackermann_global``. Unknown-space policy belongs to the map adapter.
"""
import heapq
import math


def route(world, start_pose, goal):
    start = start_pose
    start, goal = tuple(start[:2]), tuple(goal[:2])
    source, target = world.cell(start), world.cell(goal)
    if not world.free(source) or not world.free(target):
        if world.robot['kinematics']=='dual_ackermann':
            from dual_ackermann_global import route
            return route(world,[*start,world.planning_yaw],goal)
        raise ValueError('Start/goal is outside the map or inside the inflated obstacle margin')
    queue, cost, parent = [(math.dist(source, target), 0., source)], {source: 0.}, {}
    while queue:
        if hasattr(world, "check_budget"): world.check_budget()
        _, g, current = heapq.heappop(queue)
        if g > cost[current]+1e-10:
            continue
        if current == target:
            break
        for dx, dy in [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]:
            neighbour = current[0]+dx, current[1]+dy
            if not world.free(neighbour):
                continue
            if dx and dy and (not world.free((current[0]+dx, current[1])) or
                              not world.free((current[0], current[1]+dy))):
                continue
            penalty = world.planning_penalty(min(world.planning_gaps[current],world.planning_gaps[neighbour]))
            candidate = g+math.hypot(dx, dy)*penalty
            if candidate < cost.get(neighbour, float('inf')):
                cost[neighbour], parent[neighbour] = candidate, current
                heapq.heappush(queue, (candidate+math.dist(neighbour, target), candidate, neighbour))
    else:
        if world.robot['kinematics']=='dual_ackermann':
            from dual_ackermann_global import route
            return route(world,[*start,world.planning_yaw],goal)
        raise ValueError('No route for the inflated FW-mini footprint')
    cells = [target]
    while cells[-1] != source:
        cells.append(parent[cells[-1]])
    raw = [start]+[world.point(c) for c in reversed(cells)]+[goal]
    raw = [p for i, p in enumerate(raw) if not i or math.dist(p, raw[i-1]) > 1e-8]
    prefix_cost = [0.]
    if world.clearance_weight > 0:
        for a,b in zip(raw,raw[1:]):
            prefix_cost.append(prefix_cost[-1]+world.segment_cost(a,b))
    sparse, index = [raw[0]], 0
    while index < len(raw)-1:
        end = len(raw)-1
        while end > index+1:
            feasible = world.segment_free(raw[index],raw[end])
            if feasible and (world.clearance_weight <= 0 or world.segment_cost(raw[index],raw[end])
                             <= 1.02*(prefix_cost[end]-prefix_cost[index])):
                break
            end -= 1
        if not world.segment_free(raw[index], raw[end]):
            raise ValueError('Start/goal cannot connect safely to the grid')
        sparse.append(raw[end])
        index = end
    # Round corners with quadratic Bezier arcs; retain the original corner
    # if any sampled arc segment leaves the inflated free space.
    rounded = [sparse[0]]
    for a, b, c in zip(sparse, sparse[1:], sparse[2:]):
        cut = min(float(world.global_options.get('corner_cut', .45)), .3*math.dist(a, b), .3*math.dist(b, c))
        p = tuple(b[k]+(a[k]-b[k])*cut/math.dist(a, b) for k in (0, 1))
        q = tuple(b[k]+(c[k]-b[k])*cut/math.dist(b, c) for k in (0, 1))
        arc = [tuple((1-t)**2*p[k]+2*t*(1-t)*b[k]+t*t*q[k] for k in (0, 1))
               for t in [i/12 for i in range(13)]]
        chain = [rounded[-1]]+arc
        if all(world.segment_free(x, y) for x, y in zip(chain, chain[1:])):
            rounded.extend(arc)
        else:
            rounded.append(b)
    rounded.append(sparse[-1])
    path = [rounded[0]]
    for a, b in zip(rounded, rounded[1:]):
        spacing = float(world.global_options.get('path_spacing', .04))
        count = max(1, math.ceil(math.dist(a, b)/spacing))
        path.extend(tuple(a[k]+(b[k]-a[k])*i/count for k in (0, 1)) for i in range(1, count+1))
    if len(path) < 2:
        path.append(goal)
    world.route_backend='circular_grid_astar'
    if (world.robot['kinematics']=='dual_ackermann' and
            world.robot['dual_ackermann'].get('continuous_turns',False) and
            not getattr(world,'_connecting_forward_start',False)):
        from dual_ackermann_global import connect_forward_start
        path=connect_forward_start(world,start_pose,path)
    return path
