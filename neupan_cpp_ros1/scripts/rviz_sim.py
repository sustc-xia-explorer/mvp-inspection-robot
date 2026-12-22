#!/usr/bin/env python3
"""Interactive ROS1 world for the real neupan_node; no chassis connection."""
import csv
import hashlib
import json
import math
from pathlib import Path
import signal
import sys
import threading
import time

import yaml
import numpy as np

# Also works through catkin's devel-space relay and after catkin install.
sys.path.insert(0, str(Path(__file__).resolve().parent))
import fw_mini_sim_sensor as mid
from planar_kinematics import PlanarPlant, control_difference
from dynamic_obstacles import DynamicObstacles
from simulation_test import (clearance, create_output_directory,
                             ray_range, rotate, sensor_pose)


class World:
    """Analytic obstacles, conservative circular A*, rectangular collision check."""
    def __init__(self, scenario_file, robot_file):
        self.scenario_file, self.robot_file = Path(scenario_file), Path(robot_file)
        self.config = yaml.safe_load(self.scenario_file.read_text())
        self.planner = yaml.safe_load(self.robot_file.read_text())
        self.robot = self.planner['robot']
        if self.robot['kinematics'] not in ('diff', 'omni', 'dual_ackermann'):
            raise ValueError('This virtual plant supports diff, omni or dual_ackermann')
        if self.robot['kinematics']=='dual_ackermann':
            self.robot['dual_ackermann']=self.planner.get('dual_ackermann',{})
        self.fw_mini = self.robot['kinematics']=='dual_ackermann' or (
            math.isclose(self.robot.get('length',0),mid.SHAPE['length']) and
            math.isclose(self.robot.get('width',0),mid.SHAPE['width']))
        if self.fw_mini:
            # Override old sensor blocks at read time, including immutable 147 fixtures.
            self.config['sensor'] = mid.sensor_config()
        self.wall_surfaces, self.static_surfaces = [], []
        self.map_file = self.scenario_file.parent/self.config['map_file']
        environment = yaml.safe_load(self.map_file.read_text())
        self.width, self.height = [float(environment['world'][x]) for x in ('width', 'height')]
        self.resolution = float(self.config.get('resolution', .05))
        self.radius = math.hypot(self.robot['length'], self.robot['width'])/2
        self.radius += abs(self.robot.get('wheelbase', 0))/2
        self.margin = float(self.config.get('safety_margin', .04))
        self.global_options = (self.config.get('omni_global_planner', {})
                               if self.robot['kinematics'] == 'omni' else {})
        if self.robot['kinematics']=='dual_ackermann':
            self.global_options=self.config.get('dual_ackermann_global_planner',{})
            if self.robot['dual_ackermann'].get('continuous_turns',False):
                self.global_options={**self.global_options,
                                     **self.planner.get('dual_ackermann_global_planner',{})}
        self.margin = float(self.global_options.get('safety_margin', self.margin))
        self.fixed_footprint = self.global_options.get('footprint', 'circle') == 'fixed_heading'
        self.clearance_weight = float(self.global_options.get('clearance_weight', 0.))
        self.preferred_clearance = float(self.global_options.get('preferred_clearance', .3))
        self.planning_yaw = float(self.config['initial_pose'][2])
        self.rectangles, self.scene = [], dict(circles=[], walls=[])
        for obstacle in environment['obstacles']:
            shape, pose = obstacle['shape'], obstacle['pose']
            height = shape.get('height',obstacle.get('height'))
            if shape['type'] == 'circle':
                self.static_surfaces.append((pose['x'],pose['y'],shape['radius'],
                                             height or mid.SCENE['obstacle_height']))
                self.scene['circles'].append((pose['x'], pose['y'], shape['radius']))
            elif shape['type'] == 'rectangle':
                rectangle = (pose['x'], pose['y'], pose.get('yaw', 0), shape['length'], shape['width'])
                self.rectangles.append(rectangle)
                x, y, yaw, length, width = rectangle
                corners = []
                for dx, dy in [(-length/2, -width/2), (length/2, -width/2),
                               (length/2, width/2), (-length/2, width/2)]:
                    rx, ry = rotate(dx, dy, yaw)
                    corners.append((x+rx, y+ry))
                for a, b in zip(corners, corners[1:]+corners[:1]):
                    self.scene['walls'].append((*a, *b))
                    self.wall_surfaces.append((*a,*b,height or mid.SCENE['wall_height']))
            else:
                raise ValueError('Unsupported obstacle: '+str(shape['type']))
        # Clicked/real-time obstacles: scanned by the virtual sensor and used
        # for the true collision check, but never added to the static global
        # map or its A* route.
        self.live_circles = []
        self.dynamic = DynamicObstacles(self.config.get('dynamic_obstacles'))
        self.nx, self.ny = math.ceil(self.width/self.resolution), math.ceil(self.height/self.resolution)
        self.prepare_footprint(self.planning_yaw)
        self.occupied, self.blocked = [], set()
        self.planning_gaps = {}
        for j in range(self.ny):
            for i in range(self.nx):
                x, y = self.point((i, j))
                gap = self.point_clearance(x, y)
                self.occupied.append(100 if gap <= self.resolution/math.sqrt(2) else 0)
                # Include cell half-diagonal so every point in a free cell is safe.
                planning_gap = self.planning_clearance(x,y) if self.fixed_footprint else gap-self.radius
                self.planning_gaps[(i,j)] = planning_gap
                if planning_gap <= self.margin+self.resolution/math.sqrt(2):
                    self.blocked.add((i, j))

    def prepare_footprint(self, yaw):
        self.planning_yaw = yaw
        hx,hy = self.robot['length']/2,self.robot['width']/2
        self.foot_x = abs(math.cos(yaw))*hx+abs(math.sin(yaw))*hy
        self.foot_y = abs(math.sin(yaw))*hx+abs(math.cos(yaw))*hy
        self.expanded_rectangles = []
        for x,y,angle,length,width in getattr(self, 'rectangles', []):
            relative = yaw-angle
            ex = abs(math.cos(relative))*hx+abs(math.sin(relative))*hy
            ey = abs(math.sin(relative))*hx+abs(math.cos(relative))*hy
            self.expanded_rectangles.append((x,y,angle,length+2*ex,width+2*ey))

    def planning_clearance(self, x, y):
        if not self.fixed_footprint:
            return self.point_clearance(x,y)-self.radius
        # A conservative bounding rectangle of each Minkowski sum. Body yaw is
        # fixed for Python omni, so this is tighter than an all-yaw circle.
        result = min(self.width/2-abs(x)-self.foot_x,
                     self.height/2-abs(y)-self.foot_y)
        for cx,cy,yaw,length,width in self.expanded_rectangles:
            px,py = rotate(x-cx,y-cy,-yaw)
            qx,qy = abs(px)-length/2,abs(py)-width/2
            result = min(result,math.hypot(max(qx,0),max(qy,0))+min(max(qx,qy),0))
        for cx,cy,radius in self.scene['circles']:
            result = min(result,math.hypot(x-cx,y-cy)-radius-self.radius)
        return result

    def planning_penalty(self, gap):
        return 1.+self.clearance_weight*(max(0.,self.preferred_clearance-gap)/self.preferred_clearance)**2

    def segment_cost(self, a, b):
        length = math.dist(a,b)
        count = max(1,math.ceil(length/(self.resolution/2)))
        return length*sum(self.planning_penalty(self.planning_clearance(
            a[0]+(b[0]-a[0])*k/count,a[1]+(b[1]-a[1])*k/count))
            for k in range(count+1))/(count+1)

    def point_clearance(self, x, y):
        result = min(self.width/2-abs(x), self.height/2-abs(y))
        for cx, cy, yaw, length, width in self.rectangles:
            px, py = rotate(x-cx, y-cy, -yaw)
            qx, qy = abs(px)-length/2, abs(py)-width/2
            gap = math.hypot(max(qx, 0), max(qy, 0))+min(max(qx, qy), 0)
            result = min(result, gap)
        for cx, cy, radius in self.scene['circles']:
            result = min(result, math.hypot(x-cx, y-cy)-radius)
        return result

    def live_scene(self):
        return dict(circles=self.scene['circles']+self.live_circles+self.dynamic.circles(),
                    walls=self.scene['walls'])

    def static_rotation_clearance(self, pose):
        # The original static fixtures explicitly provide a known map. An
        # unknown rear sweep in a dynamic world needs an independent sensor.
        if self.live_circles or self.dynamic.discs:
            return False
        return self.point_clearance(*pose[:2])-self.radius >= max(.10, self.planner['collision_threshold'])

    def set_dynamic_time(self, elapsed, vehicle=None):
        self.dynamic.update(elapsed, vehicle)

    def clearance(self, state):
        if self.point_clearance(*state[:2]) <= 0:
            return min(0, self.point_clearance(*state[:2]))
        return clearance(state, self.live_scene(), self.robot['length'], self.robot['width'],
                         self.robot.get('wheelbase', 0)/2)

    def surfaces(self):
        return (self.static_surfaces + [(*c,mid.SCENE['obstacle_height']) for c in self.live_circles] +
                [(*d.position,d.radius,d.height) for d in self.dynamic.discs])

    def observe(self, sensor, state, motion, dt=mid.PERIOD, confirm=True):
        return sensor.observe(state,self.wall_surfaces,self.surfaces(),motion,dt,confirm)

    def scan(self, state):
        if self.fw_mini:
            _,_,_,ranges,xy = mid.measure(state,self.wall_surfaces,self.surfaces())
            return np.where(np.isfinite(ranges),ranges,np.nan).tolist(),mid.to_map(state,xy).tolist()
        sensor = self.config['sensor']
        scene = self.live_scene()
        sx, sy, yaw = sensor_pose(state, sensor['offset'])
        beams, limit = int(sensor['beams']), float(sensor['range_max'])
        ranges, points = [], []
        for i in range(beams):
            angle_min,angle_max=sensor.get('angle_min',-math.pi),sensor.get('angle_max',math.pi)
            angle = angle_min+(angle_max-angle_min)*i/(beams-1)
            direction = (math.cos(yaw+angle), math.sin(yaw+angle))
            distance = ray_range((sx, sy), direction, scene['circles'], scene['walls'], limit)
            if distance < sensor['range_min']:
                distance = float('nan')
            ranges.append(distance)
            if math.isfinite(distance):
                points.append((sx+distance*direction[0], sy+distance*direction[1]))
        return ranges, points

    def point(self, cell):
        return (-self.width/2+(cell[0]+.5)*self.resolution,
                -self.height/2+(cell[1]+.5)*self.resolution)

    def cell(self, point):
        return (math.floor((point[0]+self.width/2)/self.resolution),
                math.floor((point[1]+self.height/2)/self.resolution))

    def free(self, cell):
        return 0 <= cell[0] < self.nx and 0 <= cell[1] < self.ny and cell not in self.blocked

    def segment_free(self, a, b):
        count = max(1, math.ceil(math.dist(a, b)/(self.resolution/2)))
        return all(self.planning_clearance(a[0]+(b[0]-a[0])*k/count, a[1]+(b[1]-a[1])*k/count)
                   > self.margin for k in range(count+1))

    def route(self, start, goal):
        start_pose=[*start[:2],start[2] if len(start)>2 else self.planning_yaw]
        if self.robot['kinematics']=='dual_ackermann' and len(start)>2:
            self.planning_yaw=float(start[2])
        if self.fixed_footprint and len(start)>2 and abs(start[2]-self.planning_yaw)>1e-8:
            self.prepare_footprint(start[2])
            self.blocked.clear()
            for j in range(self.ny):
                for i in range(self.nx):
                    gap = self.planning_clearance(*self.point((i,j)))
                    self.planning_gaps[(i,j)] = gap
                    if gap <= self.margin+self.resolution/math.sqrt(2):
                        self.blocked.add((i,j))
        # Explicit test fixtures exercise an unsmoothed external right-angle
        # path. They apply only at the configured initial pose/default goal;
        # subsequent interactive goals continue to use the normal A* planner.
        if (math.dist(start[:2],self.config['initial_pose'][:2])<.1 and
                abs(math.atan2(math.sin(start[2]-self.config['initial_pose'][2]),
                               math.cos(start[2]-self.config['initial_pose'][2])))<1e-6 and
                math.dist(goal[:2],self.config['default_goal'][:2])<1e-6):
            fixture=self.config.get('test_reference_path')
            via=self.config.get('test_via_points')
            if fixture:
                if (math.dist(fixture[0],start[:2])>.1 or math.dist(fixture[-1],goal[:2])>1e-6 or
                        not all(self.segment_free(a,b) for a,b in zip(fixture,fixture[1:]))):
                    raise ValueError('Unsafe test reference path')
                return [tuple(p) for p in fixture]
            if via:
                path=[]
                # Clear fixture keys only in a local copy to avoid recursion.
                saved=self.config
                self.config={k:v for k,v in saved.items() if k not in ('test_via_points','test_reference_path')}
                try:
                    for a,b in zip(via,via[1:]):
                        part=self.route([*a,start[2]],b)
                        path.extend(part if not path else part[1:])
                finally:self.config=saved
                return path
        from grid_astar import route
        return route(self, start_pose, goal)


def run_ros():
    mid.check_pause()
    import rospy
    import tf2_ros
    from fw_mini_sim_ros import RosSensor
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, PointStamped, Twist, TwistStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as ROSPath
    from sensor_msgs.msg import LaserScan, PointCloud2
    from std_msgs.msg import Bool
    from diagnostic_msgs.msg import DiagnosticArray
    from std_srvs.srv import Trigger, TriggerResponse
    from visualization_msgs.msg import Marker, MarkerArray

    class Simulation:
        def __init__(self):
            if rospy.get_param('/use_sim_time', False):
                raise RuntimeError('This simulator uses wall time; use a ROS master with /use_sim_time=false')
            self.world = World(rospy.get_param('~scenario_file'), rospy.get_param('~config_file'))
            self.frame = rospy.get_param('~map_frame', 'neupan_sim/map')
            self.odom_frame = rospy.get_param('~odom_frame', 'neupan_sim/odom')
            self.base = rospy.get_param('~base_frame', 'neupan_sim/base_link')
            self.laser = rospy.get_param('~laser_frame', 'neupan_sim/laser')
            self.state = list(self.world.config['initial_pose'])
            self.plant = PlanarPlant(self.world.robot)
            self.omni = self.plant.model == 'omni'
            if self.world.clearance(self.state) <= 0:
                raise ValueError('Initial pose collides with an obstacle')
            self.lock = threading.RLock()
            self.command, self.receipt = (0., 0.), 0.
            self.applied = (0., 0.)
            self.emergency = False
            self.proximity_stop = False
            self.dynamic_started = None
            self.cloud_mode = bool(rospy.get_param('~pointcloud_input',False))
            self.diagnostic = {}
            self.max_acceleration = [0., 0.]
            self.goal, self.pending_goal, self.pending_pose = None, None, None
            self.active, self.acknowledged, self.arrived, self.collided = False, False, False, False
            self.min_clearance, self.collisions = float('inf'), 0
            self.goal_history = []
            self.history = ROSPath()
            self.tf, self.static = tf2_ros.TransformBroadcaster(), tf2_ros.StaticTransformBroadcaster()
            self.applied_pub = rospy.Publisher('applied_cmd_vel', TwistStamped, queue_size=1)
            self.coverage_pub=rospy.Publisher('rotation_clearance',Bool,queue_size=1)
            self.sensors = RosSensor(self,rospy.get_param('~fastlio',False))
            self.scan_pub = rospy.Publisher('scan', LaserScan, queue_size=1)
            self.cloud_pub = rospy.Publisher('obstacle_cloud', PointCloud2, queue_size=1)
            self.capability_pub = rospy.Publisher('proximity_guard_alive',Bool,queue_size=1)
            self.map_pub = rospy.Publisher('map', OccupancyGrid, queue_size=1, latch=True)
            self.obstacles_pub = rospy.Publisher('obstacles', MarkerArray, queue_size=1, latch=True)
            self.live_pub = rospy.Publisher('live_obstacles', MarkerArray, queue_size=1, latch=True)
            self.markers_pub = rospy.Publisher('vehicle', MarkerArray, queue_size=1)
            self.path_pub = rospy.Publisher('initial_path', ROSPath, queue_size=1, latch=True)
            self.trace_pub = rospy.Publisher('actual_path', ROSPath, queue_size=1)
            self.odom_pub = rospy.Publisher('odom', Odometry, queue_size=1)
            self.subs = [rospy.Subscriber('emergency_stop', Bool, self.on_emergency, queue_size=1),
                         rospy.Subscriber('proximity_stop', Bool, self.on_proximity, queue_size=1),
                         rospy.Subscriber('diagnostics', DiagnosticArray, self.on_diagnostics, queue_size=1),
                         rospy.Subscriber('cmd_vel', Twist, self.on_command, queue_size=1),
                         rospy.Subscriber('goal', PoseStamped, self.on_goal, queue_size=1),
                         rospy.Subscriber('initialpose', PoseWithCovarianceStamped, self.on_pose, queue_size=1),
                         rospy.Subscriber('neupan_arrive', Bool, self.on_arrive, queue_size=1),
                         rospy.Subscriber('neupan_initial_path', ROSPath, self.on_reference, queue_size=1),
                         rospy.Subscriber('clicked_point', PointStamped, self.on_clicked_point, queue_size=10)]
            rospy.Service('~clear_live_obstacles', Trigger, self.clear_live_obstacles)
            output = Path(rospy.get_param('~output', str(Path.home()/'neupan_sim_results/rviz'))).expanduser()
            self.output = create_output_directory(output)
            self.log = (self.output/'trajectory.csv').open('w', newline='')
            self.dynamic_log = (self.output/'dynamic_obstacles.csv').open('w',newline='')
            self.dynamic_writer = csv.DictWriter(self.dynamic_log,
                fieldnames=['time','name','x','y','vx','vy','radius','height'])
            self.dynamic_writer.writeheader()
            self.writer = csv.writer(self.log)
            self.writer.writerow(['wall_seconds', 'x', 'y', 'yaw', 'raw_vx' if self.omni else 'raw_v', 'raw_vy' if self.omni else 'raw_w',
                                  'applied_vx' if self.omni else 'applied_v',
                                  'applied_vy' if self.omni else 'applied_w', 'true_clearance', 'arrived', 'collision',
                                  'dt', 'acceleration', 'direction_rate' if self.omni else 'angular_acceleration', 'stop_override',
                                  'solved','solver_status','planner_ms','control_speed','control_direction',
                                  'active','acknowledged','goal_x','goal_y','goal_distance']+
                                 (['motion_phase','steering_alignment']+['steer_'+str(i) for i in range(4)]
                                  if self.plant.model=='dual_ackermann' else [])+['ros_stamp_ns'])
            (self.output/'planner.yaml').write_text(self.world.robot_file.read_text())
            (self.output/'scenario.yaml').write_text(yaml.safe_dump(self.world.config,sort_keys=False))
            mid.save_metadata(self.output, fastlio=self.sensors.fastlio)
            (self.output/'map.yaml').write_text(self.world.map_file.read_text())
            model = Path(rospy.get_param('~dune_checkpoint'))
            (self.output/'run.json').write_text(json.dumps(dict(
                backend='ros_rviz', kinematics=self.plant.model, model=str(model),
                model_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
                config_sha256=hashlib.sha256(self.world.robot_file.read_bytes()).hexdigest(),
                scenario_file=str(self.world.scenario_file), output=str(self.output),
                command_topic=rospy.resolve_name('cmd_vel')), indent=2)+'\n')
            self.started = time.monotonic()
            self.publish_static()
            rospy.loginfo('FW-mini simulation ready. Use RViz 2D Nav Goal. Results: %s', self.output)

        def on_proximity(self, msg):
            with self.lock:self.proximity_stop=msg.data

        def on_emergency(self, msg):
            with self.lock:
                self.emergency = msg.data

        def on_diagnostics(self, msg):
            if msg.status:
                with self.lock:
                    self.diagnostic = {entry.key:entry.value for entry in msg.status[0].values}

        def on_command(self, msg):
            with self.lock:
                if self.acknowledged:
                    self.command = (msg.linear.x, msg.linear.y if self.omni else msg.angular.z)
                    self.receipt = time.monotonic()

        def on_reference(self, msg):
            with self.lock:
                if self.active and self.goal and msg.poses:
                    end = msg.poses[-1].pose.position
                    self.acknowledged = math.hypot(end.x-self.goal[0], end.y-self.goal[1]) < .001

        def on_arrive(self, msg):
            with self.lock:
                if (self.active and self.acknowledged and self.goal and msg.data and
                        math.dist(self.state[:2], self.goal) < self.world.planner['ipath']['arrive_threshold']):
                    if not self.arrived and self.goal_history:
                        self.goal_history[-1].update(status='arrived', final_pose=list(self.state),
                            goal_error=math.dist(self.state[:2], self.goal),
                            arrived_wall_seconds=time.monotonic()-self.started)
                    self.arrived = True

        def on_goal(self, msg):
            if msg.header.frame_id != self.frame:
                rospy.logwarn('Goal frame must be %s', self.frame)
                return
            with self.lock:
                self.active, self.acknowledged = False, False
                self.command = (0., 0.)
                self.pending_goal = (msg.pose.position.x, msg.pose.position.y)

        def on_pose(self, msg):
            if msg.header.frame_id != self.frame:
                rospy.logwarn('Initial pose frame must be %s', self.frame)
                return
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            with self.lock:
                self.pending_pose = [p.x, p.y, yaw]

        def on_clicked_point(self, msg):
            if msg.header.frame_id and msg.header.frame_id != self.frame:
                rospy.logwarn('Clicked point frame must be %s', self.frame)
                return
            radius = float(rospy.get_param('~live_obstacle_radius', .2))
            with self.lock:
                self.world.live_circles.append((msg.point.x, msg.point.y, radius))
                self.publish_live_obstacles()
            rospy.loginfo('Live obstacle added at (%.2f, %.2f), radius %.2f m', msg.point.x, msg.point.y, radius)

        def clear_live_obstacles(self, _request):
            with self.lock:
                count = len(self.world.live_circles)
                self.world.live_circles.clear()
                self.publish_live_obstacles()
            return TriggerResponse(True, 'cleared %d live obstacles' % count)

        def publish_live_obstacles(self):
            stamp = rospy.Time.now()
            array = MarkerArray()
            clear = self.marker(0,Marker.CYLINDER,stamp,'live_obstacles')
            clear.action=Marker.DELETEALL
            array.markers.append(clear)
            surfaces = self.world.surfaces()[len(self.world.static_surfaces):]
            for i, (x, y, radius, height) in enumerate(surfaces):
                marker = self.marker(i, Marker.CYLINDER, stamp, 'live_obstacles')
                marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = x, y, height/2
                marker.scale.x, marker.scale.y, marker.scale.z = 2*radius, 2*radius, height
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1., .15, .1, .95
                array.markers.append(marker)
            from geometry_msgs.msg import Point
            for i,disc in enumerate(self.world.dynamic.discs):
                marker=self.marker(i,Marker.LINE_STRIP,stamp,'dynamic_centre_bounds')
                x0,x1,y0,y1=disc.bounds
                marker.points=[Point(x=x,y=y,z=.01) for x,y in
                               [(x0,y0),(x1,y0),(x1,y1),(x0,y1),(x0,y0)]]
                marker.scale.x=.015
                marker.color.r,marker.color.g,marker.color.b,marker.color.a=.5,.5,1.,.55
                array.markers.append(marker)
            self.live_pub.publish(array)

        def path_message(self, path, stamp):
            msg = ROSPath()
            msg.header.frame_id, msg.header.stamp = self.frame, stamp
            for i, (x, y) in enumerate(path):
                a, b = (path[i], path[i+1]) if i+1 < len(path) else (path[max(0, i-1)], path[i])
                yaw = math.atan2(b[1]-a[1], b[0]-a[0])
                pose = PoseStamped()
                pose.header = msg.header
                pose.pose.position.x, pose.pose.position.y = x, y
                pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
                msg.poses.append(pose)
            return msg

        def publish_static(self):
            stamp = rospy.Time.now()
            self.static.sendTransform(self.sensors.statics(stamp))
            grid = OccupancyGrid()
            grid.header.stamp, grid.header.frame_id = stamp, self.frame
            grid.info.resolution = self.world.resolution
            grid.info.width, grid.info.height = self.world.nx, self.world.ny
            grid.info.origin.position.x, grid.info.origin.position.y = -self.world.width/2, -self.world.height/2
            grid.info.origin.orientation.w = 1.
            grid.data = self.world.occupied
            self.map_pub.publish(grid)
            array = MarkerArray()
            for i, (x, y, yaw, length, width) in enumerate(self.world.rectangles):
                height=self.world.wall_surfaces[4*i][4]
                marker = self.marker(i, Marker.CUBE, stamp, 'obstacles')
                marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = x, y, height/2
                marker.pose.orientation.z, marker.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
                marker.scale.x, marker.scale.y, marker.scale.z = length, width, height
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = .4, .45, .5, .9
                array.markers.append(marker)
            for x,y,radius,height in self.world.static_surfaces:
                marker = self.marker(len(array.markers), Marker.CYLINDER, stamp, 'obstacles')
                marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = x, y, height/2
                marker.scale.x, marker.scale.y, marker.scale.z = 2*radius, 2*radius, height
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = .8, .35, .2, .9
                array.markers.append(marker)
            self.obstacles_pub.publish(array)

        def marker(self, number, kind, stamp, namespace='vehicle'):
            msg = Marker()
            msg.header.frame_id, msg.header.stamp = self.frame, stamp
            msg.ns, msg.id, msg.type, msg.action = namespace, number, kind, Marker.ADD
            msg.pose.orientation.w, msg.color.a = 1., 1.
            return msg

        def publish_state(self, stamp, v, w, gap):
            if not self.sensors.ready(stamp):
                return
            x, y, yaw = self.sensors.pose
            odom = Odometry()
            odom.header.stamp, odom.header.frame_id, odom.child_frame_id = self.sensors.last, self.odom_frame, self.base
            odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
            odom.pose.pose.orientation.z,odom.pose.pose.orientation.w=math.sin(yaw/2),math.cos(yaw/2)
            odom.twist.twist.linear.x = v
            if self.omni:
                odom.twist.twist.linear.y = w
            else:
                odom.twist.twist.angular.z = w
            self.odom_pub.publish(odom)
            array = MarkerArray()
            body = self.marker(0, Marker.CUBE, stamp)
            body.pose = odom.pose.pose
            dx, dy = rotate(self.world.robot.get('wheelbase', 0)/2, 0, yaw)
            body.pose.position.x += dx
            body.pose.position.y += dy
            body.pose.position.z = mid.SHAPE['height']/2
            body.scale.x, body.scale.y, body.scale.z = self.world.robot['length'], self.world.robot['width'], mid.SHAPE['height']
            body.color.r, body.color.g, body.color.b = (1., .1, .1) if self.collided else (.1, .55, .95)
            array.markers.append(body)
            arrow = self.marker(1, Marker.ARROW, stamp)
            arrow.pose.position.x, arrow.pose.position.y, arrow.pose.position.z = x, y, .25
            arrow.pose.orientation = odom.pose.pose.orientation
            arrow.scale.x, arrow.scale.y, arrow.scale.z = .4, .06, .06
            arrow.color.r, arrow.color.g = 1., .8
            array.markers.append(arrow)
            status = self.marker(2, Marker.TEXT_VIEW_FACING, stamp)
            status.pose.position.x, status.pose.position.y, status.pose.position.z = x, y, .75
            status.scale.z = .15
            status.color.r, status.color.g, status.color.b = 1., 1., 1.
            label = ('COLLISION: RESET POSE' if self.collided else 'ARRIVED' if self.arrived else
                     'WAITING FOR CLEARANCE' if self.active and
                     self.diagnostic.get('local_avoidance_blocked')=='true' else
                     'DETOUR' if self.active and self.diagnostic.get('local_avoidance_active')=='true' else
                     'TRACKING' if self.active else 'SET 2D NAV GOAL')
            status.text = ('{}\nvx={:.2f} vy={:.2f} clearance={:.2f}m' if self.omni else
                           '{}\nv={:.2f} w={:.2f} clearance={:.2f}m').format(label, v, w, gap)
            if self.world.dynamic.discs:
                status.pose.position.y += .66
                status.text += '\ntracks={} replans={}'.format(
                    self.diagnostic.get('dynamic_tracks',0), self.diagnostic.get('local_avoidance_replans',0))
            array.markers.append(status)
            goal = self.marker(3, Marker.SPHERE, stamp)
            if self.goal:
                goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = *self.goal, .12
                goal.scale.x, goal.scale.y, goal.scale.z = .18, .18, .18
                goal.color.r, goal.color.g, goal.color.b = 1., .4, .1
            else:
                goal.action = Marker.DELETE
            array.markers.append(goal)
            self.markers_pub.publish(array)

        def close(self):
            with self.lock:
                if self.log.closed:
                    return
                self.log.flush()
                self.log.close()
                self.dynamic_log.close()
                summary = dict(collision_count=self.collisions, min_true_clearance=self.min_clearance,
                               goals=self.goal_history, final_pose=self.state, arrived=self.arrived,
                               max_normal_acceleration=self.max_acceleration[0],
                               **({'max_normal_direction_rate': self.max_acceleration[1]} if self.omni else
                       {'max_normal_angular_acceleration': self.max_acceleration[1]}),
                               kinematics=self.plant.model,
                               dynamic_seed=self.world.dynamic.seed,
                               dynamic_obstacle_count=len(self.world.dynamic.discs),
                               pointcloud_input=self.cloud_mode,
                               note='Ideal kinematic plant. Collision is latched and requires a pose reset.')
                (self.output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
                if getattr(self.world.dynamic, 'events', None):
                    (self.output/'trigger_events.json').write_text(
                        json.dumps(self.world.dynamic.events, indent=2, ensure_ascii=False)+'\n')

        def run(self):
            hz, scan_hz = float(self.world.config.get('update_rate', 50)), float(self.world.config['sensor']['rate'])
            rate, previous = rospy.Rate(hz), time.monotonic()
            next_scan = previous
            auto_goal = rospy.get_param('~auto_goal', False)
            while not stopping and not rospy.is_shutdown():
                now = time.monotonic()
                dt, previous = min(now-previous, .1), now
                with self.lock:
                    pending, pose = self.pending_goal, self.pending_pose
                    self.pending_goal, self.pending_pose = None, None
                    if pose is not None and self.sensors.fastlio:
                        rospy.logwarn('Restart the isolated FAST-LIO simulation to reset its map and initial pose')
                        pose = None
                    if pose is not None:
                        if self.world.clearance(pose) > 0:
                            if self.goal_history and self.goal_history[-1].get('status') == 'tracking':
                                self.goal_history[-1]['status'] = 'pose_reset'
                            self.state, self.goal = pose, None
                            self.sensors.reset(pose)
                            self.applied = (0., 0.)
                            self.plant.reset()
                            self.active, self.acknowledged, self.arrived, self.collided = False, False, False, False
                            self.command, self.receipt = (0., 0.), 0.
                            self.history.poses = []
                            self.path_pub.publish(self.path_message([], rospy.Time.now()))
                            pending = None
                        else:
                            rospy.logwarn('Rejected initial pose: footprint overlaps an obstacle')
                    ready=self.sensors.ready(rospy.Time.now())
                    if pending is not None and not ready:
                        self.pending_goal,pending=pending,None
                    if auto_goal and now-self.started > 2 and ready:
                        pending = self.world.config['default_goal']
                        auto_goal = False
                    if pending is not None:
                        if self.goal_history and self.goal_history[-1].get('status') == 'tracking':
                            self.goal_history[-1]['status'] = 'replaced'
                        self.active, self.acknowledged, self.arrived = False, False, False
                        self.command, self.receipt = (0., 0.), 0.
                        try:
                            if self.collided:
                                raise ValueError('Reset pose after collision before selecting another goal')
                            route = self.world.route(self.sensors.pose, pending)
                            self.goal, self.active = tuple(pending), True
                            if self.dynamic_started is None:self.dynamic_started=now
                            self.goal_history.append(dict(goal=self.goal, wall_seconds=now-self.started, status='tracking'))
                            (self.output/'goal_{:03d}_path.json'.format(len(self.goal_history))).write_text(
                                json.dumps(route)+'\n')
                            self.path_pub.publish(self.path_message(route, rospy.Time.now()))
                            rospy.loginfo('Global path: %d poses to (%.2f, %.2f)', len(route), *pending)
                        except ValueError as ex:
                            rospy.logwarn('Goal rejected: %s', ex)
                            self.goal = None
                            self.path_pub.publish(self.path_message([], rospy.Time.now()))
                    previous_applied = self.plant.control
                    raw_v, raw_w = self.command
                    v, w = raw_v, raw_w
                    if (not ready or not self.active or not self.acknowledged or self.arrived or self.collided or
                            now-self.receipt > self.world.config.get('command_timeout', .5)):
                        v, w = 0., 0.
                    if not math.isfinite(v) or not math.isfinite(w):
                        v, w = 0., 0.
                    self.applied = self.plant.apply((v, w), self.state[2], max(dt, 1e-6),
                                                    self.collided or self.emergency or self.proximity_stop)
                    v, w = self.applied
                    for substep in range(5):
                        elapsed=0. if self.dynamic_started is None else max(0.,now-self.dynamic_started)
                        self.world.set_dynamic_time(
                            max(self.world.dynamic.time,elapsed-dt+(substep+1)*dt/5),
                            vehicle=dict(x=self.state[0], y=self.state[1],
                                         yaw=self.state[2], v=float(v),
                                         t=elapsed))
                        candidate = self.plant.integrate(self.state, (v, w), dt/5)
                        gap = self.world.clearance(candidate)
                        self.min_clearance = min(self.min_clearance, gap)
                        if gap <= 0:
                            if not self.collided:
                                self.collisions += 1
                                if self.goal_history:
                                    self.goal_history[-1]['status'] = 'collision'
                                rospy.logerr('TRUE FOOTPRINT COLLISION: simulation halted; use 2D Pose Estimate to reset')
                            self.collided, v, w = True, 0., 0.
                            break
                        self.state = candidate
                    stamp = rospy.Time.now()
                    self.applied = (v, w)
                    applied = TwistStamped()
                    applied.header.stamp, applied.header.frame_id = stamp, self.base
                    applied.twist.linear.x = v
                    if self.omni:
                        applied.twist.linear.y = w
                    else:
                        applied.twist.angular.z = w
                    self.applied_pub.publish(applied)
                    self.capability_pub.publish(Bool(data=True))
                    self.publish_state(stamp, v, w, self.world.clearance(self.state))
                    if self.plant.model=='dual_ackermann':
                        known=(self.sensors.ready(stamp) and
                               self.world.static_rotation_clearance(self.sensors.pose))
                        self.coverage_pub.publish(Bool(data=known))
                    if now >= next_scan:
                        # Keep the configured sensor cadence across timer jitter.
                        # A missed period skips a frame, never a burst of stale scans.
                        next_scan += (1+int((now-next_scan)*scan_hz))/scan_hz
                        self.sensors.sample(stamp,v,w)
                        if self.world.dynamic.discs:
                            self.publish_live_obstacles()
                            self.dynamic_writer.writerows(self.world.dynamic.rows())
                            self.dynamic_log.flush()
                        pose_msg = self.path_message([self.state[:2]], stamp).poses[0]
                        pose_msg.pose.orientation.z, pose_msg.pose.orientation.w = math.sin(self.state[2]/2), math.cos(self.state[2]/2)
                        self.history.header = pose_msg.header
                        self.history.poses = (self.history.poses+[pose_msg])[-6000:]
                        self.trace_pub.publish(self.history)
                    rates = [abs(x)/max(dt,1e-6) for x in control_difference(
                        self.plant.control,previous_applied,self.world.robot)]
                    stop_override = self.collided or self.emergency or self.proximity_stop or pose is not None
                    if not stop_override:
                        self.max_acceleration = [max(a,b) for a,b in zip(self.max_acceleration, rates)]
                    if not self.log.closed:
                        self.writer.writerow([now-self.started, *self.state, raw_v, raw_w, v, w,
                            self.world.clearance(self.state), self.arrived, self.collided,
                            dt, *rates, stop_override,
                            self.diagnostic.get('solved',''),self.diagnostic.get('solver_status',''),
                            self.diagnostic.get('planner_ms',''),self.diagnostic.get('control_speed',''),
                            self.diagnostic.get('control_direction',''),self.active,self.acknowledged,
                            *(self.goal if self.goal else ('','')),
                            math.dist(self.state[:2],self.goal) if self.goal else '']+
                            ([self.diagnostic.get('motion_phase',''),int(self.plant.dual.aligning),*self.plant.dual.steering]
                             if self.plant.model=='dual_ackermann' else [])+[stamp.to_nsec()])
                        self.log.flush()
                rate.sleep()

    # Avoid running rospy teardown inside its own publish/transport locks.
    # On signals, wait at most one normal loop until the shutdown path below.
    stopping = False
    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True
    rospy.init_node('world', disable_signals=True)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    simulation = Simulation()
    # rospy shutdown hooks may interrupt a CSV write in the same thread.
    # Finish the loop before flushing files, even on SIGINT during a scan.
    try:
        simulation.run()
    except rospy.ROSInterruptException:
        if not rospy.is_shutdown():
            raise
    finally:
        simulation.close()
        rospy.signal_shutdown('virtual chassis stopped')


if __name__ == '__main__':
    run_ros()
