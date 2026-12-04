"""ROS coordinator: online map, bounded goals, and explicit manipulation handoff."""
from copy import deepcopy
from pathlib import Path
import json
import math
import os
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs  # Registers PointStamped with Buffer.transform.

from .actions import NavigationAction
from .cruise import handover_due, CRUISE_GOAL_TOLERANCE
from .grid import Grid, Goal, Corridor, choose_goal, mask_corridor, choose_forward_candidate, choose_costmap_goal
from .footprint_clearance import clear_footprint_unknown
from .path_validity import valid_remaining_path
from .route_probe import RouteProbe,probe_candidates,route_quality
from .mission import Mission, ObservationClock
from .visual_targets import TargetTracker, parse_observation, approach_goal
from .sdk_alignment import alignment_goal,transform_matrix
from .ros_common import LATCHED, configure, seconds, yaw, json_message, run


class CorridorNode(Node):
    world_frame='map'
    footprint_pub=None
    last_footprint_at=float('-inf')
    mission_mode='single'
    precision_goal=None
    approach_memory_goal=None
    approach_memory_reached=False
    precision_at=float('-inf')
    precision_error=None
    cargo_status=None
    red_seen_at=None
    def __init__(self):
        super().__init__('corridor_mission')
        self.cfg, self.motion = configure(self)
        self.run_token = self.declare_parameter('run_token', 'unmanaged').value
        self.allow_test_arrivals = self.declare_parameter('allow_test_arrivals', False).value
        self.mission = Mission(self.cfg)
        self.tracker = TargetTracker(self.cfg)
        self.mission_mode=self.declare_parameter('mission_mode','single').value
        if self.mission_mode=='three_color':
            from .transport_batch import BatchMission,BatchTargetTracker
            self.mission=BatchMission(self.cfg,resume=json.loads(os.environ.get('LANDERPI_MISSION_RESUME','null')))
            self.tracker=BatchTargetTracker(self.cfg,self.mission)
        elif self.mission_mode!='single':raise ValueError('invalid_mission_mode')
        self.observation_clock = ObservationClock(self.cfg.vision_timeout)
        self.odometry_clock = ObservationClock(self.cfg.sensor_timeout)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.world_frame='odom' if self.cfg.straight_visual else 'map'
        if self.cfg.straight_visual:
            from geometry_msgs.msg import Twist,PolygonStamped,Point32
            from .straight_navigation import StraightNavigation
            self.twist_type=Twist;self.polygon_type=PolygonStamped;self.point32_type=Point32
            self.raw_velocity_pub=self.create_publisher(Twist,'/corridor/nav_cmd_vel',1)
            self.footprint_pub=self.create_publisher(PolygonStamped,'/corridor/footprint',1)
            self.nav=StraightNavigation(self.cfg,self.pose,self.stopped_sample,self.publish_velocity)
            self.client=self.nav
        else:
            self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
            self.nav = NavigationAction(self.client, self.cfg.goal_timeout, self.cfg.cancel_timeout)
        self.route_probe=None
        if self.cfg.route_probe_enabled:
            from nav2_msgs.action import ComputePathToPose
            self.probe_action_type=ComputePathToPose
            self.probe_client=ActionClient(self,ComputePathToPose,'/corridor_probe/compute_path_to_pose')
            self.route_probe=RouteProbe(self.probe_client,self.probe_request,self.assess_probe,
                lambda row:self.get_logger().info('ROUTE_PROBE '+json.dumps(row)))
        self.grid = self.map_msg = self.lane = self.odom = None
        self.costmap = None
        self.costmap_at = float('-inf')
        self.map_at = self.odom_at = self.scan_at = self.guard_at = float('-inf')
        self.odom_sample_at = float('-inf')
        self.guard_ready = False
        self.last_goal = None
        self.last_goal_kind = None
        self.last_target_xy = None
        self.precision_goal=None;self.precision_at=float('-inf');self.precision_error=None
        self.goal_origin = None
        self.goal_sent_at = 0.0
        self.visited = []
        self.failed_goals = []
        self.failures = 0
        self.no_goal_since = None
        self.map_ready_at = 0.0
        self.next_plan_at = 0.0
        self.last_status = self.last_request = 0.0
        self.healthy_reason = 'waiting_for_inputs'
        self.map_pub = self.create_publisher(OccupancyGrid, '/corridor/navigation_map', LATCHED)
        self.status_pub = self.create_publisher(String, '/corridor/status', LATCHED)
        self.request_pub = self.create_publisher(String, '/corridor/work_request', LATCHED)
        self.permit_pub = self.create_publisher(String, '/corridor/motion_permit', 1)
        self.goal_pub = self.create_publisher(PoseStamped, '/corridor/selected_goal', LATCHED)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        if self.cfg.use_costmap_route:
            self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_costmap, LATCHED)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_raw', self.on_scan, qos_profile_sensor_data)
        for operation in ('pickup', 'dropoff'):
            self.create_subscription(PointStamped, '/corridor/' + operation + '_target',
                                     lambda msg, op=operation: self.on_target(op, msg), 1)
        self.create_subscription(String, '/corridor/work_result', self.on_result, 10)
        self.create_subscription(String, '/corridor/target_observation', self.on_observation, 10)
        if self.allow_test_arrivals:
            self.create_subscription(String,'/corridor/test_arrival',self.on_test_arrival,10)
        self.create_subscription(String, '/corridor/guard_status', self.on_guard, 1)
        self.create_subscription(String,'/transport/cargo_status',self.on_cargo,10)
        self.create_service(Trigger, '/corridor/start', self.start)
        self.create_service(Trigger, '/corridor/abort', self.abort)
        if self.cfg.retain_valid_path:
            from nav2_msgs.srv import IsPathValid
            self.create_service(IsPathValid, '/corridor/is_path_valid', self.path_valid)
        self.create_timer(0.05, self.tick)

    def path_valid(self, request, response):
        response.is_valid=False
        if (self.costmap is None or time.monotonic()-self.costmap_at>self.cfg.map_timeout
                or request.path.header.frame_id!='map'):
            return response
        try:
            if any(p.header.frame_id not in ('','map') for p in request.path.poses):
                return response
            path=[(p.pose.position.x,p.pose.position.y,yaw(p.pose.orientation))
                  for p in request.path.poses]
            response.is_valid=valid_remaining_path(self.costmap,path,self.pose(),
                                                    self.cfg.planning_footprint)
        except Exception as exc:
            self.get_logger().debug('Retained path check unavailable: '+str(exc))
        return response

    def probe_request(self,goal,planner,start):
        req=self.probe_action_type.Goal();req.use_start=True;req.planner_id=planner
        for message,values in ((req.start,start),(req.goal,(goal.x,goal.y,goal.yaw))):
            message.header.frame_id='map';message.header.stamp=self.get_clock().now().to_msg()
            message.pose.position.x=float(values[0]);message.pose.position.y=float(values[1])
            message.pose.orientation.z=math.sin(values[2]/2);message.pose.orientation.w=math.cos(values[2]/2)
        return req

    def assess_probe(self,message,goal):
        def reject(reason):
            if hasattr(self,'get_logger'):
                self.get_logger().info('ROUTE_PROBE_CHECK '+json.dumps(dict(
                    reason=reason,frame=message.header.frame_id,points=len(message.poses),
                    goal=[goal.x,goal.y,goal.yaw])))
            return None
        if (message.header.frame_id!='map' or self.costmap is None or
                time.monotonic()-self.costmap_at>self.cfg.map_timeout):return reject('frame_or_stale_map')
        if any(p.header.frame_id not in ('','map') for p in message.poses):return reject('pose_frame')
        path=[(p.pose.position.x,p.pose.position.y,yaw(p.pose.orientation)) for p in message.poses]
        quality=route_quality(path)
        if not quality:return reject('invalid_native_path')
        if math.hypot(path[-1][0]-goal.x,path[-1][1]-goal.y)>.12:return reject('endpoint_tolerance')
        # Native planner performs its own collision checks. Keep existing BT,
        # DWB and collision monitor authoritative; no duplicate body veto here.
        return path

    def fresh_stamp(self, stamp, limit):
        value = seconds(stamp)
        age = self.get_clock().now().nanoseconds * 1e-9 - value
        return value > 0 and -0.05 <= age <= limit

    def on_map(self, msg):
        if msg.header.frame_id != 'map':
            return
        try:
            p = msg.info.origin
            x,y,angle=p.position.x,p.position.y,yaw(p.orientation)
            if self.cfg.straight_visual:
                tf=self.buffer.lookup_transform('odom','map',Time()).transform
                c,s=math.cos(yaw(tf.rotation)),math.sin(yaw(tf.rotation))
                x,y=tf.translation.x+c*x-s*y,tf.translation.y+s*x+c*y
                angle+=yaw(tf.rotation)
            self.grid = Grid(msg.info.width, msg.info.height, msg.info.resolution,
                             x,y,angle,tuple(msg.data))
        except Exception as exc:
            self.get_logger().warning(str(exc))
            return
        self.map_msg, self.map_at = msg, time.monotonic()
        self.publish_map()

    def publish_map(self, pose=None):
        if self.cfg.straight_visual or self.map_msg is None:
            return
        msg = deepcopy(self.map_msg)
        grid=self.grid
        if self.lane and self.cfg.footprint_unknown_clearing:
            try:
                # pose() rejects stale or invalid TF. Never clear using a
                # cached pose when current localization is unavailable.
                current=pose if pose is not None else self.pose()
                grid=clear_footprint_unknown(grid,current,self.cfg.planning_footprint)
            except Exception as exc:
                self.get_logger().debug('Footprint clearing skipped: '+str(exc))
        # Before start all cells are blocked; the origin/heading are not yet latched.
        msg.data = list(mask_corridor(grid, self.lane,
            unknown_lethal=not self.cfg.live_costmap_navigation).data) if self.lane else [100] * len(msg.data)
        self.map_pub.publish(msg)
        self.last_footprint_map_at=time.monotonic()

    def on_costmap(self,msg):
        if msg.header.frame_id!='map' or not self.fresh_stamp(msg.header.stamp,self.cfg.map_timeout):return
        try:
            p=msg.info.origin
            grid=Grid(msg.info.width,msg.info.height,msg.info.resolution,
                p.position.x,p.position.y,yaw(p.orientation),tuple(msg.data))
        except ValueError:return
        self.costmap,self.costmap_at=grid,time.monotonic()

    def on_odom(self, msg):
        if (msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint' or
                not self.fresh_stamp(msg.header.stamp, self.cfg.sensor_timeout)):
            return
        v = msg.twist.twist
        if all(math.isfinite(x) for x in (v.linear.x, v.linear.y, v.angular.z)):
            now = time.monotonic()
            sample = self.odometry_clock.accept('odom', seconds(msg.header.stamp),
                self.get_clock().now().nanoseconds * 1e-9, now)
            if sample is not None:
                self.odom, self.odom_at, self.odom_sample_at = msg, now, sample

    def on_scan(self, msg):
        if (self.fresh_stamp(msg.header.stamp, self.cfg.sensor_timeout) and
                sum(math.isfinite(x) and msg.range_min <= x <= msg.range_max
                    for x in msg.ranges) >= 8):
            self.scan_at = time.monotonic()

    def on_guard(self, msg):
        try:
            value = json.loads(msg.data)
            self.guard_ready = value['ready'] is True and not value.get('fault')
            self.guard_at = time.monotonic()
            if value.get('fault') and self.mission.state != 'IDLE':
                self.mission.fault('velocity_guard: ' + str(value['fault']), self.guard_at)
        except (ValueError, KeyError, TypeError):
            self.guard_ready = False

    def pose(self):
        if self.cfg.straight_visual:
            p=self.odom.pose.pose
            return p.position.x,p.position.y,yaw(p.orientation)
        transform = self.buffer.lookup_transform('map', 'base_footprint', Time())
        if not self.fresh_stamp(transform.header.stamp, self.cfg.tf_timeout):
            raise ValueError('stale map→base_footprint TF')
        t, q = transform.transform.translation, transform.transform.rotation
        result = t.x, t.y, yaw(q)
        if not all(math.isfinite(v) for v in result):
            raise ValueError('invalid TF')
        return result

    def health(self, now):
        if not self.cfg.straight_visual and self.cfg.use_costmap_route and (self.costmap is None or
                not 0<=now-self.costmap_at<=self.cfg.map_timeout):
            return None,'missing_or_stale_navigation_costmap'
        for name, last, timeout in (
                ('odom', self.odom_at, self.cfg.sensor_timeout),
                ('scan', self.scan_at, self.cfg.sensor_timeout),
                ('guard', self.guard_at, self.cfg.sensor_timeout)):
            if not 0 <= now - last <= timeout:
                return None, 'missing_or_stale_' + name
        if not self.cfg.straight_visual and not 0<=now-self.map_at<=self.cfg.map_timeout:
            return None,'missing_or_stale_map'
        if not self.guard_ready:
            return None, 'velocity_guard_not_ready'
        try:
            pose = self.pose()
        except Exception as exc:
            return None, str(exc)
        if self.lane and not self.lane.contains(*pose[:2]):
            return None, 'outside_configured_corridor'
        return pose, ''

    def start(self, request, response):
        now = time.monotonic()
        pose, reason = self.health(now)
        if pose is None or (not self.cfg.straight_visual and not self.client.server_is_ready()):
            response.success, response.message = False, reason or 'Nav2 action server unavailable'
            return response
        response.success = self.mission.start(now)
        if response.success:
            self.lane = Corridor(pose[0], pose[1], pose[2] + math.radians(self.cfg.heading_offset_degrees),
                                 self.cfg.length, self.cfg.half_width, self.cfg.back_margin,
                                 enforce_width=self.cfg.enforce_corridor_width)
            self.map_ready_at = now if self.cfg.straight_visual else now + 2.0
            if not self.cfg.straight_visual:self.publish_map()
        response.message = self.mission.state
        return response

    def abort(self, request, response):
        self.mission.abort(time.monotonic())
        self.publish_permit(False)
        self.nav.cancel(time.monotonic())
        if self.cfg.route_probe_enabled:self.route_probe.cancel()
        response.success, response.message = True, 'ABORTED'
        return response

    def on_target(self, operation, msg):
        # A bare point cannot prove target kind, color, identity or session.
        if self.cfg.navigation_only or self.cfg.visual_targets_required:
            return
        if not self.fresh_stamp(msg.header.stamp, self.cfg.vision_timeout):
            return
        try:
            target = self.buffer.transform(msg, 'base_footprint')
            now = time.monotonic()
            stamp = self.observation_clock.accept(operation, seconds(msg.header.stamp),
                self.get_clock().now().nanoseconds * 1e-9, now)
            if stamp is None:
                return
            if self.mission.observe(operation, target.point.x, target.point.y, stamp, now):
                self.publish_permit(False)
                self.nav.cancel(now)
        except Exception as exc:
            self.get_logger().debug('Target transform rejected: ' + str(exc))

    def on_observation(self, msg):
        if self.cfg.navigation_only or not self.cfg.visual_targets_required or not self.mission.motion_requested:
            return
        try:
            now=time.monotonic()
            value=json.loads(msg.data)
            obs=parse_observation(value,self.mission.session_id,
                self.mission.operation,self.get_clock().now().nanoseconds*1e-9,self.cfg)
            point=PointStamped()
            point.header.frame_id=obs.frame_id
            point.header.stamp.sec,point.header.stamp.nanosec=obs.sec,obs.nanosec
            point.point.x,point.point.y,point.point.z=map(float,obs.position)
            # Use the observation-time TF, then recompute current relative distance.
            world=point if obs.frame_id==self.world_frame else self.buffer.transform(point,self.world_frame)
            pose=self.pose()
            sample=self.observation_clock.accept(obs.operation,obs.stamp,
                self.get_clock().now().nanoseconds*1e-9,now)
            if sample is None or sample<self.mission.entered_at:
                return
            self.tracker.set_operation(self.mission.operation)
            xy=(world.point.x,world.point.y)
            if self.lane is None or not self.lane.contains(*xy):
                return
            if not self.tracker.receive(obs,xy,sample,now):
                return
            if (self.mission_mode=='three_color' and obs.operation=='dropoff' and
                    self.tracker.confirmed and self.mission.dropoff_origin is None):
                self.mission.dropoff_origin=pose[:2]
            # A valid RGB-D sighting stops search immediately. SDK alignment
            # may arrive later, after the chassis has stopped for confirmation.
            alignment_ok=True
            if self.cfg.require_sdk_alignment:
                tf=self.buffer.lookup_transform(self.world_frame,obs.frame_id,Time.from_msg(point.header.stamp))
                precise,error=alignment_goal(value,transform_matrix(tf),pose,
                    self.get_clock().now().nanoseconds*1e-9)
                tolerance=(value['sdk_alignment'].get('placement_tolerance_m',.02)
                           if obs.operation=='dropoff' else .02)
                alignment_ok=error<=tolerance
                self.precision_goal,self.precision_error,self.precision_at=precise,error,now
            x,y=self.tracker.relative(pose)
            if self.mission.observe(obs.operation,x,y,sample,now,
                    target_key=(obs.color,obs.target_id),target_confirmed=self.tracker.ready,alignment_ok=alignment_ok):
                self.mission.reason='visual_target_in_range'
                self.publish_permit(False)
                self.nav.cancel(now)
        except (ValueError,TypeError,KeyError,AttributeError) as exc:
            self.get_logger().debug('Visual observation rejected: '+str(exc))
        except Exception as exc:
            self.get_logger().debug('Visual TF unavailable: '+str(exc))

    def on_result(self, msg):
        try:
            completed_operation=self.mission.operation
            result=json.loads(msg.data)
            if self.mission.result(result, time.monotonic()):
                self.no_goal_since, self.failures = None, 0
                if self.mission_mode=='three_color':
                    from .transport_batch import BatchTargetTracker
                    if result.get('success') and self.mission.operation=='pickup' and self.mission.stored:
                        self.mission.pickup_origin=self.pose()[:2]
                        self.mission.pickup_side=1
                    if result.get('success') and completed_operation=='dropoff':
                        self.mission.dropoff_origin=self.pose()[:2]
                        self.mission.dropoff_side=1
                        self.mission.choose_marker(self.pose())
                    self.tracker=BatchTargetTracker(self.cfg,self.mission)
                    self.last_target_xy=None
                    self.precision_goal=None;self.precision_at=float('-inf');self.precision_error=None
                    self.approach_memory_goal=None;self.approach_memory_reached=False
        except (ValueError, TypeError):
            pass

    def on_test_arrival(self,msg):
        if self.cfg.navigation_only or not self.allow_test_arrivals:
            return
        try:
            value=json.loads(msg.data)
            if (value.get('source')!='distance_placeholder' or
                    value.get('run_token')!=self.run_token or
                    value.get('session_id')!=self.mission.session_id):
                return
            now=time.monotonic()
            if self.mission.stop_for_work(value.get('operation'),now):
                self.mission.reason='distance_placeholder'
                self.publish_permit(False)
                self.nav.cancel(now)
        except (ValueError,TypeError,AttributeError):
            pass

    def publish_permit(self, enabled):
        self.permit_pub.publish(json_message({'session_id': self.mission.session_id,
                                              'enabled': bool(enabled)}))

    def on_cargo(self,msg):
        try:self.cargo_status=json.loads(msg.data)
        except (ValueError,TypeError):pass

    def stopped_sample(self):
        now=time.monotonic()
        if self.odom is None or not 0<=now-self.odom_at<=self.cfg.sensor_timeout:return False,self.odom_sample_at
        v=self.odom.twist.twist
        return (math.hypot(v.linear.x,v.linear.y)<=self.cfg.stationary_linear and
                abs(v.angular.z)<=self.cfg.stationary_angular),self.odom_sample_at

    def publish_velocity(self,x,y,w):
        message=self.twist_type();message.linear.x=x;message.linear.y=y;message.angular.z=w
        self.raw_velocity_pub.publish(message)

    def publish_footprint(self):
        message=self.polygon_type();message.header.frame_id='base_footprint'
        message.header.stamp=self.get_clock().now().to_msg()
        length,width=self.cfg.planning_footprint
        message.polygon.points=[self.point32_type(x=x,y=y,z=0.) for x,y in
                                [(-length/2,-width/2),(length/2,-width/2),(length/2,width/2),(-length/2,width/2)]]
        self.footprint_pub.publish(message)

    def straight_goal(self,pose,goal,approaching,pickup_search=False,dropoff_search=False):
        from .straight_route import obstructed,translation_path,corner_path
        if goal is self.last_goal and goal.path and self.nav.active and not approaching:
            # Recheck only the connector and unconsumed detour, not its chord
            # or corners already passed. Keep the controller's waypoint progress.
            remaining=(pose[:2],)+self.nav.remaining_route
            if self.grid is None or all(not obstructed(self.grid,(*a,pose[2]),
                    Goal(*b,self.lane.yaw,()),self.cfg.planning_footprint)
                    for a,b in zip(remaining,remaining[1:])):
                return goal
        goal=Goal(goal.x,goal.y,self.lane.yaw,())
        if self.grid is None or not obstructed(self.grid,pose,goal,self.cfg.planning_footprint):return goal
        if pickup_search or dropoff_search:
            # A blocked far endpoint must not discard a free return segment.
            # Keep the same row and heading, using the existing obstacle test.
            intermediate=Goal((pose[0]+goal.x)/2,(pose[1]+goal.y)/2,self.lane.yaw,())
            if not obstructed(self.grid,pose,intermediate,self.cfg.planning_footprint):return intermediate
            # Keep work-area search on its row; a blocked side reverses the sweep
            # instead of invoking the corridor's forward detour fallback.
            if dropoff_search:
                self.mission.dropoff_side=-self.mission.dropoff_side
                goal=self.mission.dropoff_search_goal(pose,self.lane,turn_at_edge=False)
            else:
                self.mission.pickup_side=-self.mission.pickup_side
                goal=self.mission.pickup_search_goal(pose,self.lane,turn_at_edge=False)
            return None if obstructed(self.grid,pose,goal,self.cfg.planning_footprint) else goal
        grid=clear_footprint_unknown(self.grid,pose,self.cfg.planning_footprint)
        path=translation_path(grid,pose,goal,self.cfg.planning_footprint)
        if path:return Goal(goal.x,goal.y,self.lane.yaw,path)
        # A partly observed box may need one short, observed side step before
        # its far side enters the map. Retain the visual destination and slow
        # approach mode while following this intermediate waypoint.
        radius=math.hypot(*self.cfg.planning_footprint)/2
        route_lane=self.lane;step=self.cfg.goal_step
        if approaching:
            distance=math.hypot(goal.x-pose[0],goal.y-pose[1])
            step=min(step,distance)
            if step<=self.cfg.min_advance:return None
            route_lane=Corridor(pose[0],pose[1],math.atan2(goal.y-pose[1],goal.x-pose[0]),
                distance,self.lane.half_width,self.lane.back_margin,enforce_width=False)
        candidate=choose_costmap_goal(grid,route_lane,pose[:2],step,
            self.cfg.min_advance,radius,footprint=self.cfg.planning_footprint,heading=pose[2])
        return Goal(candidate.x,candidate.y,self.lane.yaw,corner_path(grid,candidate.path)) if candidate else None

    def tick(self):
        now = time.monotonic()
        if self.footprint_pub is not None and now-self.last_footprint_at>=.2:
            self.publish_footprint();self.last_footprint_at=now
        previous_issue=self.healthy_reason
        pose, self.healthy_reason = self.health(now)
        if self.healthy_reason!=previous_issue:
            self.get_logger().info('NAV_INPUT_HOLD '+self.healthy_reason if self.healthy_reason else 'NAV_INPUT_RECOVERED')
        if (not self.cfg.straight_visual and self.cfg.footprint_unknown_clearing and pose is not None and self.lane and
                now-getattr(self,'last_footprint_map_at',0.)>=.4):
            self.publish_map(pose)
        self.nav.tick(now)
        if self.nav.error:
            self.mission.fault(self.nav.error, now)
        stationary = False
        if self.odom is not None and now - self.odom_at <= self.cfg.sensor_timeout:
            v = self.odom.twist.twist
            stationary = (math.hypot(v.linear.x, v.linear.y) <= self.cfg.stationary_linear and
                          abs(v.angular.z) <= self.cfg.stationary_angular)
        self.mission.tick(now, pose is not None, stationary, self.nav.idle,
                          sample_time=self.odom_sample_at,input_issue=self.healthy_reason)
        if not self.cfg.navigation_only and self.cfg.visual_targets_required and self.mission.request:
            self.mission.request.update(color=self.tracker.selected_color,
                                        target_id=self.tracker.target_id)
        if not self.mission.motion_requested:
            self.publish_permit(False)
            self.nav.cancel(now)
        if self.cfg.route_probe_enabled:
            if not self.mission.motion_requested or pose is None:self.route_probe.cancel()
            self.route_probe.tick(now)
        outcome = self.nav.take_result()
        if outcome and self.last_goal:
            if self.cfg.route_probe_enabled:self.route_probe.cancel()
            self.get_logger().info('NAV_RESULT '+json.dumps({'result':outcome,
                'goal':[self.last_goal.x,self.last_goal.y], 'kind':self.last_goal_kind}))
            # A pickup/dropoff stop cancels the waypoint ahead of the base.
            # It remains valid when navigation resumes. Failed/rejected goals
            # must still be excluded so the planner tries another candidate.
            if outcome != 'CANCELED':
                self.visited.append((self.last_goal.x, self.last_goal.y))
                self.visited = self.visited[-40:]
            if outcome in ('FAILED','REJECTED'):
                self.failed_goals.append((self.last_goal.x,self.last_goal.y))
                self.failed_goals=self.failed_goals[-8:]
            elif outcome=='SUCCEEDED':
                self.failures=0
                self.failed_goals=[]
                self.next_plan_at=now
                if self.last_goal_kind=='approach':self.approach_memory_reached=True
            self.last_goal = None
            if self.mission.motion_requested and outcome in ('FAILED','REJECTED'):
                self.failures += 1
                # Give live maps time to update before trying another candidate.
                self.next_plan_at=max(self.next_plan_at,now+1.)
                if self.cfg.max_navigation_failures and self.failures >= self.cfg.max_navigation_failures:
                    self.mission.fault('repeated_navigation_failure', now)
        cargo_hold=False
        if getattr(self.mission,'red_held',False) and self.mission.motion_requested:
            if self.red_seen_at is None:self.red_seen_at=now
            cargo=self.cargo_status or {};ros_now=self.get_clock().now().nanoseconds*1e-9
            cargo_hold=not (cargo.get('session_id')==self.mission.session_id and cargo.get('active') is True and
                cargo.get('healthy') is True and 0<=ros_now-cargo.get('stamp',0)<=.8)
            if cargo_hold:
                self.publish_permit(False);self.nav.cancel(now)
                reason=cargo.get('reason','waiting_for_cargo_feedback')
                if now-self.red_seen_at>2 or reason in ('red_temperature_limit','red_contact_lost','red_hold_time_limit'):
                    self.mission.fault(reason,now)
        elif not getattr(self.mission,'red_held',False):self.red_seen_at=None
        visual_mode='DISABLED'
        pickup_search=(self.cfg.straight_visual and self.mission_mode=='three_color' and
                       self.mission.operation=='pickup' and bool(self.mission.stored))
        dropoff_search=(self.cfg.straight_visual and self.mission_mode=='three_color' and
                        self.mission.dropoff_searching)
        desired=None
        visual_hold=cargo_hold
        if self.cfg.visual_targets_required and not self.cfg.navigation_only:
            self.tracker.set_operation(self.mission.operation)
            visual_mode=self.tracker.mode(now,search_on_loss=self.mission.motion_requested)
            if self.mission.motion_requested and visual_mode=='SEARCHING':
                self.precision_goal=None;self.precision_at=float('-inf');self.precision_error=None
                self.approach_memory_goal=None;self.approach_memory_reached=False
                self.last_target_xy=None
                if not self.nav.idle and self.last_goal_kind=='approach':
                    self.publish_permit(False)
                    self.nav.cancel(now)
            if self.mission.motion_requested and visual_mode!='SEARCHING':
                if visual_mode in ('APPROACHING','APPROACH_LAST') and pose and self.lane:
                    if visual_mode=='APPROACH_LAST':
                        # Finish the last confirmed approach; never turn a lost
                        # block into a fresh cruise/search goal.
                        desired=None if self.approach_memory_reached else self.approach_memory_goal
                    elif self.cfg.require_sdk_alignment:
                        desired=self.precision_goal if 0<=now-self.precision_at<=self.cfg.vision_timeout else None
                        if desired and not self.lane.contains(desired.x,desired.y):desired=None
                    else:desired=approach_goal(self.tracker.xy,pose,self.lane,self.cfg,self.mission.operation)
                    if visual_mode=='APPROACHING' and desired is not None:
                        self.approach_memory_goal=desired;self.approach_memory_reached=False
                visual_hold=desired is None or cargo_hold
                if visual_hold or (not self.nav.idle and (self.last_goal_kind!='approach' or
                        (self.last_target_xy and math.hypot(self.tracker.xy[0]-self.last_target_xy[0],
                            self.tracker.xy[1]-self.last_target_xy[1])>self.cfg.approach_replan_distance))):
                    self.publish_permit(False)
                    self.nav.cancel(now)
                if visual_mode=='APPROACHING' and desired is None:
                    if self.no_goal_since is None:self.no_goal_since=now
                    if self.cfg.no_goal_timeout and now-self.no_goal_since>self.cfg.no_goal_timeout:
                        self.mission.fault('visual_standoff_unreachable_or_target_passed',now)
                elif visual_mode in ('APPROACH_LAST','CONFIRMING'):
                    self.no_goal_since=None
        rolling = (self.nav.active and self.last_goal is not None if self.cfg.straight_visual else
            handover_due(self.cfg, self.nav, pose, self.last_goal, self.goal_origin,
                         self.goal_sent_at, now, self.last_goal_kind, visual_mode))
        if (self.mission.motion_requested and pose is not None and (self.nav.idle or rolling) and not visual_hold and
                now >= max(self.map_ready_at, self.next_plan_at)):
            self.next_plan_at = now + 0.5
            if desired is not None:
                goal=desired
            elif pickup_search:
                goal=self.mission.pickup_search_goal(pose,self.lane)
            elif dropoff_search:
                goal=self.mission.dropoff_search_goal(pose,self.lane)
            elif self.cfg.straight_visual:
                remaining=self.lane.length-self.lane.project(*pose[:2])[0]-self.cfg.robot_length/2
                step=min(self.cfg.goal_step,remaining)
                goal=(self.last_goal if rolling else
                      Goal(pose[0]+math.cos(self.lane.yaw)*step,pose[1]+math.sin(self.lane.yaw)*step,
                           self.lane.yaw,()) if step>self.cfg.approach_goal_tolerance else None)
            elif self.cfg.use_costmap_route:
                radius=(math.hypot(self.cfg.robot_length,self.cfg.robot_width)/2
                    if self.cfg.robot_width else self.cfg.robot_radius)+self.cfg.clearance_margin
                goal=choose_costmap_goal(self.costmap,self.lane,pose[:2],
                    self.cfg.goal_step,self.cfg.min_advance,radius,self.visited,self.failed_goals,
                    stable=self.cfg.route_stability, previous_goal=self.last_goal if rolling else None,
                    footprint=self.cfg.planning_footprint if self.cfg.rectangular_route else None,
                    heading=pose[2] if self.cfg.rectangular_route else None,
                    min_goal_distance=(CRUISE_GOAL_TOLERANCE+self.costmap.resolution
                        if self.cfg.cruise_waypoints else 0.),
                    pose_planner=self.cfg.pose_based_route)
                if self.cfg.route_probe_enabled:
                    approved=self.route_probe.take_result()
                    probe_planner=None
                    if approved:
                        goal,probe_planner=approved
                        if not self.route_probe.revalidate(goal):goal=None
                    elif rolling and goal is self.last_goal:
                        # Holding the current valid target is progress, not a
                        # failed search. Preserve the existing handoff behavior.
                        pass
                    else:
                        if self.route_probe.failure and self.no_goal_since is None:self.no_goal_since=now
                        if goal is not None and not self.route_probe.busy and goal is not self.last_goal:
                            if (not self.cfg.no_goal_timeout or self.no_goal_since is None or
                                    now-self.no_goal_since<self.cfg.no_goal_timeout):
                                candidates=probe_candidates(self.costmap,self.lane,pose,goal,self.visited)
                                self.route_probe.begin(candidates,pose,now)
                        goal=None
            elif self.cfg.live_costmap_navigation:
                half_width=self.cfg.robot_width/2 if self.cfg.robot_width else self.cfg.robot_radius
                goal=choose_forward_candidate(self.grid,self.lane,pose[:2],
                    self.cfg.goal_step,self.cfg.min_advance,half_width+self.cfg.clearance_margin,self.visited)
            else:
                goal = choose_goal(self.grid, self.lane, pose[:2],
                                   radius=self.cfg.robot_radius + self.cfg.clearance_margin,
                                   step=self.cfg.goal_step, min_advance=self.cfg.min_advance,
                                   visited=self.visited, footprint=self.cfg.planning_footprint)
            if self.cfg.straight_visual and goal is not None:
                goal=self.straight_goal(pose,goal,desired is not None,
                                        pickup_search=pickup_search and desired is None,
                                        dropoff_search=dropoff_search and desired is None)
                if goal is None:self.nav.cancel(now)
            if goal is None:
                if self.cfg.route_probe_enabled and self.route_probe.busy:
                    pass
                elif self.no_goal_since is None:
                    self.no_goal_since = now
                if (self.cfg.no_goal_timeout and self.nav.idle and self.no_goal_since is not None and
                        now - self.no_goal_since >= self.cfg.no_goal_timeout):
                    self.mission.fault('no_reachable_goal', now)
            else:
                self.no_goal_since = None
                # Do not preempt with the same endpoint near a map frontier.
                distinct = (goal is not self.last_goal if self.cfg.straight_visual else
                    not rolling or math.hypot(goal.x-self.last_goal.x, goal.y-self.last_goal.y) >= self.cfg.min_advance)
                if rolling and self.cfg.route_stability and goal is self.last_goal:
                    self.get_logger().info('NAV_ROUTE_HOLD '+json.dumps({
                        'reason':'extend_route_before_preemption', 'xy':[goal.x,goal.y],
                        'pose':list(pose), 'axis_yaw':self.lane.yaw}))
                msg = PoseStamped()
                msg.header.frame_id, msg.header.stamp = self.world_frame, self.get_clock().now().to_msg()
                msg.pose.position.x, msg.pose.position.y = goal.x, goal.y
                msg.pose.orientation.z, msg.pose.orientation.w = math.sin(goal.yaw / 2), math.cos(goal.yaw / 2)
                request = NavigateToPose.Goal()
                request.pose = msg
                cruise_tree=('corridor_cruise_maneuver.xml' if self.cfg.tight_turn_radius else
                             'corridor_cruise_stable.xml' if self.cfg.retain_valid_path
                             else 'corridor_cruise.xml')
                request.behavior_tree=(str(Path(__file__).resolve().parents[1]/cruise_tree)
                    if self.cfg.cruise_waypoints and desired is None else '')
                submit = self.nav.replace if rolling else self.nav.send
                if self.cfg.straight_visual:
                    self.nav.kind=('approach' if desired is not None else
                                   'pickup_search' if pickup_search else
                                   'dropoff_search' if dropoff_search else 'search')
                    self.nav.route=goal.path
                if distinct and submit(request, now):
                    if rolling:
                        self.visited.append(pose[:2])
                        self.visited = self.visited[-40:]
                    self.last_goal = goal
                    self.goal_origin, self.goal_sent_at = pose[:2], now
                    self.last_goal_kind = ('approach' if desired is not None else
                                           'pickup_search' if pickup_search else
                                           'dropoff_search' if dropoff_search else
                                           'search' if self.cfg.straight_visual else
                                           'route' if self.cfg.use_costmap_route else 'search')
                    self.last_target_xy = self.tracker.xy if desired is not None else None
                    self.get_logger().info('NAV_GOAL '+json.dumps({'xy':[goal.x,goal.y],
                        'yaw':goal.yaw,'kind':self.last_goal_kind,'route_points':len(goal.path),
                        'rolling':rolling,'pose':list(pose), 'axis_yaw':self.lane.yaw,
                        'route_stability':self.cfg.route_stability,
                        'rectangular_route':self.cfg.rectangular_route,
                        'pose_based_route':self.cfg.pose_based_route,
                        'route_path':goal.path}))
                    self.goal_pub.publish(msg)
        self.publish_permit(self.mission.motion_requested and self.nav.active and pose is not None and not visual_hold)
        if now - self.last_status >= 0.2:
            odom_pose=None
            if self.odom is not None:
                p=self.odom.pose.pose
                odom_pose=[p.position.x,p.position.y,yaw(p.orientation)]
            self.status_pub.publish(json_message({
                'stamp': self.get_clock().now().nanoseconds * 1e-9,
                'session_id': self.mission.session_id, 'state': self.mission.state,
                'run_token': self.run_token,
                'nav_ready': self.cfg.straight_visual or self.client.server_is_ready(),
                'reason': self.mission.reason, 'input_issue': self.healthy_reason,
                'mode': 'motion' if self.motion else 'preview', 'nav_state': self.nav.state,
                'navigation_failures':self.failures,
                'navigation_finished':self.nav.idle,
                'base_stopped':stationary,
                'velocity_permission':self.mission.motion_requested and self.nav.active and pose is not None and not visual_hold,
                'work_started_stamp':(self.get_clock().now().nanoseconds*1e-9-(now-self.mission.entered_at)
                    if self.mission.state in self.mission.WAITING else None),
                'odom_pose':odom_pose,
                'goal': [self.last_goal.x,self.last_goal.y,self.last_goal.yaw] if self.last_goal else None,
                'goal_kind': self.last_goal_kind,
                'pose':list(pose) if pose else None,
                'goal_distance_m':math.hypot(pose[0]-self.last_goal.x,pose[1]-self.last_goal.y) if pose and self.last_goal else None,
                'goal_yaw_error_rad':math.atan2(math.sin(self.last_goal.yaw-pose[2]),math.cos(self.last_goal.yaw-pose[2])) if pose and self.last_goal else None,
                'request': self.mission.request,
                'visual_mode':visual_mode,
                'selected_color':self.tracker.selected_color,
                'sdk_alignment_error_m':self.precision_error,
                'mission_mode':self.mission_mode,
                'transport_inventory':(self.mission.inventory() if self.mission_mode=='three_color' else None),
                'target_id':self.tracker.target_id,
                'target_distance_m':math.hypot(*self.tracker.relative(pose)) if self.tracker.xy and pose else None,
                'progress_m': self.lane.project(*pose[:2])[0] if pose and self.lane else None}))
            self.last_status = now
        if self.mission.request and now - self.last_request >= 0.5:
            self.request_pub.publish(json_message(self.mission.request))
            self.last_request = now

    def close(self):
        self.mission.abort(time.monotonic())
        self.publish_permit(False)
        self.nav.cancel(time.monotonic())
        deadline = time.monotonic() + 0.5
        while not self.nav.idle and time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
        self.client.destroy()


if __name__ == '__main__':
    run(CorridorNode)
