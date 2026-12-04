"""Separate process: only this node forwards nonzero velocities to the base."""
import json
import math
import os
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from rclpy.node import Node
from rclpy.callback_groups import CallbackGroup
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from .ros_common import configure, seconds, yaw, json_message, run
from .safety import VelocityGate, CommandSourceWindow, body_clearance, guard_conditions


class PolledGroup(CallbackGroup):
    """Keep two queues out of the old Humble executor that drops DDS metadata."""
    def can_execute(self, entity):
        return False

    def beginning_execution(self, entity):
        return False

    def ending_execution(self, entity):
        pass


class VelocityGuard(Node):
    def __init__(self):
        super().__init__('corridor_velocity_guard')
        self.cfg, self.motion = configure(self)
        self.gate = VelocityGate(self.cfg)
        self.source_window = CommandSourceWindow(self.cfg.command_timeout)
        self.raw_window = CommandSourceWindow(self.cfg.command_timeout)
        self.raw_at = float('-inf')
        self.permit_source = 0
        self.buffer = self.listener = None
        self.scan_at = self.odom_at = float('-inf')
        self.nearest = None
        self.fault = None
        self.conflicts = []
        self.discovery_pending = False
        self.graph_at = float('-inf')
        self.output_topic = '/controller/cmd_vel' if self.motion else '/corridor/preview_cmd_vel'
        self.publisher = self.create_publisher(Twist, self.output_topic, 1)
        self.status_pub = self.create_publisher(String, '/corridor/guard_status', 1)
        self.polled_group = PolledGroup()
        command_topic=('/corridor/collision_checked_cmd_vel' if self.cfg.collision_monitor_enabled
                       else '/corridor/nav_cmd_vel')
        self.command_sub = self.create_subscription(Twist, command_topic, lambda _: None,
                                                    1, callback_group=self.polled_group)
        self.raw_sub=None
        if self.cfg.collision_monitor_enabled:
            self.raw_sub=self.create_subscription(Twist,'/corridor/nav_cmd_vel',lambda _:None,
                1,callback_group=self.polled_group)
        self.permit_sub = self.create_subscription(String, '/corridor/motion_permit', lambda _: None,
                                                   1, callback_group=self.polled_group)
        if not self.cfg.collision_monitor_enabled:
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.create_subscription(LaserScan, '/scan_raw', self.on_scan, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_timer(0.05, self.tick)

    def fresh(self, stamp):
        value = seconds(stamp)
        age = self.get_clock().now().nanoseconds * 1e-9 - value
        return value > 0 and -0.05 <= age <= self.cfg.sensor_timeout

    def on_command(self, msg, source):
        if not self.source_window.accept(source, time.time_ns()):
            return
        values = (msg.linear.x, msg.linear.y, msg.linear.z,
                  msg.angular.x, msg.angular.y, msg.angular.z)
        if (not all(math.isfinite(v) for v in values) or
                any(abs(v) > 1e-6 for v in (msg.linear.z, msg.angular.x, msg.angular.y)) or
                (not self.cfg.straight_visual and abs(msg.linear.y)>1e-6)):
            self.gate.command(float('nan'), 0, time.monotonic())
            return
        self.gate.command(msg.linear.x,msg.angular.z,time.monotonic(),lateral=msg.linear.y)

    def on_permit(self, msg, source):
        try:
            if (source <= self.permit_source or
                    not 0 <= time.time_ns() - source <= self.cfg.permit_timeout * 1e9):
                return
            data = json.loads(msg.data)
            if not isinstance(data['session_id'], str) or type(data['enabled']) is not bool:
                raise ValueError('invalid permit')
            now = time.monotonic()
            if (data['enabled'] and (not self.gate.enabled or data['session_id'] != self.gate.session or
                    self.gate.last_permit is None or now - self.gate.last_permit > self.cfg.permit_timeout)):
                self.source_window.enable(source)
                self.raw_window.enable(source)
                self.raw_at=float('-inf')
            self.permit_source = source
            self.gate.permit(data['session_id'], data['enabled'], now)
        except (ValueError, KeyError, TypeError):
            self.gate.permit('', False, time.monotonic())

    def on_raw_command(self,msg,source):
        if self.gate.enabled and self.raw_window.accept(source,time.time_ns()):
            if (all(math.isfinite(v) for v in (msg.linear.x,msg.linear.y,msg.linear.z,
                    msg.angular.x,msg.angular.y,msg.angular.z)) and
                    all(abs(v)<=1e-6 for v in (msg.linear.z,msg.angular.x,msg.angular.y)) and
                    (self.cfg.straight_visual or abs(msg.linear.y)<=1e-6)):
                self.raw_at=time.monotonic()
            else:
                self.raw_at=float('-inf')

    def on_odom(self, msg):
        if (self.fresh(msg.header.stamp) and msg.header.frame_id == 'odom' and
                msg.child_frame_id == 'base_footprint'):
            values = (msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z)
            if all(math.isfinite(v) for v in values):
                self.odom_at = time.monotonic()

    def on_scan(self, msg):
        if not self.fresh(msg.header.stamp):
            return
        if not all(math.isfinite(v) for v in
                   (msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)):
            return
        if msg.angle_increment == 0 or msg.range_max <= msg.range_min:
            return
        try:
            tf = self.buffer.lookup_transform('base_footprint', msg.header.frame_id,
                                              Time.from_msg(msg.header.stamp))
        except Exception:
            return
        t, angle = tf.transform.translation, yaw(tf.transform.rotation)
        distances = []
        for i, value in enumerate(msg.ranges):
            if math.isfinite(value) and msg.range_min <= value <= msg.range_max:
                a = msg.angle_min + i * msg.angle_increment + angle
                distances.append(body_clearance(t.x + value * math.cos(a),
                                                t.y + value * math.sin(a), self.cfg))
        if len(distances) >= 8:
            self.nearest, self.scan_at = min(distances), time.monotonic()

    def tick(self):
        # Verified against the installed Humble rclpy: take_message returns
        # (message, {'source_timestamp': ns, 'received_timestamp': ns}).
        # Never fall back to receipt time when metadata is missing.
        subscriptions=[(self.permit_sub,self.on_permit)]
        if self.raw_sub is not None:subscriptions.append((self.raw_sub,self.on_raw_command))
        subscriptions.append((self.command_sub,self.on_command))
        for sub, callback in subscriptions:
            with sub.handle:
                item = sub.handle.take_message(sub.msg_type, sub.raw)
            if item is not None:
                if (not isinstance(item, (tuple, list)) or len(item) != 2 or
                        not isinstance(item[1], dict)):
                    continue
                source = item[1].get('source_timestamp', 0)
                if type(source) is not int or source <= 0:
                    # An unusable packet cannot refresh a command/permit lease.
                    # A later valid packet can recover without restarting the mission.
                    continue
                callback(item[0], source)
        now = time.monotonic()
        if now - self.graph_at >= 0.5:
            self.conflicts = []
            self.discovery_pending = False
            if self.motion and os.environ.get('LANDERPI_HEARTBEAT_FILE'):
                from .run_access import modules
                control = modules()[1]
                graph = {topic: [{'name': p.node_name, 'namespace': p.node_namespace,
                                  'type': p.topic_type}
                                 for p in self.get_publishers_info_by_topic(topic)]
                         for topic in control.TOPICS}
                # DDS may discover the arm endpoint before its node identity.
                # Keep driving paused without revoking already stopped arm work.
                arm=graph['/servo_controller']
                pending=[p for p in arm if p['name']=='_NODE_NAME_UNKNOWN_'
                         and p['namespace'] in ('/','_NODE_NAMESPACE_UNKNOWN_')
                         and p['type']==control.TYPES['/servo_controller']]
                self.discovery_pending=bool(pending)
                graph['/servo_controller']=[p for p in arm if p not in pending]
                self.conflicts = (control.graph_conflicts(graph, 'trial') +
                                  control.node_conflicts(self.get_node_names_and_namespaces()))
            elif self.motion:
                for topic in ('/cmd_vel', '/controller/cmd_vel'):
                    for p in self.get_publishers_info_by_topic(topic):
                        if p.node_name != self.get_name() or p.node_namespace != self.get_namespace():
                            self.conflicts.append(topic + ':' + p.node_namespace + '/' + p.node_name)
            # A duplicate coordinator/guard must never share actuator ownership.
            for name in ('corridor_velocity_guard', 'corridor_mission'):
                if self.get_node_names().count(name) > 1:
                    self.conflicts.append('duplicate_node:' + name)
            self.graph_at = now
        if self.cfg.collision_monitor_enabled:
            # Native CollisionMonitor owns scan/TF/footprint readiness and proximity.
            # Its filtered output must still pass both command-source leases below.
            fresh = clear = None
            ready = not self.conflicts and self.fault is None
        else:
            fresh, clear, ready = guard_conditions(self.cfg, self.nearest,
                now-self.scan_at, now-self.odom_at, bool(self.conflicts), self.fault)
        ready = ready and not self.discovery_pending
        try:
            from .run_access import current_run
            current_run()
        except (OSError,RuntimeError,ValueError,KeyError) as exc:
            ready=False
            if self.gate.enabled:self.fault='stop_heartbeat_lost: '+str(exc)
        if self.gate.enabled and self.conflicts and self.fault is None:
            self.fault = 'competing_velocity_publisher'
        raw_fresh=(not self.cfg.collision_monitor_enabled or
                   0<=now-self.raw_at<=self.cfg.command_timeout)
        linear,lateral,angular=self.gate.output_planar(now,ready and raw_fresh and self.fault is None,bool(self.conflicts))
        blocked_reason='controller_discovery_pending' if self.discovery_pending else ''
        if self.cfg.actuator_angular_floor and 1e-6<abs(angular)<self.cfg.actuator_angular_floor-1e-6:
            # The monitor may reduce a previously executable turn below the floor.
            # Stop both axes; never remove rotation but continue driving forward.
            linear=lateral=angular=0.0
            blocked_reason='filtered_turn_below_effective_speed'
        msg = Twist()
        msg.linear.x,msg.linear.y,msg.angular.z=linear,lateral,angular
        self.publisher.publish(msg)
        self.status_pub.publish(json_message({'ready': ready, 'fault': self.fault,
            'stamp':self.get_clock().now().nanoseconds*1e-9,
            'session_id':self.gate.session,'motion_permitted':self.gate.enabled,
            'sensors_fresh': fresh, 'clear': clear, 'body_clearance_m': self.nearest,
            'proximity_stop_enabled': self.cfg.proximity_stop_enabled,
            'collision_monitor_enabled':self.cfg.collision_monitor_enabled,
            'sensor_supervision':('native_collision_monitor' if self.cfg.collision_monitor_enabled
                                  else 'velocity_guard'),
            'raw_command_fresh':raw_fresh,
            'blocked_reason':blocked_reason,
            'conflicts': self.conflicts,
            'output_topic': self.output_topic, 'linear': linear,'lateral':lateral,'angular': angular}))

    def close(self):
        for _ in range(3):
            self.publisher.publish(Twist())
            time.sleep(0.05)


if __name__ == '__main__':
    run(VelocityGuard)
