"""Small ROS-only utilities. Pure planning modules do not depend on this file."""
import json
import math
from pathlib import Path
import signal

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from .settings import Settings

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                    reliability=ReliabilityPolicy.RELIABLE)


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def json_message(value):
    return String(data=json.dumps(value, allow_nan=False))


def configure(node):
    default = str(Path(__file__).resolve().parents[1] / 'corridor_config.json')
    node.declare_parameter('config', default)
    node.declare_parameter('enable_motion', False)
    cfg = Settings.load(node.get_parameter('config').value)
    motion = node.get_parameter('enable_motion').value
    if type(motion) is not bool:
        raise ValueError('enable_motion must be a ROS boolean')
    if motion:
        cfg.validate_motion()
    return cfg, motion


def run(factory, args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)

    def interrupted(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    node = None
    try:
        node = factory()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
