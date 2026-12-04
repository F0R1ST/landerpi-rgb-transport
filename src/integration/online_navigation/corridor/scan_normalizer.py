"""SLAM-only fixed geometry. The raw scan remains available to Nav2 and guard."""
import math
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from .scan_geometry import fixed_ranges
from .ros_common import run


class ScanNormalizer(Node):
    def __init__(self):
        super().__init__('corridor_slam_scan_normalizer')
        self.publisher=self.create_publisher(LaserScan,'/corridor/slam_scan',10)
        self.create_subscription(LaserScan,'/scan_raw',self.receive,qos_profile_sensor_data)

    def receive(self,msg):
        if not (math.isfinite(msg.range_min) and math.isfinite(msg.range_max) and
                msg.range_max>msg.range_min):return
        valid=[v if msg.range_min<=v<=msg.range_max else float('nan') for v in msg.ranges]
        try:values=fixed_ranges(valid,msg.angle_min,msg.angle_increment)
        except ValueError:return
        result=LaserScan();result.header=msg.header
        result.angle_min=-math.pi;result.angle_increment=2*math.pi/len(values)
        result.angle_max=result.angle_min+(len(values)-1)*result.angle_increment
        result.scan_time=msg.scan_time;result.time_increment=0.
        result.range_min=msg.range_min;result.range_max=msg.range_max;result.ranges=values
        self.publisher.publish(result)

    def close(self):pass


if __name__=='__main__':run(ScanNormalizer)
