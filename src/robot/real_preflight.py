"""Bounded read-only sensor/arm-service check; no actuator publishers."""
import json,time
from collections import deque

def fresh_rgbd_pair(rgb_stamps,depth_stamps,now):
    """Use matched source timestamps rather than the order DDS callbacks arrive."""
    pairs=[(rgb,depth) for rgb in rgb_stamps for depth in depth_stamps
           if -.05<=now-rgb<=.8 and -.05<=now-depth<=.8 and abs(rgb-depth)<=.05]
    if not pairs:return None
    rgb,depth=max(pairs,key=lambda pair:min(pair))
    return dict(rgb_stamp=rgb,depth_stamp=depth,sync_delta_seconds=abs(rgb-depth),
                max_age_seconds=max(now-rgb,now-depth))

def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image,CameraInfo,LaserScan
    from nav_msgs.msg import Odometry
    from rcl_interfaces.srv import GetParameters
    rclpy.init();n=rclpy.create_node('transport_real_preflight');seen={};subscriptions=[]
    frame_stamps={'rgb':deque(maxlen=30),'depth':deque(maxlen=30)}
    prefix='/ascamera/camera_publisher/'
    for key,topic,kind in [('rgb',prefix+'rgb0/image',Image),('depth',prefix+'depth0/image_raw',Image),
        ('camera_info',prefix+'rgb0/camera_info',CameraInfo),('scan','/scan_raw',LaserScan),('odom','/odom',Odometry)]:
        def receive(message,key=key):
            stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
            seen[key]=stamp
            if key in frame_stamps:frame_stamps[key].append(stamp)
        subscriptions.append(n.create_subscription(kind,topic,receive,qos_profile_sensor_data))
    c=n.create_client(GetParameters,'/aurora/aurora/get_parameters');future=None;aligned=False
    until=time.monotonic()+5
    while time.monotonic()<until:
        rclpy.spin_once(n,timeout_sec=.05)
        if future is None and c.service_is_ready():
            request=GetParameters.Request();request.names=['align_mode'];future=c.call_async(request)
        if future is not None and future.done():
            result=future.result();aligned=bool(result and result.values and result.values[0].bool_value)
    now=n.get_clock().now().nanoseconds*1e-9
    ages={k:now-v for k,v in seen.items()}
    issues=['missing_or_stale_'+k for k in ('rgb','depth','camera_info','scan','odom') if k not in ages or not -.05<=ages[k]<=.8]
    if not aligned:issues.append('camera_depth_alignment_not_enabled')
    pair=fresh_rgbd_pair(frame_stamps['rgb'],frame_stamps['depth'],now)
    if pair is None:issues.append('rgb_depth_not_synchronized')
    services=dict(n.get_service_names_and_types())
    if '/ros_robot_controller/teach/transaction' not in services:issues.append('physical_arm_feedback_service_missing')
    competing=[name for name in n.get_node_names() if name in ('corridor_mission','corridor_velocity_guard','slam_toolbox','controller_server','planner_server','corridor_full_flow_runner')]
    if competing:issues.append('existing_navigation_stack:'+','.join(competing))
    result=dict(ready=not issues,issues=issues,sensor_ages_seconds=ages,depth_aligned=aligned,
                rgbd_pair=pair,actuator_commands_sent=False)
    n.destroy_node();rclpy.shutdown();print(json.dumps(result));return 0

if __name__=='__main__':raise SystemExit(main())
