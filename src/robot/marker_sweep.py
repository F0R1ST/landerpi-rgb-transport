"""Stopped-base servo-1 survey before red release; never commands the gripper."""
import json,time
from pathlib import Path
import numpy as np
from robot.mission_vision import detect_targets
from robot_model import forward


def locate_markers(image,depth,metadata,joints,handeye):
    transform=forward(joints)@handeye
    metadata={**metadata,'sdk_from_camera':transform.tolist()}
    return {t['color']:(transform@np.r_[t['point_camera_m'],1.])[:3].tolist()
            for t in detect_targets(image,depth,metadata,'dropoff',{'blue','green'})}


def run_sweep(home,turn,observe):
    positions={}
    try:
        positions.update(observe())
        for pulse in (625,375):
            turn(pulse);positions.update(observe())
    finally:turn(home)
    return positions


def main():
    import argparse,rclpy
    from collections import deque
    from sensor_msgs.msg import Image,CameraInfo
    from rclpy.qos import qos_profile_sensor_data
    from rcl_interfaces.srv import GetParameters
    from ros_robot_controller_msgs.srv import GetBusServoState
    from ros_robot_controller_msgs.msg import GetBusServoCmd
    from servo_controller_msgs.msg import ServosPosition
    from servo_controller.bus_servo_control import set_servo_position
    from robot.capture_rgbd import array,stamp,info_dict
    from robot.transport_gate import read_gate
    p=argparse.ArgumentParser();p.add_argument('--gate-file',required=True)
    p.add_argument('--arm-root',default='/home/ubuntu/shared/landerpi_open_vocab');args=p.parse_args()
    root=Path(args.arm_root)
    handeye=np.asarray(json.loads((root/'config/handeye_position_candidate_20261030.json').read_text())['end_from_rgb_optical'])
    rclpy.init();node=rclpy.create_node('visual_green_pick_trial')
    streams={'rgb':deque(maxlen=8),'depth':deque(maxlen=8)};state={}
    prefix='/ascamera/camera_publisher/'
    subscriptions=[]
    for key,topic in [('rgb','rgb0/image'),('depth','depth0/image_raw')]:
        subscriptions.append(node.create_subscription(Image,prefix+topic,
            lambda m,k=key:streams[k].append(m),qos_profile_sensor_data))
    subscriptions.append(node.create_subscription(CameraInfo,prefix+'rgb0/camera_info',
        lambda m:state.update(info=info_dict(m)),qos_profile_sensor_data))
    pub=node.create_publisher(ServosPosition,'/servo_controller',1)
    reader=node.create_client(GetBusServoState,'/ros_robot_controller/bus_servo/get_state')
    parameters=node.create_client(GetParameters,'/aurora/aurora/get_parameters')

    def spin():
        read_gate(args.gate_file);rclpy.spin_once(node,timeout_sec=.05)

    def response(client,request):
        while not client.service_is_ready():spin()
        future=client.call_async(request)
        while not future.done():spin()
        return future.result()

    def positions():
        request=GetBusServoState.Request()
        for identifier in range(1,6):
            cmd=GetBusServoCmd();cmd.id=identifier;cmd.get_position=1;request.cmd.append(cmd)
        while True:
            result=response(reader,request)
            if result and len(result.state)==5 and all(v.position for v in result.state):
                return [v.position[0] for v in result.state]
            spin()

    def turn(pulse):
        read_gate(args.gate_file)
        set_servo_position(pub,1.5,((1,int(pulse)),))
        end=time.monotonic()+1.7
        while time.monotonic()<end:spin()

    def observe():
        joints=positions();after=node.get_clock().now().nanoseconds*1e-9
        end=time.monotonic()+1.
        while time.monotonic()<end:
            spin()
            pairs=[(abs(stamp(a)-stamp(b)),a,b) for a in streams['rgb'] for b in streams['depth']
                   if stamp(a)>=after and abs(stamp(a)-stamp(b))<=.05]
            if pairs and state.get('info'):
                delta,rgb,depth=max(pairs,key=lambda v:stamp(v[1]))
                metadata=dict(sync_delta_s=delta,driver_parameters=dict(align_mode=aligned),
                    rgb_info=state['info'],rgb_frame=rgb.header.frame_id,
                    depth_unit_m=1. if depth.encoding=='32FC1' else .001)
                found=locate_markers(array(rgb),array(depth),metadata,joints,handeye)
                print(json.dumps(dict(event='marker_sweep_view',joints=joints,positions_sdk_m=found)),flush=True)
                return found
        return {}

    try:
        req=GetParameters.Request();req.names=['align_mode']
        result=response(parameters,req);aligned=bool(result and result.values and result.values[0].bool_value)
        home=positions()[0]
        found=run_sweep(home,turn,observe)
        print(json.dumps(dict(event='marker_sweep_complete',positions_sdk_m=found)),flush=True)
    finally:
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
