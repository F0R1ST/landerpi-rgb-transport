"""RGB-D observation node. Publishes targets only, never actuator commands."""
import argparse
from collections import deque
import json
from pathlib import Path
import time
import numpy as np
from robot.mission_vision import detect_targets,observation_message,marker_alignment,stable_bracket,CameraPoseMemory
from robot.geometry import quaternion_rotation
from robot_model import forward

def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from sensor_msgs.msg import Image,CameraInfo
    from std_msgs.msg import String
    from rcl_interfaces.srv import GetParameters
    from ros_robot_controller_msgs.srv import GetBusServoState
    from ros_robot_controller_msgs.msg import GetBusServoCmd
    from robot.capture_rgbd import array,stamp,info_dict
    parser=argparse.ArgumentParser()
    parser.add_argument('--arm-root',default='/home/ubuntu/shared/landerpi_open_vocab')
    parser.add_argument('--inspect-seconds',type=float,default=0)
    args=parser.parse_args()
    root=Path(args.arm_root)
    handeye=np.asarray(json.loads((root/'config/handeye_position_candidate_20261030.json').read_text())['end_from_rgb_optical'])
    rclpy.init();node=Node('transport_rgbd_observer')
    latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
    streams={'rgb':deque(maxlen=15),'depth':deque(maxlen=15)}
    state={'status':{},'info':None,'aligned':False,'last_stamp':0.,'reason':'waiting_for_frames',
           'published':0,'marker_published':0,'last_alignment':0.,'last_read':0.}
    samples=deque(maxlen=5);pending={'parameters':None,'physical':None}
    camera_pose=CameraPoseMemory()
    observations=node.create_publisher(String,'/corridor/target_observation',10)
    alignments=node.create_publisher(String,'/transport/marker_alignment',10)
    diagnostics=node.create_publisher(String,'/transport/vision_status',latched)
    def receive_status(msg):
        try:state['status']=json.loads(msg.data)
        except (ValueError,TypeError):pass
    subscriptions=[node.create_subscription(String,'/corridor/status',receive_status,latched)]
    prefix='/ascamera/camera_publisher/'
    for key,topic in [('rgb','rgb0/image'),('depth','depth0/image_raw')]:
        subscriptions.append(node.create_subscription(Image,prefix+topic,lambda m,key=key:streams[key].append(m),qos_profile_sensor_data))
    subscriptions.append(node.create_subscription(CameraInfo,prefix+'rgb0/camera_info',lambda m:state.update(info=info_dict(m)),qos_profile_sensor_data))
    parameters=node.create_client(GetParameters,'/aurora/aurora/get_parameters')
    physical=node.create_client(GetBusServoState,'/ros_robot_controller/bus_servo/get_state')
    def now():return node.get_clock().now().nanoseconds*1e-9
    def publish(publisher,value):
        m=String();m.data=json.dumps(value,allow_nan=False);publisher.publish(m)
    def pair_between(low=float('-inf'),high=float('inf')):
        pairs=[(abs(stamp(a)-stamp(b)),a,b) for a in streams['rgb'] for b in streams['depth']
               if low<=stamp(a)<=high and abs(stamp(a)-stamp(b))<=.05]
        return max(pairs,key=lambda p:stamp(p[1])) if pairs else None
    def metadata(pair):
        delta,rgb,depth=pair
        return dict(sync_delta_s=delta,driver_parameters={'align_mode':state['aligned']},
            depth_unit_m=1. if depth.encoding=='32FC1' else .001,
            rgb_stamp=stamp(rgb),rgb_frame=rgb.header.frame_id,rgb_info=state['info'])
    def process():
        current=now();s=state['status'];phase=s.get('state','')
        f=pending['parameters']
        if f is not None and f.done():
            result=f.result();state['aligned']=bool(result and result.values and result.values[0].bool_value)
            pending['parameters']=None
        if not state['aligned'] and pending['parameters'] is None and parameters.service_is_ready():
            request=GetParameters.Request();request.names=['align_mode'];pending['parameters']=parameters.call_async(request)
        f=pending['physical']
        if f is not None:
            if f.done():
                result=f.result()
                if result and len(result.state)==5 and all(len(v.position)==1 for v in result.state):
                    samples.append((state['read_begin'],current,np.array([v.position[0] for v in result.state],dtype=float)))
                pending['physical']=None
            elif current-state['read_begin']>.5:
                physical.remove_pending_request(f);pending['physical']=None;samples.clear()
                state['reason']='physical_read_timeout'
        if phase in ('TO_PICKUP','TO_DROPOFF','WAIT_DROPOFF') and physical.service_is_ready() and pending['physical'] is None and current-state['last_read']>.12:
            request=GetBusServoState.Request()
            for identifier in range(1,6):
                cmd=GetBusServoCmd();cmd.id=identifier;cmd.get_position=1;request.cmd.append(cmd)
            state['read_begin']=current;state['last_read']=current;pending['physical']=physical.call_async(request)
        if not state['info'] or not state['aligned']:
            state['reason']='waiting_for_intrinsics_or_registered_depth';return
        if not 0<=current-s.get('stamp',0)<=.8:
            state['reason']='waiting_for_current_mission';return
        op='pickup' if phase.endswith('PICKUP') else 'dropoff' if phase.endswith('DROPOFF') else None
        if op is None:state['reason']='mission_not_seeking_target';return
        inventory=s.get('transport_inventory') or {}
        eligible=set(inventory.get('eligible',[]))
        if phase.startswith('WAIT_') and s.get('request'):eligible={s['request']['color']}
        bracket_pose=None
        bracket=stable_bracket(samples)
        if bracket:
            before,after=bracket
            if np.max(np.abs(before[2]-after[2]))<=2:
                paired=pair_between(before[1],after[0])
                if paired is not None and 0<=current-after[1]<=.3:
                    bracket_pose=(paired,forward((before[2]+after[2])/2)@handeye,after[1])
        bracket_pose,pose_cached=camera_pose.select(phase,bracket_pose,pair_between())
        pair=bracket_pose[0] if bracket_pose else pair_between()
        if pair is None or not 0<=current-stamp(pair[1])<=.5:
            state['reason']='waiting_for_fresh_rgbd';return
        if op=='dropoff' and bracket_pose is None:
            state['reason']='waiting_for_marker_camera_pose';return
        if stamp(pair[1])>state['last_stamp']:
            meta=metadata(pair)
            if bracket_pose:meta['sdk_from_camera']=bracket_pose[1].tolist()
            targets=detect_targets(array(pair[1]),array(pair[2]),meta,op,eligible)
            locked=s.get('target_id')
            if locked:targets=[t for t in targets if t['target_id']==locked]
            if targets:
                chosen=sorted(targets,key=lambda t:np.linalg.norm(t['point_camera_m']))[0]
                message=observation_message(chosen,meta,s['session_id'],op,current)
                if bracket_pose:
                    transform=bracket_pose[1]
                    message['sdk_alignment']=dict(sdk_from_camera=transform.tolist(),
                        position_sdk_m=(transform@np.r_[chosen['point_camera_m'],1.])[:3].tolist(),
                        physical_stamp=bracket_pose[2],pose_cached=pose_cached,
                        placement_tolerance_m=chosen.get('placement_tolerance_m',.02))
                publish(observations,message)
                state['published']+=1;state['reason']='observing_'+chosen['color']
            else:state['reason']='no_unambiguous_target'
            state['last_stamp']=stamp(pair[1])
        if phase=='WAIT_DROPOFF' and bracket:
            before,after=bracket
            if np.max(np.abs(before[2]-after[2]))>2:return
            bracket=pair_between(before[1],after[0])
            if bracket is None or stamp(bracket[1])<=state['last_alignment']:return
            meta=metadata(bracket)
            transform=forward((before[2]+after[2])/2)@handeye
            meta['sdk_from_camera']=transform.tolist()
            targets=detect_targets(array(bracket[1]),array(bracket[2]),meta,op,eligible)
            for target in targets:
                if target['target_id']!=s['request']['target_id']:continue
                point=(transform@np.r_[target['point_camera_m'],1.])[:3]
                try:record=marker_alignment(target,point,meta['rgb_stamp'],current,after[1])
                except ValueError:continue
                record['session_id']=s['session_id'];record['request_id']=s['request']['request_id']
                publish(alignments,record);state['marker_published']+=1
            state['last_alignment']=stamp(bracket[1])
    def tick():
        try:process()
        except Exception as exc:state['reason']=type(exc).__name__+': '+str(exc)[:180]
        publish(diagnostics,dict(stamp=now(),reason=state['reason'],registered_depth=state['aligned'],
            rgb_frames=len(streams['rgb']),depth_frames=len(streams['depth']),
            observation_count=state['published'],marker_count=state['marker_published'],
            actuator_commands_sent=False))
    node.create_timer(.1,tick)
    end=time.monotonic()+args.inspect_seconds if args.inspect_seconds else float('inf')
    try:
        while rclpy.ok() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
    except KeyboardInterrupt:pass
    finally:
        print(json.dumps({k:state[k] for k in ('reason','published','marker_published','aligned')}),flush=True)
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
