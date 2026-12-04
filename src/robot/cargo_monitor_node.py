"""Read-only retained cargo monitor; never opens a gripper automatically."""
import argparse,json,time
from pathlib import Path
from robot.cargo_health import cargo_health

def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from std_msgs.msg import String
    from ros_robot_controller_msgs.srv import GetBusServoState
    from ros_robot_controller_msgs.msg import GetBusServoCmd
    p=argparse.ArgumentParser();p.add_argument('--inspect-seconds',type=float,default=0);args=p.parse_args()
    rclpy.init();node=Node('transport_cargo_monitor')
    latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
    state={'status':{},'readings':{},'read_stamp':0.,'held_since':None,'future':None,'request_at':0.}
    output=node.create_publisher(String,'/transport/cargo_status',10)
    def receive(msg):
        try:state['status']=json.loads(msg.data)
        except (ValueError,TypeError):pass
    node.create_subscription(String,'/corridor/status',receive,latched)
    reader=node.create_client(GetBusServoState,'/ros_robot_controller/bus_servo/get_state')
    def now():return node.get_clock().now().nanoseconds*1e-9
    def tick():
        current=now();status=state['status'];active=bool((status.get('transport_inventory') or {}).get('red_held'))
        fresh=0<=current-status.get('stamp',0)<=.8
        if not active:state['held_since']=None
        elif state['held_since'] is None:state['held_since']=current;state['readings']={}
        f=state['future']
        if f is not None:
            if f.done():
                state['future']=None
                try:
                    r=f.result()
                    if r and len(r.state)==2 and len(r.state[0].temperature)==1 and len(r.state[1].temperature)==1 and len(r.state[1].position)==1:
                        state['readings']=dict(joint2_temperature_c=r.state[0].temperature[0],
                            gripper_temperature_c=r.state[1].temperature[0],gripper_position=r.state[1].position[0])
                        state['read_stamp']=current
                except Exception:state['readings']={}
            elif current-state['request_at']>.5:
                reader.remove_pending_request(f);state['future']=None;state['readings']={}
        if active and fresh and state['future'] is None and current-state['request_at']>.3 and reader.service_is_ready():
            req=GetBusServoState.Request()
            for identifier in (2,10):
                cmd=GetBusServoCmd();cmd.id=identifier;cmd.get_temperature=1
                if identifier==10:cmd.get_position=1
                req.cmd.append(cmd)
            state['request_at']=current;state['future']=reader.call_async(req)
        report=cargo_health(state['readings'],current-state['held_since']) if active else dict(healthy=True,reason='no_red_held')
        if active and not 0<=current-state['read_stamp']<=.8:report=dict(healthy=False,reason='stale_cargo_feedback')
        msg=String();msg.data=json.dumps(dict(stamp=current,session_id=status.get('session_id',''),
            active=active,**report,readings=state['readings'],actuator_commands_sent=False))
        output.publish(msg)
    node.create_timer(.1,tick)
    end=time.monotonic()+args.inspect_seconds if args.inspect_seconds else float('inf')
    try:
        while rclpy.ok() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
