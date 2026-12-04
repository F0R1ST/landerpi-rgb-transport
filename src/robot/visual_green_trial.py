"""Preflight a visual green-cube pick; motion requires explicit phase selection."""
import argparse,json,time,uuid
import numpy as np
from scipy.optimize import least_squares
from kinematics.forward_kinematics import ForwardKinematics
from kinematics.transform import pulse2angle
from inspect_taught_clearance import Geometry

LOW=np.array([375,125,0,42]); HIGH=np.array([625,875,1000,958])
OBSERVE=np.array([604,512,191,133,500])
TAUGHT=np.array([613,435,107,249,501])
GREEN=np.array([.2052081,.0106332,.0430163])
OPEN=150

def pose(q):
    a=pulse2angle(q)
    return np.array(ForwardKinematics(debug=False).get_fk(a)[0]),float(sum(a[1:4]))

def solve(seed,xyz,pitch):
    def error(x):
        p,a=pose([*x,500])
        return np.r_[p-xyz,.06*(a-np.deg2rad(pitch-90))]
    s=least_squares(error,np.clip(seed[:4],LOW+.01,HIGH-.01),bounds=(LOW,HIGH))
    q=np.r_[np.rint(s.x),500].astype(int)
    if np.linalg.norm(error(q[:4]))>.0025:raise ValueError('Unreachable target '+str(xyz))
    return q

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--phase',choices=['plan','observe','approach','cycle','grasp','full'],default='plan')
    ap.add_argument('--destination',choices=['taught','front'],default='taught')
    ap.add_argument('--bias',type=int,nargs=5)
    ap.add_argument('--green-top',type=float,nargs=3,default=GREEN.tolist())
    ap.add_argument('--pitch',type=float,default=55.)
    ap.add_argument('--yaw',type=float,default=9.)
    ap.add_argument('--pickup-pulses',type=int,nargs=5)
    ap.add_argument('--destination-bias',type=int,nargs=5)
    ap.add_argument('--taught-pulses',type=int,nargs=5,default=TAUGHT.tolist())
    ap.add_argument('--grasp-inset',type=float,default=.014)
    ap.add_argument('--extra-descent',type=float,default=0.)
    ap.add_argument('--observe-pulses',type=int,nargs=5,default=OBSERVE.tolist())
    ap.add_argument('--gate-file')
    ap.add_argument('--red-operation',choices=['pickup','dropoff'])
    ap.add_argument('--red-policy',default='/home/ubuntu/shared/landerpi_open_vocab/config/red_cargo_policy.json')
    args=ap.parse_args()
    if args.red_operation and args.phase not in ('plan','full'):
        raise ValueError('Red cargo supports only plan or full')
    if args.red_operation and args.phase=='full' and not args.gate_file:
        raise ValueError('Red cargo requires a stopped-base lease')
    observer=np.asarray(args.observe_pulses)
    if args.phase!='plan':
        import fcntl
        motion_lock=open('/tmp/landerpi_arm_transfer.lock','a')
        try:fcntl.flock(motion_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise RuntimeError('Another arm transfer is already active')
    import rclpy
    from interfaces.srv import SetString
    from servo_controller_msgs.msg import ServosPosition
    from servo_controller.bus_servo_control import set_servo_position
    from ros_robot_controller_msgs.srv import GetBusServoState
    from ros_robot_controller_msgs.msg import GetBusServoCmd
    rclpy.init(); n=rclpy.create_node('visual_green_pick_trial')
    client=n.create_client(SetString,'/ros_robot_controller/teach/transaction')
    health=n.create_client(GetBusServoState,'/ros_robot_controller/bus_servo/get_state')
    pub=n.create_publisher(ServosPosition,'/servo_controller',1) if args.phase!='plan' else None
    def wait(t):
        end=time.monotonic()+t
        while time.monotonic()<end:
            if args.gate_file:
                from transport_gate import read_gate
                read_gate(args.gate_file)
            rclpy.spin_once(n,timeout_sec=.02)
    def call(c,r):
        f=c.call_async(r);rclpy.spin_until_future_complete(n,f,timeout_sec=6)
        if not f.done():c.remove_pending_request(f)
        if not f.done() or not f.result() or not f.result().success:
            raise RuntimeError('Feedback unavailable: '+str(None if not f.done() else f.result()))
        return f.result()
    def read_once():
        # Only read-only status requests may retry a transient incomplete reply.
        # Each retry has a fresh ID; arm/gripper commands are never resent here.
        while True:
            r=SetString.Request();token=uuid.uuid4().hex
            r.data=json.dumps(dict(operation='status',request_id=token,expires_at=time.time()+5))
            try:
                v=json.loads(call(client,r).message)
                break
            except RuntimeError as exc:
                retryable=any(message in str(exc) for message in (
                    'Incomplete position or torque feedback','Feedback unavailable: None',
                    'Expired or duplicate teaching request'))
                if not retryable:raise
                wait(.12)
        assert v['request_id']==token and not v['writes_attempted']
        s=v['after'];assert all(s[str(i)]['torque']==1 for i in [1,2,3,4,5,10])
        return np.array([s[str(i)]['position'] for i in range(1,6)]),s['10']['position']
    def read():
        samples=[read_once() for _ in range(3)]
        joints=np.array([s[0] for s in samples])
        return np.rint(np.median(joints,axis=0)).astype(int),int(np.median([s[1] for s in samples]))
    def temp():
        for attempt in range(3):
            r=GetBusServoState.Request();c=GetBusServoCmd();c.id=10;c.get_temperature=1;r.cmd.append(c)
            values=call(health,r).state
            if len(values)==1 and len(values[0].temperature)==1:return values[0].temperature[0]
            wait(.12)
        raise RuntimeError('Gripper temperature readback incomplete')
    geom=Geometry()
    grasp_pose=None
    # 30 mm observed cube with 4 mm allowance on every face.
    # Place the enclosure at the SDK tool point, not the CAD jaw mesh centroid,
    # which lies about 27 mm above the tip and incorrectly bounds the payload.
    cube_bound=np.array([[x,y,z,1.] for x in (-.019,.019)
                         for y in (-.019,.019) for z in (-.019,.019)])
    yaw=np.deg2rad(args.yaw)
    cube_bound[:,:2] = cube_bound[:,:2]@np.array([[np.cos(yaw),np.sin(yaw)],[-np.sin(yaw),np.cos(yaw)]])
    def tool_pose(q,grip):
        t=geom.link_poses(q,grip)['link5'].copy()
        t[:3,3] += t[:3,:3]@np.array([0,0,.089])
        return t
    def check(a,b,grip,payload=False):
        gaps=[]
        inverse_grasp=np.linalg.inv(grasp_pose) if payload else None
        for q in np.linspace(a,b,1 if np.array_equal(a,b) else 25):
            points=None
            if payload:
                transform=tool_pose(q,grip)@inverse_grasp
                points=(cube_bound@transform.T)[:,:3]
            v=geom.clearance(q,grip,payload_points=points)
            # The cube starts on its support surface. It need not already be
            # 6 mm airborne at contact; the robot itself must keep that gap.
            height=v['minimum_robot_height_m'] if payload else v['minimum_arm_height_m']
            if payload and v['minimum_payload_height_m']<0:
                raise ValueError('Model clearance below support plane for payload')
            gaps.append(min(v['minimum_proven_body_gap_m'],height))
        if min(gaps)<.006:raise ValueError('Model clearance below 6 mm: '+str(min(gaps))+' path '+str(a.tolist())+' -> '+str(b.tolist()))
        return float(min(gaps))
    bias=np.zeros(5,dtype=int)
    loaded=False
    red_completed=False
    def send(q,duration=1.4,grip=None):
        if args.gate_file:
            from transport_gate import read_gate
            read_gate(args.gate_file)
        if pub.get_subscription_count()!=1:raise RuntimeError('Unexpected servo controller subscription count')
        command=None if q is None else q+bias
        if command is not None and (np.any(command[:4]<LOW) or np.any(command[:4]>HIGH)):
            raise RuntimeError('Corrected command outside joint limits')
        values=[] if q is None else [(i,int(v)) for i,v in enumerate(command,1)]
        if grip is not None:values.append((10,grip))
        set_servo_position(pub,duration,tuple(values));wait(duration+.2)
        actual,g=read()
        print(json.dumps(dict(event='motion_readback',target=None if q is None else q.tolist(),command=None if command is None else command.tolist(),actual=actual.tolist(),gripper=g)),flush=True)
        if q is not None and max(abs(actual-q))>22:raise RuntimeError('Joint tracking exceeded 22 pulses')
        return actual,g
    try:
        assert client.wait_for_service(timeout_sec=5) and health.wait_for_service(timeout_sec=5)
        wait(.4)
        initial,g=read()
        if args.red_operation=='dropoff':
            if not 210<=g<=480:raise RuntimeError('Red object contact is not present')
        else:assert g<175
        if args.red_operation:
            from red_cargo import red_plan,execute_red_steps
            policy=json.loads(open(args.red_policy).read())
            if args.phase!='plan' and policy.get('physically_commissioned') is not True:
                from transport_gate import read_gate
                from run_heartbeat import read_heartbeat
                gate=read_gate(args.gate_file)
                read_heartbeat(gate['heartbeat_file'],time.time(),gate['run_id'])
            route=red_plan(args.red_operation,initial,args.green_top,policy,solve,args.pitch,args.extra_descent)
            grasp_joints=(next(v['joints'] for v in route if v['name']=='descend')
                          if args.red_operation=='pickup' else initial)
            grasp_pose=tool_pose(grasp_joints,374 if args.red_operation=='pickup' else g)
            cube_bound[:,:3]+=grasp_pose[:3,3]
            if args.red_operation=='pickup':cube_bound[:,2]+=.011+args.extra_descent-.015
            q=initial;grip=g;checks={}
            for step in route:
                target=q if step['joints'] is None else np.asarray(step['joints'])
                if 'gripper' in step:
                    for value in range(min(grip,step['gripper']),max(grip,step['gripper'])+1,25):
                        check(q,q,value,step['loaded'])
                    grip=374 if step['gripper']==500 else OPEN
                checks[step['name']]=check(q,target,grip,step['loaded'])
                q=target
            print(json.dumps(dict(event='red_plan',operation=args.red_operation,steps=route,minimum_gaps=checks)),flush=True)
            if args.phase=='plan':return
            bias[:]=args.bias or [0,0,0,0,0]
            loaded=args.red_operation=='dropoff'
            def set_loaded(value):
                nonlocal loaded
                loaded=value
            def red_temperature():
                for attempt in range(3):
                    request=GetBusServoState.Request()
                    for identifier in (2,10):
                        cmd=GetBusServoCmd();cmd.id=identifier;cmd.get_temperature=1;request.cmd.append(cmd)
                    try:states=call(health,request).state
                    except RuntimeError as exc:
                        if attempt==2 or not str(exc).startswith('Feedback unavailable:'):raise
                    else:
                        if len(states)==2 and all(len(s.temperature)==1 for s in states):
                            return max(s.temperature[0] for s in states)
                    if attempt<2:wait(.12)
                raise RuntimeError('Red cargo joint/gripper temperature feedback incomplete')
            def stage_done(step,value):
                print(json.dumps(dict(event='red_'+step['name'],gripper=value)),flush=True)
            q,g,loaded=execute_red_steps(route,initial,g,check,send,red_temperature,bias,
                policy['maximum_temperature_c'],set_loaded,stage_done)
            red_completed=True
            print(json.dumps(dict(event='held_for_transport' if loaded else 'red_released_and_observing',
                                  physical_grasp_verified=False)),flush=True)
            return
        if args.phase=='observe':
            bias[:]=args.bias or [0,0,0,0,0]
            check(initial,observer,OPEN);check(initial,observer+bias,OPEN)
            wait(.3);send(observer,1.8)
            return
        green=np.asarray(args.green_top)
        if not .006<=args.grasp_inset<=.020:raise RuntimeError('Grasp inset outside 6-20 mm')
        if not 0<=args.extra_descent<=.010:raise RuntimeError('Extra descent outside 0-10 mm')
        if args.pickup_pulses is not None and args.extra_descent:
            raise RuntimeError('Extra descent applies to detected front pickup only')
        if not (.05<green[0]<.25 and -.10<green[1]<.10 and .02<green[2]<.12):
            raise RuntimeError('Observed green cube outside this trial workspace')
        # Top is supported by both RGB shape and 30 mm height over fitted table.
        if args.pickup_pulses is not None:
            pickup=np.asarray(args.pickup_pulses)
            xyz,angle=pose(pickup)
            args.pitch=90+np.rad2deg(angle)
            approach=solve(initial,xyz+[0,0,.035],args.pitch)
        else:
            approach=solve(initial,green+[0,0,.035],args.pitch)
            pickup=solve(approach,green+[0,0,-args.grasp_inset-args.extra_descent],args.pitch)
        grasp_pose=tool_pose(pickup,374)
        cube_bound[:,:3] += grasp_pose[:3,3]
        if args.pickup_pulses is None and args.extra_descent:
            # A deeper tool tip is below the cube center. Keep the payload
            # centered on the observed cube rather than lowering its model.
            cube_bound[:,2] += args.grasp_inset+args.extra_descent-.015
        raised_xyz=pose(pickup)[0]+[0,0,.050]
        if args.pickup_pulses is None:raised_xyz=green+[0,0,.050-args.grasp_inset]
        raised=solve(pickup,raised_xyz,args.pitch)
        if args.destination=='taught':
            lower=np.asarray(args.taught_pulses)
            xyz,a=pose(lower)
            above=solve(raised,xyz+[0,0,.050],90+np.rad2deg(a))
        else:
            above=solve(raised,[.2052081,.0106332,.093],55)
            lower=solve(above,[.2052081,.0106332,.040],55)
        checks={}
        checks['approach']=check(initial,approach,OPEN)
        checks['descend']=check(approach,pickup,OPEN)
        for grip in range(150,501,25):check(pickup,pickup,grip)
        for name,a,b in [('lift',pickup,raised),('transfer',raised,above),('lower',above,lower)]:
            checks[name]=check(a,b,374,True)
        checks['retract']=check(lower,above,OPEN)
        checks['observe']=check(above,observer,OPEN)
        for grip in range(150,501,25):check(lower,lower,grip)
        t=temp()
        print(json.dumps(dict(event='plan',initial=initial.tolist(),approach=approach.tolist(),pickup=pickup.tolist(),raised=raised.tolist(),above=above.tolist(),lower=lower.tolist(),minimum_gaps=checks,temperature_c=t,phase=args.phase,extra_descent_m=args.extra_descent)),flush=True)
        if args.phase=='plan':return
        if t>=45:raise RuntimeError('Allow gripper to cool before trial')
        wait(.3);q,g=read()
        if max(abs(initial-q))>3:raise RuntimeError('Initial pose changed')
        if args.phase=='approach':
            send(approach,1.8)
            return
        expected=pickup if args.phase=='grasp' else approach
        if args.phase!='full' and max(abs(q-expected))>22:raise RuntimeError('Expected starting pose not yet reached')
        bias[:]=np.array(args.bias) if args.bias is not None else (np.zeros(5,dtype=int) if args.phase=='full' else np.clip(expected-q,-20,20))
        if max(abs(bias))>32:raise RuntimeError('Feedback correction exceeds 32 pulses')
        if args.phase!='grasp':
            q,g=send(approach,1.0)
            if np.linalg.norm(pose(q)[0]-pose(approach)[0])>.008:
                bias[:]=np.clip(bias+approach-q,-32,32)
                check(q,approach+bias,OPEN)
                q,g=send(approach,.8)
            if np.linalg.norm(pose(q)[0]-pose(approach)[0])>.008:
                raise RuntimeError('Corrected approach still outside 8 mm')
        q,g=send(pickup,1.2)
        position,_=pose(q)
        if np.linalg.norm(position-pose(pickup)[0])>.008:
            bias[:]=np.clip(bias+pickup-q,-32,32)
            check(q,pickup+bias,OPEN)
            q,g=send(pickup,.8)
            position,_=pose(q)
        if np.linalg.norm(position-pose(pickup)[0])>.008:raise RuntimeError('Pickup Cartesian feedback outside 8 mm')
        loaded=True
        q,g=send(None,.7,500)
        print(json.dumps(dict(event='closed',gripper=g)),flush=True)
        if not 210<=g<=480:
            send(None,.5,OPEN);loaded=False;raise RuntimeError('No plausible contact; reopened')
        # All geometry is preflighted before closing. No interactive pause while loaded.
        for label,target in [('lift',raised),('transfer',above),('lower',lower)]:
            check(q,target,g,True)
            if label=='transfer' and args.destination_bias is not None:
                bias[:]=args.destination_bias
            q,g=send(target,1.25)
            if temp()>=48:raise RuntimeError('Gripper temperature reached 48 C')
            if not 210<=g<=480:raise RuntimeError('Gripper position inconsistent with retained object')
            print(json.dumps(dict(event=label)),flush=True)
        send(None,.5,OPEN)
        loaded=False
        send(above,1.3)
        q,g=send(observer,1.8)
        print(json.dumps(dict(event='released_and_observing',temperature_c=temp(),physical_grasp_verified=False)),flush=True)
    finally:
        if loaded and pub is not None and not args.gate_file:
            # Do not retain an unverified grip while waiting for another turn.
            set_servo_position(pub,.5,((10,OPEN),));wait(.8)
            print(json.dumps(dict(event='aborted_grip_released')),flush=True)
        elif loaded and args.gate_file and not red_completed:
            print(json.dumps(dict(event='recovery_required',grip_state='held_or_unknown')),flush=True)
        n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()

