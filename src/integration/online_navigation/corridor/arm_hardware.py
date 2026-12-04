"""Robot-only SDK and ROS bindings. No motion occurs during module import."""
import math
import statistics
import time

from .arm_factory import capture_plan,execute_plan,load_factory,validate_clearance
from .arm_protocol import fresh


class FactoryHardware:
    def __init__(self,node,factory_path,preview,check):
        import numpy as np
        from kinematics.forward_kinematics import ForwardKinematics
        from kinematics.inverse_kinematics import get_ik
        from kinematics.transform import pulse2angle,angle2pulse
        from ros_robot_controller_msgs.srv import GetBusServoState
        from ros_robot_controller_msgs.msg import GetBusServoCmd
        from servo_controller_msgs.msg import ServosPosition
        from servo_controller.bus_servo_control import set_servo_position
        self.node,self.preview,self.check=node,preview,check
        self.motion_policy=None
        self.np,self.pulse2angle,self.angle2pulse,self.get_ik=np,pulse2angle,angle2pulse,get_ik
        self.State,self.Cmd=GetBusServoState,GetBusServoCmd
        self.reader=node.create_client(GetBusServoState,'/ros_robot_controller/bus_servo/get_state')
        self.publisher=None if preview else node.create_publisher(ServosPosition,'/servo_controller',1)
        self.send_position=set_servo_position
        self.factory=load_factory(factory_path)
        self.fk=ForwardKinematics(debug=False)
        self.links=[]
        for l1,l2,l3,tool in ((.074,0,0,0),(.074,.074,0,0),(.074,.074,.05,0),(.074,.074,.05,.089)):
            model=ForwardKinematics(debug=False);model.set_link(.152,l1,l2,l3,tool);self.links.append(model)

    def wait(self,seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            self.check();time.sleep(min(.02,max(0,deadline-time.monotonic())))

    def read(self):
        deadline=time.monotonic()+3
        while not self.reader.service_is_ready():
            self.check()
            if time.monotonic()>deadline:raise RuntimeError('physical_servo_feedback_service_unavailable')
            time.sleep(.02)
        request=self.State.Request()
        for identifier in (1,2,3,4,5,10):
            item=self.Cmd();item.id=identifier;item.get_position=1;request.cmd.append(item)
        samples=[]
        for _ in range(3):
            self.check();future=self.reader.call_async(request);deadline=time.monotonic()+3
            while not future.done():
                self.check()
                if time.monotonic()>deadline:
                    future.cancel();raise RuntimeError('physical_servo_feedback_timeout')
                time.sleep(.02)
            response=future.result()
            if response is None or len(response.state)!=6 or any(not item.position for item in response.state):
                raise RuntimeError('physical_servo_feedback_missing')
            samples.append([float(item.position[0]) for item in response.state])
        if max(max(row[i] for row in samples)-min(row[i] for row in samples) for i in range(5))>4:
            raise RuntimeError('physical_arm_is_not_stationary')
        return {identifier:statistics.median(row[index] for row in samples)
                for index,identifier in enumerate((1,2,3,4,5,10))}

    def solve(self,request,current):
        self.check();candidates=[]
        for solution in self.get_ik(list(request.position),float(request.pitch),
                                    [float(request.pitch)-.1,float(request.pitch)+.1],.1):
            for raw in self.angle2pulse(solution[0],True):
                p=[round(float(v)) for v in raw]
                if len(p)!=5 or any(not 0<=v<=1000 for v in p):continue
                policy=getattr(self,'motion_policy',None)
                if policy is not None and any(not low<=v<=high for v,(low,high) in zip(p,policy.planning_limits)):continue
                xyz=self.fk.get_fk(self.pulse2angle(p))[0]
                if math.dist(xyz,request.position)<.003:candidates.append(p)
        if not candidates:raise RuntimeError('factory_target_has_no_bounded_ik')
        policy=getattr(self,'motion_policy',None)
        if policy is not None and not self.preview:
            # A closer preview-only IK branch must not hide an executable one.
            executable=[p for p in candidates if all(low<=v<=high for v,(low,high) in zip(p,policy.execution_limits))]
            if executable:candidates=executable
        return min(candidates,key=lambda p:sum(abs(a-b) for a,b in zip(p,current)))

    def points(self,pulses):
        # Normalize SDK NumPy scalars at this boundary; protocol validation stays strict.
        return [[0.,0.,.152]]+[[float(value) for value in
            model.get_fk(self.pulse2angle(list(pulses)))[0]] for model in self.links]

    def run(self,job):
        self.check();feedback=self.read();initial=[feedback[i] for i in range(1,6)]
        recorded=job.get('physical_servo_pulses')
        if not isinstance(recorded,dict) or any(str(i) not in recorded or abs(recorded[str(i)]-feedback[i])>4 for i in range(1,6)):
            raise RuntimeError('arm_pose_changed_since_target_capture')
        if job['operation']=='pickup' and not 100<=feedback[10]<=220:
            raise RuntimeError('pickup_requires_open_gripper')
        policy=getattr(self,'motion_policy',None)
        if policy is None:
            plan=capture_plan(self.factory,job,initial,self.solve)
            validate_clearance(plan,initial,job['support_plane_sdk'],self.points)
        else:
            from .arm_motion import NoMotionPlan,plan_factory_motion
            try:
                plan=plan_factory_motion(self.factory,job,initial,self.solve,self.points,policy,
                                         preview=self.preview,check=self.check)
            except NoMotionPlan as exc:
                self.last_motion_report=exc.report
                raise
        self.check()
        if self.preview:return {'preview':True,'plan':plan,'execution_completed':False}
        again=self.read()
        if any(abs(again[i]-initial[i-1])>4 for i in range(1,6)):
            raise RuntimeError('arm_moved_during_factory_preflight')
        first_send=True
        def send(duration,values):
            nonlocal first_send
            self.check()
            if first_send:
                now=self.node.get_clock().now().nanoseconds*1e-9
                if not fresh(job['capture_stamp'],now,5.):raise RuntimeError('stale_arm_target_after_preflight')
                first_send=False
            if self.publisher.get_subscription_count()==0:raise RuntimeError('servo_controller_unavailable')
            self.send_position(self.publisher,duration,tuple(values))
        actual=execute_plan(plan,initial,send,self.read,self.wait,self.check)
        points=self.points(actual)
        transport=(all(-.17<=x<=.17 and abs(y)<=.12 and z>=.008 for x,y,z in points) and
                   max(abs(a-b) for a,b in zip(actual,plan['final_joint_pulses']))<=8)
        return {'execution_completed':True,'transport_safe':transport,'final_joint_pulses':actual,
                'plan':plan,'grasp_verified':False,'place_verified':False}

    def confirmation_snapshot(self,job,plan):
        """Read anew while waiting, including after an external confirmation."""
        feedback=self.read();actual=[feedback[i] for i in range(1,6)]
        if max(abs(a-b) for a,b in zip(actual,plan['final_joint_pulses']))>8:
            raise RuntimeError('confirmation_arm_pose_changed')
        points=self.points(actual)
        # Also check actual feedback geometry; a nominal plan is insufficient.
        plane=job['support_plane_sdk']
        for left,right in zip(points,points[1:]):
            for i in range(21):
                t=i/20;x,y,z=[a*(1-t)+b*t for a,b in zip(left,right)]
                if sum(a*b for a,b in zip(plane[:3],(x,y,z)))+plane[3]<.008 or (-.17<x<.1 and abs(y)<.12 and z<.145):
                    raise RuntimeError('confirmation_actual_arm_clearance')
        if job['operation']=='pickup':
            if feedback[10]<=220 or not all(-.17<=x<=.17 and abs(y)<=.12 and z>=.008 for x,y,z in points):
                raise RuntimeError('confirmation_arm_not_in_transport_envelope')
        elif abs(feedback[10]-job['gripper_pulse'])>28:
            raise RuntimeError('confirmation_gripper_no_longer_open')
        return {'transport_safe':True,'physical_joint_pulses':actual}

    def close(self):
        if self.publisher is not None:self.node.destroy_publisher(self.publisher)
        self.node.destroy_client(self.reader)
