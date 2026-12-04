"""Adapt the installed Hiwonder functions; never duplicate their action sequence."""
import ast
from copy import deepcopy
import hashlib
import importlib.util
import inspect
import math
import os
from pathlib import Path
from types import SimpleNamespace

from .arm_protocol import number,vector

FACTORY_PATH='/home/ubuntu/ros2_ws/src/example/example/rgbd_function/utils/pick_and_place.py'
COMMON=('position','pitch','yaw','gripper_angle')


def probe_factory(path=FACTORY_PATH):
    """Read-only ABI check; does not import ROS or create an actuator publisher."""
    path=Path(path)
    source=path.read_bytes()
    functions={n.name:n for n in ast.parse(source).body if isinstance(n,ast.FunctionDef)}
    for name in ('pick','place'):
        expected=COMMON+(('gripper_depth',) if name=='pick' else ())+('joints_pub','kinematics_client','interpolation')
        fn=functions.get(name)
        if fn is None or tuple(a.arg for a in fn.args.args)!=expected:
            raise ValueError('unsupported_factory_signature:'+name)
    return {'path':str(path),'sha256':hashlib.sha256(source).hexdigest(),
            'functions':['pick','place'],'actuator_commands_sent':False}


def load_factory(path=FACTORY_PATH):
    probe_factory(path)
    os.environ.setdefault('MACHINE_TYPE','LanderPi_Mecanum')
    spec=importlib.util.spec_from_file_location('corridor_system_pick_and_place',path)
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def capture_plan(module,job,initial,solve,pickup_function='pick'):
    """Run the original functions with collector callbacks, without servo output."""
    if not vector(initial,5):raise ValueError('physical_joint_feedback_required')
    if pickup_function not in ('pick','pick_without_back'):raise ValueError('unsupported_pickup_function')
    function=pickup_function if job['operation']=='pickup' else 'place'
    fn=getattr(module,function,None)
    expected=COMMON+(('gripper_depth',) if job['operation']=='pickup' else ())+('joints_pub','kinematics_client','interpolation')
    if not callable(fn) or tuple(inspect.signature(fn).parameters)!=expected:
        raise ValueError('unsupported_factory_signature:'+function)
    simulated=list(initial);commands=[]
    original={name:getattr(module,name) for name in ('send_request','set_servo_position','time','stop')}

    def request(client,msg):
        pulses=solve(msg,simulated[:])
        if not vector(pulses,5) or any(not 0<=p<=1000 for p in pulses):
            raise RuntimeError('factory_target_has_no_bounded_ik')
        return SimpleNamespace(pulse=pulses)

    def collect(publisher,duration,values):
        values=list(values)
        if not number(duration) or not .02<=duration<=5 or not values:
            raise RuntimeError('invalid_factory_command_duration')
        normalized=[]
        for identifier,pulse in values:
            if type(identifier) is not int or identifier not in (1,2,3,4,5,10) or not number(pulse) or not 0<=pulse<=1000:
                raise RuntimeError('invalid_factory_servo_command')
            pulse=round(pulse)
            normalized.append((identifier,pulse))
            if identifier<=5:simulated[identifier-1]=pulse
        commands.append({'duration':float(duration),'values':normalized})

    try:
        module.send_request=request;module.set_servo_position=collect
        module.time=SimpleNamespace(sleep=lambda seconds:None);module.stop=False
        args=[deepcopy(job['position_sdk_m']),job['pitch'],job['yaw_pulse'],job['gripper_pulse']]
        if job['operation']=='pickup':args.append(job['gripper_depth'])
        completed=fn(*args,None,None,False)
        if completed is not True or not commands:raise RuntimeError('factory_plan_not_completed')
    finally:
        for name,value in original.items():setattr(module,name,value)
    return {'factory_function':function,'operation':job['operation'],'commands':commands,
            'final_joint_pulses':simulated}


def validate_clearance(plan,initial,plane,points_at):
    """Reuse the arm handoff's model envelope, including swept link segments."""
    previous=list(initial)
    for command in plan['commands']:
        goal=previous[:]
        for identifier,pulse in command['values']:
            if identifier<=5:goal[identifier-1]=pulse
        for index in range(101):
            fraction=index/100
            points=points_at([a+(b-a)*fraction for a,b in zip(previous,goal)])
            if len(points)<2 or any(not vector(p,3) for p in points):raise RuntimeError('invalid_fk_geometry')
            for left,right in zip(points,points[1:]):
                for sample in range(21):
                    t=sample/20
                    x,y,z=[a*(1-t)+b*t for a,b in zip(left,right)]
                    height=plane[0]*x+plane[1]*y+plane[2]*z+plane[3]
                    if height<.008 or (-.17<x<.1 and abs(y)<.12 and z<.145):
                        raise RuntimeError('factory_path_clearance_rejected')
        previous=goal


def execute_plan(plan,initial,send,read,wait,check):
    expected=list(initial)
    for command in plan['commands']:
        check()
        send(command['duration'],command['values'])
        wait(command['duration']+.2)
        check()
        actual=read()
        if any(i not in actual or not number(actual[i]) or not 0<=actual[i]<=1000 for i in (1,2,3,4,5,10)):
            raise RuntimeError('physical_servo_feedback_missing')
        for identifier,pulse in command['values']:
            # A closed gripper can contact an object before its commanded angle.
            # That is neither a feedback error nor proof of grasp success.
            if identifier<=5:
                expected[identifier-1]=pulse
            elif plan['operation']=='dropoff' and abs(actual[10]-pulse)>28:
                raise RuntimeError('gripper_release_feedback_outside_plan')
        if any(abs(actual[i]-expected[i-1])>28 for i in range(1,6)):
            raise RuntimeError('physical_servo_feedback_outside_plan')
        check()
    return [actual[i] for i in range(1,6)]
