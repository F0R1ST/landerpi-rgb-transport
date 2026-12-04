"""Select one complete factory plan; no ROS, hardware commands or calibration changes."""
from copy import deepcopy
from dataclasses import dataclass
import math
import time
from types import SimpleNamespace

from .arm_factory import capture_plan,validate_clearance
from .arm_protocol import number,vector

# Integer pulse intersection with the installed vendor transform.py limits.
SDK_LIMITS=((0,1000),(125,875),(0,1000),(42,958),(0,1000))
DEFAULT_PLANNING=((375,625),(125,875),(0,1000),(42,958),(438,562))
DEFAULT_EXECUTION=((400,600),(200,800),(80,800),(50,500),(480,520))


class NoMotionPlan(RuntimeError):
    def __init__(self,reason,report):
        needed=sorted({item for row in report.get('qualification_rejections',[]) for item in row['needed']})
        suffix='; needs:'+','.join(needed) if needed else ''
        super().__init__(reason+suffix);self.report=report


def _limits(value,name):
    if not isinstance(value,(tuple,list)) or len(value)!=5:raise ValueError(name)
    result=[]
    for index,pair in enumerate(value):
        if (not isinstance(pair,(tuple,list)) or len(pair)!=2 or
                any(type(v) is not int for v in pair) or
                not SDK_LIMITS[index][0]<=pair[0]<=pair[1]<=SDK_LIMITS[index][1]):
            raise ValueError(name+':outside_sdk_joint'+str(index+1))
        result.append(tuple(pair))
    return tuple(result)


@dataclass(frozen=True)
class MotionPolicy:
    pitch_candidates: tuple=(45.,50.,55.,60.,65.,70.,75.)
    planning_limits: tuple=DEFAULT_PLANNING
    execution_limits: tuple=DEFAULT_EXECUTION
    preview_wrist_pulses: tuple=(500,438,562)
    camera_reference_wrist_pulses: tuple=(500,)
    carry_position: tuple=(.16,0.,.13)
    carry_pitch: float=65.
    carry_duration: float=1.2
    pickup_function: str='pick_without_back'
    max_planning_seconds: float=2.5

    @classmethod
    def from_dict(cls,data):
        if not isinstance(data,dict):raise ValueError('motion_policy_must_be_object')
        unknown=set(data)-set(cls.__dataclass_fields__)
        if unknown:raise ValueError('unknown_motion_policy_fields:'+','.join(sorted(unknown)))
        values={**{name:field.default for name,field in cls.__dataclass_fields__.items()},**data}
        for name in ('planning_limits','execution_limits'):values[name]=_limits(values[name],name)
        for plan,verified in zip(values['planning_limits'],values['execution_limits']):
            if not plan[0]<=verified[0]<=verified[1]<=plan[1]:raise ValueError('execution_range_outside_planning_range')
        pitches=values['pitch_candidates']
        if (not isinstance(pitches,(list,tuple)) or not pitches or len(pitches)>31 or
                any(not number(p) or not 45<=p<=75 for p in pitches)):
            raise ValueError('pitch_candidates_require_45_to_75_degrees')
        values['pitch_candidates']=tuple(dict.fromkeys(float(p) for p in pitches))
        for name in ('preview_wrist_pulses','camera_reference_wrist_pulses'):
            pulses=values[name];low,high=values['planning_limits'][4]
            if (not isinstance(pulses,(list,tuple)) or not pulses or len(pulses)>9 or
                    any(type(p) is not int or not low<=p<=high for p in pulses)):
                raise ValueError('invalid_'+name)
            values[name]=tuple(dict.fromkeys(pulses))
        if not set(values['camera_reference_wrist_pulses']).issubset(values['preview_wrist_pulses']):
            raise ValueError('camera_reference_wrist_not_in_candidates')
        if values['camera_reference_wrist_pulses']!=(500,):
            raise ValueError('camera_reference_wrist_requires_500_until_recalibrated')
        p=values['carry_position']
        if not vector(p,3) or p[0]<=0 or not .05<=math.hypot(p[0],p[1])<=.30 or not .06<=p[2]<=.25:
            raise ValueError('invalid_carry_position')
        values['carry_position']=tuple(float(v) for v in p)
        if not number(values['carry_pitch']) or not 45<=values['carry_pitch']<=85:raise ValueError('invalid_carry_pitch')
        if not number(values['carry_duration']) or not .2<=values['carry_duration']<=5:raise ValueError('invalid_carry_duration')
        if not number(values['max_planning_seconds']) or not 0<values['max_planning_seconds']<=5:raise ValueError('invalid_planning_budget')
        if values['pickup_function'] not in ('pick','pick_without_back'):raise ValueError('invalid_pickup_function')
        return cls(**values)


def _states(plan,initial):
    state=list(initial);yield state[:]
    for command in plan['commands']:
        for identifier,pulse in command['values']:
            if identifier<=5:state[identifier-1]=pulse
        yield state[:]


def _range_check(plan,initial,limits):
    for state in _states(plan,initial):
        if not vector(state,5):raise ValueError('invalid_planned_joint_vector')
        for index,(value,(low,high)) in enumerate(zip(state,limits)):
            if not low<=value<=high:raise ValueError('joint'+str(index+1)+'_planning_limit')


def _qualification(plan,initial,policy,yaw):
    reasons=[]
    for state in _states(plan,initial):
        for index,(value,(low,high)) in enumerate(zip(state,policy.execution_limits)):
            reason='joint'+str(index+1)+'_installation_range'
            if not low<=value<=high and reason not in reasons:reasons.append(reason)
    if yaw not in policy.camera_reference_wrist_pulses:reasons.append('wrist_camera_and_cable_qualification')
    return reasons


def _score(plan,initial,policy,preferred_pitch,chosen_pitch,yaw):
    previous=list(initial);travel=0.;margin=1000.
    for state in list(_states(plan,initial))[1:]:
        travel+=sum(abs(a-b) for a,b in zip(previous,state))
        margin=min(margin,*(min(v-low,high-v) for v,(low,high) in zip(state,policy.planning_limits)))
        previous=state
    duration=sum(c['duration']+.2 for c in plan['commands'])
    # Ranking proxies only: this is not a measured execution time or torque model.
    score=duration+travel/1000.+.05*20/(20+margin)
    return (score,abs(chosen_pitch-preferred_pitch),abs(yaw-500)),duration,travel,margin


def plan_factory_motion(factory,job,initial,solve,points_at,policy,preview=False,check=lambda:None,clock=time.monotonic):
    if isinstance(policy,MotionPolicy):policy={name:getattr(policy,name) for name in policy.__dataclass_fields__}
    policy=MotionPolicy.from_dict(policy)
    start=clock();report={'attempted':0,'kinematic_rejections':[],'collision_rejections':[],
                         'qualification_rejections':[],'physical_motion_started':False}
    def budget():
        check()
        if clock()-start>policy.max_planning_seconds:raise NoMotionPlan('motion_planning_budget_exhausted',report)
    budget()
    if not vector(initial,5):raise ValueError('physical_joint_feedback_required')
    plane=job.get('support_plane_sdk')
    if not vector(plane,4) or abs(math.sqrt(sum(v*v for v in plane[:3]))-1)>.01 or plane[2]<.8:
        raise ValueError('invalid_support_plane')
    candidates=[]
    pitches=sorted(policy.pitch_candidates,key=lambda p:abs(p-job['pitch']))
    yaws=policy.preview_wrist_pulses if preview else policy.camera_reference_wrist_pulses
    def bounded_solve(request,current):
        pulses=list(solve(request,current))
        if not vector(pulses,5):raise ValueError('invalid_sdk_solution')
        for index,(pulse,(low,high)) in enumerate(zip(pulses,policy.planning_limits)):
            if not low<=pulse<=high:raise ValueError('joint'+str(index+1)+'_planning_limit')
        return pulses
    for pitch in pitches:
        for yaw in yaws:
            budget();report['attempted']+=1;candidate=deepcopy(job)
            candidate.update(pitch=pitch,yaw_pulse=yaw)
            try:
                plan=capture_plan(factory,candidate,initial,bounded_solve,pickup_function=policy.pickup_function)
                if job['operation']=='pickup' and policy.pickup_function=='pick_without_back':
                    carry=bounded_solve(SimpleNamespace(position=list(policy.carry_position),pitch=policy.carry_pitch),plan['final_joint_pulses'])
                    carry=[round(p) for p in carry];carry[4]=yaw
                    plan['commands'].append({'duration':policy.carry_duration,'values':[(i+1,p) for i,p in enumerate(carry)]})
                    plan['final_joint_pulses']=carry;plan['factory_function']='pick_without_back+checked_carry'
                _range_check(plan,initial,policy.planning_limits)
                needed=_qualification(plan,initial,policy,yaw)
                if not preview and needed:
                    report['qualification_rejections'].append({'pitch':pitch,'yaw':yaw,'needed':needed});continue
                score,duration,travel,margin=_score(plan,initial,policy,job['pitch'],pitch,yaw)
                candidates.append((score,plan,pitch,yaw,needed,duration,travel,margin))
            except (RuntimeError,ValueError) as exc:
                report['kinematic_rejections'].append({'pitch':pitch,'yaw':yaw,'reason':str(exc)})
    report['kinematically_valid_candidates']=len(candidates)
    for score,plan,pitch,yaw,needed,duration,travel,margin in sorted(candidates,key=lambda row:row[0]):
        budget()
        try:validate_clearance(plan,initial,plane,points_at)
        except (RuntimeError,ValueError) as exc:
            report['collision_rejections'].append({'pitch':pitch,'yaw':yaw,'reason':str(exc)});continue
        budget()
        report.update(selected_pitch=pitch,selected_yaw_pulse=yaw,execution_qualified=not needed,
                      qualification_needed=needed,score=score[0],nominal_action_duration_s=duration,
                      joint_travel_pulses=travel,minimum_joint_margin_pulses=margin,
                      planning_seconds=clock()-start)
        plan['pose_search']=report
        return plan
    raise NoMotionPlan('no_complete_qualified_motion_plan' if not preview else 'no_complete_motion_plan',report)
