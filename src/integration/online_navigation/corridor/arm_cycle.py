"""Preflight a factory pick and its reverse placement before any servo output."""
from copy import deepcopy
import math
from .arm_factory import validate_clearance

def _states(plan,initial):
    state=list(initial);result=[state[:]]
    for command in plan['commands']:
        for i,pulse in command['values']:
            if i<=5:state[i-1]=pulse
        result.append(state[:])
    return result

def return_plan(pick,initial,completed):
    commands=pick['commands'];states=_states(pick,initial)
    closures=[j for j,c in enumerate(commands) if any(i==10 and pulse>220 for i,pulse in c['values'])]
    if len(closures)!=1:raise ValueError('need_exactly_one_factory_closure')
    if not 0<=completed<=len(commands):raise ValueError('invalid_completed_prefix')
    close=closures[0];closed=completed>close;result=[]
    def reverse(indices,phase):
        for j in indices:
            if any(i<=5 for i,_ in commands[j]['values']) and states[j]!=states[j+1]:
                result.append({'duration':max(.6,commands[j]['duration']),
                               'values':list(enumerate(states[j],1)),'phase':phase})
    if closed:
        reverse(range(completed-1,close,-1),'return_to_table')
        result.append({'duration':.5,'values':[(10,200)],'phase':'release_on_table'})
        reverse(range(close-1,-1,-1),'retreat_and_fold')
    else:reverse(range(completed-1,-1,-1),'retreat_and_fold')
    return {'operation':'pickup','commands':result,'final_joint_pulses':list(initial),
            'factory_function':'reverse_checked_factory_path_then_release_and_fold'}

def finish_cycle(pick,initial,plane,points,limits):
    result=deepcopy(pick)
    for i,c in enumerate(result['commands']):c['phase']='factory_pick_'+str(i)
    reverse=return_plan(pick,initial,len(pick['commands']))
    result['commands'].extend(reverse['commands']);result['final_joint_pulses']=list(initial)
    for q in _states(result,initial):
        for i,(value,(low,high)) in enumerate(zip(q,limits),1):
            if not low<=value<=high:raise ValueError('cycle_joint'+str(i)+'_limit')
    validate_clearance(result,initial,plane,points)
    result['return_and_fold_preflight_passed']=True
    result['pickup_command_count']=len(pick['commands'])
    return result

def health_action(temperatures,voltages):
    if (len(temperatures)!=6 or len(voltages)!=6 or
        any(type(v) not in (int,float) or not math.isfinite(v) for v in [*temperatures,*voltages])):
        raise RuntimeError('physical_health_feedback_missing')
    if max(temperatures)>=53:raise RuntimeError('temperature_hard_stop_support_arm')
    if min(voltages)<6900 or max(voltages)>8500:raise RuntimeError('voltage_outside_trial_bounds')
    return 'return' if max(temperatures)>=48 else 'continue'

def tracking_correction(command,expected,actual,bias,remaining,plane,points,limits):
    """One coordinated, bounded correction, only after the full exit is checked."""
    identifiers={i for i,_ in command['values'] if i in (2,3,4)}
    if not identifiers:raise ValueError('no_coordinated_arm_joints_to_correct')
    updated=dict(bias)
    for i in identifiers:
        error=expected[i-1]-actual[i-1]
        updated[i]+=max(-10.,min(10.,error))
        if abs(updated[i])>25:raise ValueError('tracking_correction_bias_budget')
    correction={'duration':.5,'values':[(i,round(expected[i-1]+updated[i])) for i in sorted(identifiers)]}
    future=[{'duration':c['duration'],'values':[(i,round(v+updated[i]) if i<=5 else v) for i,v in c['values']]} for c in remaining]
    plan={'commands':[correction,*future]}
    for q in _states(plan,actual):
        for i,(value,(low,high)) in enumerate(zip(q,limits),1):
            if not low<=value<=high:raise ValueError('correction_joint'+str(i)+'_limit')
    validate_clearance(plan,actual,plane,points)
    return correction,updated

def read_stationary(read,wait,check):
    """Retry briefly; only a new complete read passing the original gate succeeds."""
    for attempt in range(3):
        check()
        try:return read()
        except RuntimeError as exc:
            if str(exc) not in ('physical_arm_is_not_stationary','physical_servo_feedback_missing') or attempt==2:raise
            wait(.15)
