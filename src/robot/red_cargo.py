"""Red cargo trajectory construction. Pure math; no ROS/actuator imports."""
import numpy as np

LOW=np.array([375,125,0,42,0]);HIGH=np.array([625,875,1000,958,1000])

def execute_red_steps(route,initial,gripper,check,send,temperature,bias,max_temperature,on_loaded,on_step):
    q=np.asarray(initial);g=gripper
    loaded=210<=g<=480;on_loaded(loaded)
    for step in route:
        if temperature()>=max_temperature:raise RuntimeError('Red cargo temperature limit')
        target=None if step['joints'] is None else np.asarray(step['joints'])
        if target is not None:check(q,target+np.asarray(bias),g,loaded)
        if step.get('gripper')==500:loaded=True;on_loaded(True)
        q,g=send(target,.7 if 'gripper' in step else 1.25,step.get('gripper'))
        if step.get('gripper')==150 and not 0<=g<175:
            raise RuntimeError('Red gripper failed to open; held state is uncertain')
        loaded=step['loaded'];on_loaded(loaded)
        if loaded and not 210<=g<=480:raise RuntimeError('Red cargo contact lost')
        if temperature()>=max_temperature:raise RuntimeError('Red cargo temperature limit')
        on_step(step,g)
    return q,g,loaded

def red_plan(operation,initial,target_top,policy,solve,pitch=55.,extra_descent=.01):
    def joints(value):
        a=np.asarray(value,dtype=float)
        if a.shape!=(5,) or not np.isfinite(a).all() or np.any(a<LOW) or np.any(a>HIGH):
            raise ValueError('red_joint_limits')
        return np.rint(a).astype(int).tolist()
    initial=joints(initial)
    factory=joints(policy['factory_initial_pulses'])
    if not policy.get('factory_initial_source') or factory==[500]*5:
        raise ValueError('factory_initial_requires_real_action_record')
    def segment(name,q,loaded,gripper=None):
        row=dict(name=name,joints=None if q is None else joints(q),loaded=loaded)
        if gripper is not None:row['gripper']=gripper
        return row
    if operation=='pickup':
        top=np.asarray(target_top,dtype=float)
        if top.shape!=(3,) or not np.isfinite(top).all() or not (.05<top[0]<.25 and abs(top[1])<.1 and .02<top[2]<.12):
            raise ValueError('red_target_outside_workspace')
        if not 0<=extra_descent<=.01:raise ValueError('invalid_extra_descent')
        approach=joints(solve(initial,top+[0,0,.035],pitch))
        pickup=joints(solve(approach,top+[0,0,-.011-extra_descent],pitch))
        raised=joints(solve(pickup,top+[0,0,.039],pitch))
        carry=factory
        return [segment('approach',approach,False),segment('descend',pickup,False),
                segment('close',None,True,500),segment('lift',raised,True),segment('carry',carry,True)]
    if operation!='dropoff':raise ValueError('unknown_red_operation')
    release=np.asarray(policy['front_release_sdk_m'],dtype=float)
    if release.shape!=(3,) or not np.isfinite(release).all() or not (.02<=release[2]<=.08):
        raise ValueError('invalid_red_release')
    above=joints(solve(factory,release+[0,0,.05],55.))
    lower=joints(solve(above,release,55.))
    return [segment('factory_initial',factory,True),segment('above_marker',above,True),
            segment('lower_to_marker',lower,True),segment('open',None,False,150),
            segment('retract',above,False),segment('observe',policy['observe_pulses'],False)]
