"""Pure retained-red contact/temperature/time limits, never actuator commands."""
import math

def cargo_health(readings,held_seconds,max_seconds=120.,max_temperature=45.):
    names=('joint2_temperature_c','gripper_temperature_c','gripper_position')
    if any(type(readings.get(n)) not in (float,int) or not math.isfinite(readings[n]) for n in names):
        return dict(healthy=False,reason='incomplete_physical_cargo_feedback')
    if not 210<=readings['gripper_position']<=480:return dict(healthy=False,reason='red_contact_lost')
    if max(readings[n] for n in names[:2])>=max_temperature:return dict(healthy=False,reason='red_temperature_limit')
    if not math.isfinite(held_seconds) or not 0<=held_seconds<max_seconds:return dict(healthy=False,reason='red_hold_time_limit')
    return dict(healthy=True,reason='retained_red_feedback_ok')
