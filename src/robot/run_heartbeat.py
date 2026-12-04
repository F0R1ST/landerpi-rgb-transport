"""The single PC stop heartbeat, with no scopes, approval flags or run expiry."""
import json,math,time,threading
from pathlib import Path

heartbeat_file_lock=threading.Lock()

def motion_config(data):
    extents=data['extents_m']
    if any(type(extents.get(k)) not in (int,float) or not math.isfinite(extents[k]) or not 0<extents[k]<=1
           for k in ('front','rear','left','right')):raise ValueError('invalid_robot_extents')
    speed=data['max_linear_m_s']
    if type(speed) not in (int,float) or not math.isfinite(speed) or not 0<speed<=.15:
        raise ValueError('invalid_max_linear_speed')
    return dict(extents_m=dict(extents),max_linear_m_s=speed,
        planning_footprint=dict(robot_length=max(.30,2*max(extents['front'],extents['rear'])),
                                robot_width=max(.20,2*max(extents['left'],extents['right']))))

def read_heartbeat(path,now=None,run_id=None):
    with heartbeat_file_lock:
        text=Path(path).read_text(encoding='utf-8')
    value=json.loads(text)
    # Each writer stamps its own machine's receipt, so wall-clock calibration
    # and NTP changes cannot expire a fresh tick or extend a disconnected run.
    stamp=value.get('monotonic_stamp',value.get('stamp'));identifier=value.get('run_id')
    now=time.monotonic() if 'monotonic_stamp' in value else (time.time() if now is None else now)
    if (not isinstance(identifier,str) or not identifier or (run_id is not None and identifier!=run_id)
        or value.get('revoked') is not False or type(stamp) not in (int,float)
        or not math.isfinite(stamp) or not -.25<=now-stamp<=2.):
        raise RuntimeError('run_stop_heartbeat_lost')
    return value

def verified_run_result(message,operation,run_id):
    return (operation in ('pickup','dropoff') and message.get('success') is True
        and message.get('simulated') is False and message.get('run_id')==run_id
        and isinstance(message.get('evidence_ref'),str) and bool(message['evidence_ref'].strip())
        and (message.get('grasp_verified' if operation=='pickup' else 'place_verified') is True
             or (message.get('motion_completed') is True and message.get('completion_basis')=='executor_completed')))
