"""A locally refreshed stopped-base lease. No ROS or actuator imports."""
import hashlib
import json
import math
from pathlib import Path
import time

FIELDS=('session_id','request_id','operation','color','target_id')

def identity(value):
    if not isinstance(value,dict):raise ValueError('invalid_request')
    if any(not isinstance(value.get(k),str) or not 0<len(value[k])<=160 for k in FIELDS):
        raise ValueError('invalid_request_identity')
    if value['operation'] not in ('pickup','dropoff') or value['color'] not in ('green','blue','red'):
        raise ValueError('invalid_work_kind')
    return {k:value[k] for k in FIELDS}

def key(value):
    return hashlib.sha256(json.dumps(identity(value),sort_keys=True).encode()).hexdigest()

def read_gate(path,now=None):
    gate=json.loads(Path(path).read_text())
    now=time.monotonic() if now is None else now
    stamp=gate.get('monotonic_stamp')
    if (type(stamp) not in (float,int) or not math.isfinite(stamp) or
            not 0<=now-stamp<=.8 or gate.get('allowed') is not True):
        raise RuntimeError('stopped_base_lease_lost')
    identity(gate['request'])
    if gate.get('heartbeat_file'):
        try:from .run_heartbeat import read_heartbeat
        except ImportError:from run_heartbeat import read_heartbeat
        read_heartbeat(gate['heartbeat_file'],time.time(),gate.get('run_id'))
    return gate
