"""Navigation/arm handoff policy, independent of ROS and physical actuators."""
from copy import deepcopy
import json
import math
import os
from pathlib import Path

IDENTITY=('session_id','request_id','operation','color','target_id')


def number(value):
    return type(value) in (int,float) and math.isfinite(value)


def vector(value,size):
    return isinstance(value,(list,tuple)) and len(value)==size and all(number(x) for x in value)


def identity(value):
    if not isinstance(value,dict) or any(not isinstance(value.get(k),str) or
            not 0<len(value[k])<=160 for k in IDENTITY):
        raise ValueError('invalid_work_identity')
    if value['operation'] not in ('pickup','dropoff') or value['color'] not in ('red','green','blue'):
        raise ValueError('invalid_work_operation_or_color')
    return {k:value[k] for k in IDENTITY}


def fresh(stamp,now,limit):
    return number(stamp) and number(now) and stamp>0 and 0<=now-stamp<=limit


def interlock(status,guard,now,request,preview=False,timeout=.8):
    """Require both coordinator intent and the guard's observed actuator state."""
    if not isinstance(status,dict) or not fresh(status.get('stamp'),now,timeout):
        return 'stale_navigation_status'
    if not isinstance(guard,dict) or not fresh(guard.get('stamp'),now,timeout):
        return 'stale_velocity_guard'
    if (status.get('session_id')!=request['session_id'] or
            status.get('state')!='WAIT_'+request['operation'].upper() or
            not isinstance(status.get('request'),dict) or
            any(status['request'].get(k)!=v for k,v in request.items())):
        return 'work_request_or_stage_changed'
    if status.get('mode')!=('preview' if preview else 'motion'):
        return 'wrong_execution_mode'
    if (status.get('navigation_finished') is not True or status.get('nav_state')!='IDLE' or
            status.get('base_stopped') is not True or status.get('velocity_permission') is not False or
            status.get('input_issue') not in ('','velocity_guard_not_ready')):
        return 'stop_handshake_not_confirmed'
    # Navigation readiness is for driving. During arm work the chassis must
    # still be stopped with permission closed and fresh zero-output feedback.
    if (guard.get('session_id')!=request['session_id'] or
            guard.get('fault') or guard.get('conflicts') or guard.get('motion_permitted') is not False or
            not all(number(guard.get(k)) and abs(guard[k])<=1e-9 for k in ('linear','angular'))):
        return 'guard_has_not_confirmed_stop'
    if not number(guard.get('lateral',0.)) or abs(guard.get('lateral',0.))>1e-9:
        return 'guard_has_not_confirmed_stop'
    expected='/corridor/preview_cmd_vel' if preview else '/controller/cmd_vel'
    if guard.get('output_topic')!=expected:
        return 'wrong_velocity_output'
    return ''


def validate_target(job,status,now,preview=False,max_age=5.):
    from .arm_provenance import validate_job
    validate_job(job)
    if (job.get('frame_id')!='sdk_base' or job.get('position_semantics')!='factory_input' or
            not vector(job.get('position_sdk_m'),3) or not vector(job.get('support_plane_sdk'),4)):
        raise ValueError('require_sdk_factory_target_and_support_plane')
    x,y,z=job['position_sdk_m']
    if not .05<=math.hypot(x,y)<=.30 or not .025<=z<=.35 or x<=0:
        raise ValueError('sdk_target_outside_initial_workspace')
    normal=job['support_plane_sdk'][:3]
    if abs(math.sqrt(sum(v*v for v in normal))-1)>.01 or normal[2]<.8:
        raise ValueError('invalid_support_plane')
    if (not fresh(job.get('capture_stamp'),now,max_age) or
            not number(status.get('work_started_stamp')) or
            job['capture_stamp']<status['work_started_stamp']):
        raise ValueError('capture_must_be_fresh_and_after_stop')
    if not preview and job.get('calibration_verified') is not True:
        raise ValueError('sdk_target_calibration_unverified')
    for name in ('calibration_ref','evidence_ref'):
        if not isinstance(job.get(name),str) or not job[name].strip():
            raise ValueError('missing_'+name)
    if not vector(job.get('capture_odom'),3) or not vector(status.get('odom_pose'),3):
        raise ValueError('missing_capture_odometry')
    a,b=job['capture_odom'],status['odom_pose']
    if math.hypot(a[0]-b[0],a[1]-b[1])>.005 or abs(math.atan2(math.sin(a[2]-b[2]),math.cos(a[2]-b[2])))>.01:
        raise ValueError('base_changed_since_capture')
    for name,low,high in (('pitch',45.,85.),('yaw_pulse',0,1000),
                          ('gripper_pulse',0,1000),('gripper_depth',0.,.04)):
        if not number(job.get(name)) or not low<=job[name]<=high:
            raise ValueError('invalid_'+name)


def verified_result(message,operation):
    if os.environ.get('LANDERPI_HEARTBEAT_FILE') or message.get('run_id'):
        try:
            from .run_access import run_result
            return run_result(message,operation)
        except (OSError,RuntimeError,ValueError,KeyError,ImportError):return False
    key='grasp_verified' if operation=='pickup' else 'place_verified'
    return (message.get(key) is True and message.get('simulated',False) is False and
            isinstance(message.get('evidence_ref'),str) and bool(message['evidence_ref'].strip()) and
            (operation!='pickup' or message.get('transport_safe') is True))


class WorkerLease:
    """A crash leaves a lock for inspection rather than silently repeating work."""
    def __init__(self,path):
        self.path=Path(path);self.path.parent.mkdir(parents=True,exist_ok=True)
        fd=os.open(self.path,os.O_CREAT|os.O_EXCL|os.O_WRONLY)
        with os.fdopen(fd,'w') as stream:
            stream.write(str(os.getpid()));stream.flush();os.fsync(stream.fileno())
        self.closed=False

    def close(self):
        if not self.closed:
            self.path.unlink();self.closed=True


class ArmHandoff:
    """Persist before motion; an uncertain request is never automatically retried."""
    def __init__(self,journal,preview=False,timeout=75.):
        self.journal=Path(journal)
        self.preview=preview
        if not number(timeout) or timeout<=0:raise ValueError('invalid_arm_timeout')
        self.timeout=timeout
        self.entries=[]
        if self.journal.exists():
            try:
                data=json.loads(self.journal.read_text(encoding='utf-8'))
                self.entries=data['entries']
                if data['version']!=1 or not isinstance(self.entries,list):raise ValueError()
                for entry in self.entries:
                    identity(entry['request'])
                    if entry.get('state') not in ('STARTED','DONE'):raise ValueError()
            except (OSError,ValueError,KeyError,TypeError) as exc:
                raise ValueError('invalid_arm_journal_do_not_reset') from exc
        self.current=None
        self.phase='IDLE'
        self.started=self.finished=None
        self.result=None

    def _save(self):
        self.journal.parent.mkdir(parents=True,exist_ok=True)
        temp=self.journal.with_suffix('.pending')
        with temp.open('w',encoding='utf-8') as stream:
            json.dump({'version':1,'entries':self.entries},stream,allow_nan=False)
            stream.flush();os.fsync(stream.fileno())
        os.replace(temp,self.journal)

    def accept(self,job,status,guard,now):
        req=identity(job)
        reason=interlock(status,guard,now,req,self.preview)
        if reason:raise ValueError(reason)
        for entry in self.entries:
            if entry['request']==req:
                raise ValueError('request_already_started_manual_recovery_required')
        if self.phase in ('RUNNING','AWAITING_VERIFICATION'):
            raise ValueError('arm_already_busy')
        validate_target(job,status,now,self.preview)
        self.current=deepcopy(job);self.started=now;self.result=None
        if self.preview:
            self.phase='PREVIEW'
            return {'preview':deepcopy(job)}
        self.entries.append({'request':req,'state':'STARTED'})
        self._save()  # Never execute if durable deduplication cannot be written.
        self.phase='RUNNING'
        return {'execute':deepcopy(job)}

    def _result(self,success,reason,**fields):
        self.result={**identity(self.current),'success':success,'reason':reason,**fields}
        self.phase='DONE' if success else 'FAILED'
        entry=next(e for e in self.entries if e['request']==identity(self.current))
        entry.update(state='DONE',result=self.result)
        self._save()
        return deepcopy(self.result)

    def execution_finished(self,completed,transport_safe=False,now=None,reason='arm_execution_failed'):
        if self.phase!='RUNNING':raise ValueError('no_running_arm_job')
        if completed is not True:return self._result(False,reason)
        if self.current['operation']=='pickup' and transport_safe is not True:
            return self._result(False,'arm_not_in_transport_envelope')
        self.finished=now
        self.phase='AWAITING_VERIFICATION'
        return None

    def verify(self,evidence,now):
        if self.preview or self.phase!='AWAITING_VERIFICATION':raise ValueError('no_verifiable_arm_work')
        if not number(now) or not 0<=now-self.started<=self.timeout:raise ValueError('arm_work_timeout')
        if (identity(evidence)!=identity(self.current) or not fresh(evidence.get('stamp'),now,.8) or
                not number(self.finished) or evidence['stamp']<self.finished or
                evidence.get('source') not in ('vision','operator') or
                not verified_result({**evidence,'transport_safe':True},self.current['operation'])):
            raise ValueError('invalid_or_stale_arm_verification')
        key='grasp_verified' if self.current['operation']=='pickup' else 'place_verified'
        return self._result(True,'verified_arm_work',**{key:True},transport_safe=True,
                            evidence_ref=evidence['evidence_ref'],verification_source=evidence['source'],
                            verification_stamp=evidence['stamp'],simulated=False)

    def check(self,status,guard,now):
        if self.phase not in ('RUNNING','AWAITING_VERIFICATION'):return None
        reason=interlock(status,guard,now,identity(self.current))
        if not reason:
            a,b=self.current['capture_odom'],status.get('odom_pose')
            if not vector(b,3) or math.hypot(a[0]-b[0],a[1]-b[1])>.005 or abs(math.atan2(math.sin(a[2]-b[2]),math.cos(a[2]-b[2])))>.01:
                reason='base_changed_during_arm_work'
        if not number(now) or not 0<=now-self.started<=self.timeout:reason='arm_work_timeout'
        return self._result(False,reason) if reason else None

    def fail(self,reason):
        if self.phase in ('RUNNING','AWAITING_VERIFICATION'):return self._result(False,reason)
        return None
