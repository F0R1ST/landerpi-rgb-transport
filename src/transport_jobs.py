"""Durable at-most-once work requests for the navigation/manipulation handoff."""
from copy import deepcopy
import json
import os
from pathlib import Path
import threading
from robot.transport_gate import identity,key
from integration.online_navigation.corridor.arm_protocol import interlock

ROBOT_ROOT='/home/ubuntu/shared/landerpi_open_vocab'

def gate_file(request):
    return ROBOT_ROOT+'/runtime/gates/'+key(request)+'.json'

class JobStore:
    def __init__(self,path,motion=False,run_validator=None):
        self.path=Path(path);self.motion=motion;self.lock=threading.RLock();self.run_validator=run_validator
        self.jobs=json.loads(self.path.read_text()) if self.path.exists() else {}
        for row in self.jobs.values():
            if row['state'] in ('QUEUED','RUNNING'):
                row['state']='RECOVERY_REQUIRED'
                row['result']={'success':False,'reason':'worker_restarted_with_unfinished_work'}
        self._save()

    def _save(self):
        self.path.parent.mkdir(parents=True,exist_ok=True)
        temp=self.path.with_suffix('.pending')
        with temp.open('w',encoding='utf-8') as f:
            json.dump(self.jobs,f,ensure_ascii=False,allow_nan=False);f.flush();os.fsync(f.fileno())
        os.replace(temp,self.path)

    def submit(self,job,now):
        request=identity(job['request']);job_id=key(request)
        with self.lock:
            if any(row['request']['session_id']==request['session_id'] and
                   row['request']['request_id']==request['request_id'] and row['request']!=request
                   for row in self.jobs.values()):raise ValueError('request_identity_conflict')
            if job_id in self.jobs:return deepcopy(self.jobs[job_id]),False
            reason=interlock(job['status'],job['guard'],now,request,preview=not self.motion)
            if reason:raise ValueError(reason)
            if job.get('gate_file')!=gate_file(request):raise ValueError('wrong_gate_file')
            if any(row['state'] in ('QUEUED','RUNNING','RECOVERY_REQUIRED') for row in self.jobs.values()):
                raise ValueError('unfinished_work_requires_completion_or_recovery')
            cargo={}
            for row in self.jobs.values():
                if row['state']!='DONE':continue
                old=row['request'];cargo.setdefault(old['session_id'],set())
                if old['operation']=='pickup':cargo[old['session_id']].add(old['color'])
                else:cargo[old['session_id']].discard(old['color'])
            if any(colors and session!=request['session_id'] for session,colors in cargo.items()):
                raise ValueError('previous_session_still_has_cargo')
            present=cargo.get(request['session_id'],set())
            if job['status'].get('mission_mode')=='three_color':
                if request['operation']=='pickup' and request['color']=='red' and present!={'green','blue'}:
                    raise ValueError('three_color_requires_both_storage_blocks_before_red')
                if request['operation']=='pickup' and request['color']!='red' and 'red' in present:
                    raise ValueError('three_color_red_already_held')
                if request['operation']=='dropoff' and request['color']!='red' and 'red' in present:
                    raise ValueError('three_color_red_must_be_delivered_first')
            if request['operation']=='pickup' and request['color'] in present:
                raise ValueError('cargo_color_already_loaded')
            if request['operation']=='dropoff' and request['color'] not in present:
                raise ValueError('cargo_color_not_loaded')
            row={'job_id':job_id,'request':request,'state':'QUEUED','result':None}
            self.jobs[job_id]=row;self._save()
            return deepcopy(row),True

    def get(self,job_id):
        with self.lock:return deepcopy(self.jobs[job_id])

    def started(self,job_id):
        with self.lock:
            row=self.jobs[job_id]
            if row['state']!='QUEUED':raise RuntimeError('job_not_queued')
            row['state']='RUNNING';self._save()

    def finish(self,job_id,result):
        with self.lock:
            row=self.jobs[job_id]
            if any(k in result and result[k]!=v for k,v in row['request'].items()):
                raise ValueError('mismatched_result_identity')
            if result.get('success') is True:
                run_ok=False
                if self.run_validator:
                    from robot.run_heartbeat import verified_run_result
                    run=self.run_validator()
                    run_ok=verified_run_result(result,row['request']['operation'],run['run_id'])
                if (result.get('simulated') is not False or not result.get('evidence_ref') or
                    (not run_ok and row['request']['operation']=='pickup' and
                     not (result.get('grasp_verified') is True and (result.get('transport_safe') is True or run_ok))) or
                    (not run_ok and row['request']['operation']=='dropoff' and result.get('place_verified') is not True)):
                    raise ValueError('unverified_success')
                if self.run_validator and not run_ok:raise ValueError('unverified_run_success')
                state='DONE'
            elif result.get('retryable') is True:
                state='RETRYABLE'
            elif result.get('motion_completed') or result.get('uncertain'):
                state='RECOVERY_REQUIRED'
            else:state='BLOCKED'
            row.update(state=state,result={**row['request'],**result});self._save()
            return deepcopy(row)

