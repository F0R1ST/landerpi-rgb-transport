"""ROS adapter for the PC taught-transfer service. It never drives the base."""
import argparse
from copy import deepcopy
import json
import math
from pathlib import Path
import queue
import sys
import threading
import time
import urllib.request
import urllib.error

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from .arm_protocol import interlock
from .ros_common import LATCHED,json_message,run

class TransportBridge(Node):
    def __init__(self):
        super().__init__('corridor_taught_transport_bridge')
        root=Path(self.declare_parameter('arm_root','/home/ubuntu/shared/landerpi_open_vocab').value)
        sys.path.insert(0,str(root/'robot'))
        from transport_gate import identity,key
        self.identity,self.key=identity,key
        self.root=root;self.status={};self.guard={};self.marker={}
        self.active=None;self.origin=None;self.seen=set();self.completed=queue.Queue()
        self.reason='waiting_for_stopped_work_request';self.run_token=''
        self.results=self.create_publisher(String,'/corridor/work_result',10)
        self.info=self.create_publisher(String,'/corridor/arm_status',LATCHED)
        self.create_subscription(String,'/corridor/status',lambda m:self.receive('status',m),LATCHED)
        self.create_subscription(String,'/corridor/guard_status',lambda m:self.receive('guard',m),1)
        self.create_subscription(String,'/transport/marker_alignment',lambda m:self.receive('marker',m),10)
        self.create_timer(.1,self.tick)
        self.runtime=json.loads((root/'transport_runtime.json').read_text())
        if not self.runtime['url'].startswith('http://127.0.0.1:'):raise ValueError('require_loopback_service')
        self.preview=not self.runtime['motion_enabled']
        capabilities=self.http('/v1/capabilities')
        if capabilities.get('motion_enabled')!=self.runtime['motion_enabled']:
            raise ValueError('computer_service_mode_changed')
        self.gates=root/'runtime/gates';self.gates.mkdir(parents=True,exist_ok=True)

    def now(self):return self.get_clock().now().nanoseconds*1e-9
    def receive(self,name,msg):
        try:
            value=json.loads(msg.data)
            if isinstance(value,dict):setattr(self,name,value)
        except (ValueError,TypeError):pass

    def stopped(self,request):
        try:
            from .run_access import current_run
            run=current_run()
            if run and self.status.get('run_token')!=run['run_id']:return 'run_mismatch'
        except (OSError,RuntimeError,ValueError,KeyError) as exc:return 'stop_heartbeat_unavailable: '+str(exc)
        reason=interlock(self.status,self.guard,self.now(),request,self.preview)
        if reason:return reason
        pose=self.status.get('odom_pose')
        if not isinstance(pose,list) or len(pose)!=3:return 'missing_odometry'
        if self.origin is not None:
            if (math.hypot(pose[0]-self.origin[0],pose[1]-self.origin[1])>.005 or
                abs(math.atan2(math.sin(pose[2]-self.origin[2]),math.cos(pose[2]-self.origin[2])))>math.radians(2.)):
                return 'base_changed_during_transfer'
        return ''

    def gate(self,request,allowed):
        path=self.gates/(self.key(request)+'.json');temp=path.with_suffix('.pending')
        import os
        heartbeat=os.environ.get('LANDERPI_HEARTBEAT_FILE')
        extra=dict(heartbeat_file=heartbeat,run_id=os.environ.get('LANDERPI_RUN_ID')) if heartbeat else {}
        temp.write_text(json.dumps(dict(request=request,allowed=allowed,monotonic_stamp=time.monotonic(),**extra)))
        temp.replace(path)
        return str(path)

    def marker_ready(self,request):
        if request['operation']!='dropoff':return ''
        m=self.marker
        if (m.get('kind')!='color_marker' or m.get('aligned') is not True or
            any(m.get(k)!=request[k] for k in ('session_id','request_id','target_id','color')) or
            type(m.get('stamp')) not in (int,float) or not 0<=self.now()-m['stamp']<=.5):
            return 'waiting_for_current_marker_alignment'
        p=m.get('position_sdk_m')
        if (not isinstance(p,list) or len(p)!=3 or any(type(v) not in (int,float) or not math.isfinite(v) for v in p) or
            math.hypot(p[0]-.2052081,p[1]-.0106332)>m.get('placement_tolerance_m',.02)):return 'marker_not_aligned_to_release'
        return ''

    def http(self,path,data=None):
        content=None if data is None else json.dumps(data,allow_nan=False).encode()
        request=urllib.request.Request(self.runtime['url']+path,data=content,
            headers={'Authorization':'Bearer '+self.runtime['token'],'Content-Type':'application/json'})
        with urllib.request.urlopen(request,timeout=3) as response:return json.load(response)

    def worker(self,job):
        try:
            deadline=time.monotonic()+180
            row=None
            while time.monotonic()<deadline:
                try:
                    # A lost POST reply may already have started the action.
                    # Reuse its identity; the PC returns the same durable job.
                    row=(self.http('/v1/jobs',job) if row is None else
                         self.http('/v1/jobs/'+row['job_id']))
                except urllib.error.HTTPError:raise
                except (urllib.error.URLError,OSError):
                    time.sleep(.2)
                    continue
                if row['state'] not in ('QUEUED','RUNNING'):break
                time.sleep(.2)
            result=(row or {}).get('result') or dict(success=False,reason='computer_job_timeout')
            self.completed.put((job['request'],{**job['request'],**result}))
        except Exception as exc:
            self.completed.put((job['request'],dict(**job['request'],success=False,reason='computer_link_or_job_unknown: '+str(exc))))

    def tick(self):
        if self.active:
            reason=self.stopped(self.active)
            self.gate(self.active,not reason)
            if reason:self.reason=reason
        try:
            request,result=self.completed.get_nowait()
            if self.identity(result)!=request:raise ValueError('mismatched_computer_result')
            reason=self.stopped(request)
            if reason:result={**result,'success':False,'retryable':False,'reason':reason}
            self.gate(request,False)
            if not self.preview:self.results.publish(json_message(result))
            self.reason=result.get('reason','finished')
            self.active=self.origin=None
        except queue.Empty:pass
        except (ValueError,KeyError,TypeError) as exc:
            self.reason=str(exc)
            if self.active:
                self.gate(self.active,False)
                self.results.publish(json_message({**self.active,'success':False,'reason':self.reason}))
            self.active=self.origin=None
        if self.active is None:
            request=self.status.get('request')
            if isinstance(request,dict):
                try:
                    request=self.identity(request);job_id=self.key(request)
                    if job_id not in self.seen:
                        reason=self.stopped(request) or self.marker_ready(request)
                        if reason:self.reason=reason
                        else:
                            self.seen.add(job_id);self.active=request
                            self.origin=list(self.status['odom_pose'])
                            gate=self.gate(request,True)
                            job=dict(request=request,status=deepcopy(self.status),guard=deepcopy(self.guard),
                                     robot_now=self.now(),gate_file=gate,marker_alignment=deepcopy(self.marker))
                            self.reason='computer_transfer_running'
                            threading.Thread(target=self.worker,args=(job,),daemon=True).start()
                except (ValueError,TypeError,KeyError) as exc:self.reason=str(exc)
        self.info.publish(json_message(dict(stamp=self.now(),run_token=self.status.get('run_token',''),
            phase='RUNNING' if self.active else 'IDLE',backend='taught_rgbd_v1',reason=self.reason,
            motion_enabled=not self.preview,request=self.active)))

    def close(self):
        if self.active:self.gate(self.active,False)

if __name__=='__main__':run(TransportBridge)

