"""ROS wiring for original factory pick/place, with explicit result verification."""
import argparse
import json
import math
import os
from pathlib import Path
import queue
import threading
import time
import uuid

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .arm_factory import probe_factory
from .arm_hardware import FactoryHardware
from .arm_protocol import ArmHandoff,WorkerLease,identity,interlock,vector
from .ros_common import LATCHED,json_message


class ArmNode(Node):
    def __init__(self,config,preview=False,run_token=''):
        super().__init__('corridor_arm_bridge')
        self.config_path=Path(config).resolve()
        self.cfg=json.loads(self.config_path.read_text(encoding='utf-8'))
        self.motion_policy=None
        if self.cfg.get('motion_policy'):
            from .arm_motion import MotionPolicy
            policy_path=self.config_path.parent/self.cfg['motion_policy']
            self.motion_policy=MotionPolicy.from_dict(json.loads(policy_path.read_text(encoding='utf-8')))
        if not preview and os.environ.get('ROS_DOMAIN_ID','0')!='0':
            raise ValueError('Physical arm execution requires ROS domain 0')
        self.factory_info=probe_factory(self.cfg['factory_path'])
        journal=self.config_path.parent/self.cfg['journal']
        self.lease=WorkerLease(self.config_path.parent/'validation/arm_jobs/worker.lock')
        try:self.core=ArmHandoff(journal,preview,self.cfg['work_timeout_seconds'])
        except BaseException:self.lease.close();raise
        self.preview,self.run_token=preview,run_token
        self.status={};self.guard={};self.request={}
        self.reason='waiting_for_stopped_navigation_and_fresh_sdk_target'
        self.worker=None;self.cancel=threading.Event();self.closing=False
        self.completed=queue.Queue();self.last_result_at=0.;self.plan=None
        self.verifications=queue.Queue();self.work_deadline=0.
        self.results=self.create_publisher(String,'/corridor/work_result',10)
        self.arm_status=self.create_publisher(String,'/corridor/arm_status',LATCHED)
        self.create_subscription(String,'/corridor/status',self.on_status,LATCHED)
        self.create_subscription(String,'/corridor/guard_status',self.on_guard,1)
        self.create_subscription(String,'/corridor/work_request',self.on_request,LATCHED)
        self.create_subscription(String,'/corridor/arm_target',self.on_target,10)
        self.create_subscription(String,'/corridor/arm_verification',self.on_verification,10)
        self.create_timer(.05,self.tick)
        self.get_logger().info('Factory arm bridge ready; '+('PREVIEW, no servo output' if preview else 'verified work results required'))

    def now(self):return self.get_clock().now().nanoseconds*1e-9

    def on_status(self,msg):
        try:
            value=json.loads(msg.data)
            if isinstance(value,dict) and (not self.run_token or value.get('run_token')==self.run_token):self.status=value
        except (ValueError,TypeError):pass

    def on_guard(self,msg):
        try:
            value=json.loads(msg.data)
            if isinstance(value,dict):self.guard=value
        except (ValueError,TypeError):pass

    def on_request(self,msg):
        try:self.request=identity(json.loads(msg.data))
        except (ValueError,TypeError):pass

    def on_target(self,msg):
        try:
            if len(msg.data)>65536:raise ValueError('arm_target_too_large')
            if self.worker is not None and self.worker.is_alive():raise ValueError('arm_worker_busy')
            job=json.loads(msg.data)
            if identity(job)!=self.request:raise ValueError('wait_for_matching_work_request')
            action=self.core.accept(job,self.status,self.guard,self.now())
            self.reason='planning_factory_'+job['operation'];self.cancel.clear()
            self.work_deadline=time.monotonic()+self.cfg['work_timeout_seconds']
            self.worker=threading.Thread(target=self.work,args=(action.get('execute',action.get('preview')),),daemon=True)
            self.worker.start()
        except (ValueError,TypeError,KeyError) as exc:
            self.reason=str(exc)
            self.get_logger().warning('Arm target rejected: '+self.reason)

    def check_work(self,job,deadline):
        if self.closing or self.cancel.is_set() or time.monotonic()>deadline:
            raise RuntimeError('arm_canceled_or_timed_out')
        status,guard=self.status,self.guard
        reason=interlock(status,guard,self.now(),identity(job),self.preview)
        if reason:raise RuntimeError(reason)
        pose=status.get('odom_pose');old=job['capture_odom']
        if (not vector(pose,3) or math.hypot(old[0]-pose[0],old[1]-pose[1])>.005 or
                abs(math.atan2(math.sin(old[2]-pose[2]),math.cos(old[2]-pose[2])))>.01):
            raise RuntimeError('base_moved_during_arm_work')
        if self.get_node_names().count(self.get_name())>1:raise RuntimeError('duplicate_arm_bridge')
        if not self.preview:
            others=[p for p in self.get_publishers_info_by_topic('/servo_controller')
                    if p.node_name!=self.get_name() or p.node_namespace!=self.get_namespace()]
            if others:raise RuntimeError('competing_servo_publisher')

    def work(self,job):
        hardware=None
        try:
            deadline=self.work_deadline
            check=lambda:self.check_work(job,deadline)
            check();hardware=FactoryHardware(self,self.cfg['factory_path'],self.preview,check)
            hardware.motion_policy=getattr(self,'motion_policy',None)
            outcome=hardware.run(job)
            log=self.config_path.parent/'validation/arm_jobs'/('plan_'+uuid.uuid4().hex+'.json')
            log.write_text(json.dumps({'job':job,'outcome':outcome,'factory':self.factory_info},indent=2),encoding='utf-8')
            self.completed.put(outcome)
            if (not self.preview and outcome.get('execution_completed') is True and
                    (job['operation']=='dropoff' or outcome.get('transport_safe') is True)):
                while not self.cancel.is_set() and self.core.phase in ('RUNNING','AWAITING_VERIFICATION'):
                    check()
                    hardware.confirmation_snapshot(job,outcome['plan'])
                    try:evidence=self.verifications.get_nowait()
                    except queue.Empty:evidence=None
                    if evidence is not None:
                        # Re-read after the confirmation arrived, not from an earlier sample.
                        feedback=hardware.confirmation_snapshot(job,outcome['plan'])
                        check()
                        self.completed.put({'verification':evidence,'feedback_stamp':self.now(),**feedback})
                    hardware.wait(.05)
        except Exception as exc:
            failure={'execution_completed':False,'error':str(exc)}
            if hardware is not None and hasattr(hardware,'last_motion_report'):
                failure['motion_search']=hardware.last_motion_report
                log=self.config_path.parent/'validation/arm_jobs'/('rejected_'+uuid.uuid4().hex+'.json')
                try:log.write_text(json.dumps(failure,indent=2),encoding='utf-8')
                except OSError as log_error:failure['logging_error']=str(log_error)
            self.completed.put(failure)
        finally:
            if hardware is not None:hardware.close()

    def publish_result(self,result):
        if result:self.results.publish(json_message(result))

    def on_verification(self,msg):
        try:
            failure=self.core.check(self.status,self.guard,self.now())
            if failure:self.cancel.set();self.publish_result(failure);return
            if self.preview or self.core.phase!='AWAITING_VERIFICATION':raise ValueError('no_verifiable_arm_work')
            self.check_work(self.core.current,self.work_deadline)
            self.verifications.put(json.loads(msg.data))
        except RuntimeError as exc:
            self.cancel.set();self.reason=str(exc);self.publish_result(self.core.fail(self.reason))
        except (ValueError,TypeError,KeyError) as exc:
            self.reason=str(exc)

    def tick(self):
        failure=self.core.check(self.status,self.guard,self.now())
        if failure:self.cancel.set();self.reason=failure['reason'];self.publish_result(failure)
        try:outcome=self.completed.get_nowait()
        except queue.Empty:outcome=None
        if outcome is not None:
            if 'plan' in outcome:self.plan=outcome['plan']
            if self.preview:
                self.reason='preview_plan_ready_no_motion_no_success' if outcome.get('preview') else outcome.get('error','preview_failed')
            elif 'verification' in outcome and self.core.phase=='AWAITING_VERIFICATION':
                from .arm_protocol import fresh
                try:
                    self.check_work(self.core.current,self.work_deadline)
                    if not fresh(outcome.get('feedback_stamp'),self.now(),.2) or outcome.get('transport_safe') is not True:
                        raise RuntimeError('stale_or_unsafe_confirmation_feedback')
                    result=self.core.verify(outcome['verification'],self.now())
                    self.reason=result['reason'];self.publish_result(result)
                except (RuntimeError,ValueError,TypeError,KeyError) as exc:
                    self.reason=str(exc)
                    if isinstance(exc,RuntimeError):self.cancel.set();self.publish_result(self.core.fail(self.reason))
            elif outcome.get('error') and self.core.phase=='AWAITING_VERIFICATION':
                self.cancel.set();self.reason=outcome['error'];self.publish_result(self.core.fail(self.reason))
            elif self.core.phase=='RUNNING':
                result=self.core.execution_finished(outcome.get('execution_completed') is True,
                    outcome.get('transport_safe') is True,self.now(),outcome.get('error','arm_execution_failed'))
                self.publish_result(result)
                self.reason=result['reason'] if result else 'awaiting_fresh_grasp_or_place_verification'
        now=time.monotonic()
        if self.core.result and now-self.last_result_at>.5:
            req=self.status.get('request')
            if isinstance(req,dict) and all(req.get(k)==v for k,v in identity(self.core.result).items()):
                self.publish_result(self.core.result)
            self.last_result_at=now
        self.arm_status.publish(json_message({'stamp':self.now(),'phase':self.core.phase,'preview':self.preview,
            'run_token':self.run_token,
            'reason':self.reason,'request':identity(self.core.current) if self.core.current else None,
            'factory':self.factory_info,'command_count':len(self.plan['commands']) if self.plan else 0,
            'result':self.core.result}))

    def close(self):
        self.closing=True;self.cancel.set()
        if self.worker is not None:self.worker.join(timeout=5)
        if self.worker is None or not self.worker.is_alive():self.lease.close()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',required=True);parser.add_argument('--preview',action='store_true')
    parser.add_argument('--run-token',default='')
    args,ros_args=parser.parse_known_args()
    rclpy.init(args=ros_args);node=None
    try:
        node=ArmNode(args.config,args.preview,args.run_token);rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
