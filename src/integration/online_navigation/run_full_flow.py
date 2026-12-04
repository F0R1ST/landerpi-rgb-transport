"""Online navigation with either placeholder work or the original system arm."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--preview',action='store_true')
    parser.add_argument('--heartbeat',help='PC stop heartbeat')
    parser.add_argument('--run-id')
    parser.add_argument('--config',default=str(Path(__file__).with_name('full_flow.json')))
    args=parser.parse_args()
    from corridor.flow import FlowDriver,validate_arm_flow
    from corridor.settings import Settings
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry,OccupancyGrid
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from corridor.ros_common import LATCHED,json_message,seconds,yaw

    root=Path(__file__).resolve().parent
    cfg_path=Path(args.config).resolve();cfg=json.loads(cfg_path.read_text())
    if cfg.get('mission_resume'):
        os.environ['LANDERPI_MISSION_RESUME']=json.dumps(cfg['mission_resume'])
    else:os.environ.pop('LANDERPI_MISSION_RESUME',None)
    nav_path=(cfg_path.parent/cfg['navigation_config']).resolve();nav=Settings.load(nav_path)
    run=None
    if args.heartbeat:
        if args.preview:raise ValueError('Preview does not use the real run heartbeat')
        os.environ['LANDERPI_HEARTBEAT_FILE']=str(Path(args.heartbeat).resolve())
        os.environ['LANDERPI_RUN_ID']=args.run_id or ''
        from corridor.run_access import current_run
        run=current_run()
    FlowDriver(cfg,'validation')
    validate_arm_flow(cfg,nav)
    arm_path=(cfg_path.parent/cfg['arm_config']).resolve() if cfg.get('arm_config') else None
    taught_backend=cfg.get('arm_backend')=='taught_rgbd_v1'
    arm_enabled=bool(arm_path or taught_backend)
    if taught_backend:
        if not args.preview and cfg.get('field_commissioned') is not True and run is None:
            raise RuntimeError('Three-color field transport has not been commissioned; use preview')
        runtime=json.loads(Path('/home/ubuntu/shared/landerpi_open_vocab/transport_runtime.json').read_text())
        if runtime['motion_enabled']!= (not args.preview):raise RuntimeError('Computer service execution mode mismatch')
        if run and runtime.get('run_id')!=run['run_id']:raise RuntimeError('Computer run identity mismatch')
    if arm_path:
        from run_arm_check import inspection
        arm_ready=inspection(arm_path)
        if not arm_ready['ready']:raise RuntimeError('Factory arm preflight failed: '+json.dumps(arm_ready))
    if cfg['arrival_source']=='distance_placeholder' and cfg['dropoff_stop_progress_m']>=nav.length-(nav.robot_length/2 if nav.robot_length else nav.robot_radius)-nav.clearance_margin:
        raise ValueError('Dropoff stop position must leave body clearance before corridor end')
    out=root/'validation'/'full_flow'/time.strftime('%Y%m%d_%H%M%S')
    out.mkdir(parents=True,exist_ok=True)
    (out/'flow_config.json').write_text(json.dumps(cfg,indent=2))
    token=run['run_id'] if run else 'full_'+uuid.uuid4().hex
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node('corridor_full_flow_runner')
    state={'status':{},'at':0.,'odom':None,'map':None,'last_command':None,'arm':{},'arm_at':0.}
    def receive(msg):
        value=json.loads(msg.data)
        if value.get('run_token')==token and value.get('mode')==('preview' if args.preview else 'motion'):
            state.update(status=value,at=time.monotonic())
    node.create_subscription(String,'/corridor/status',receive,LATCHED)
    def arm_status(msg):
        value=json.loads(msg.data)
        if value.get('run_token')==token:state.update(arm=value,arm_at=time.monotonic())
    if arm_enabled:node.create_subscription(String,'/corridor/arm_status',arm_status,LATCHED)
    node.create_subscription(Odometry,'/odom',lambda m:state.update(odom=m),qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid,'/map',lambda m:state.update(map=m),LATCHED)
    node.create_subscription(Twist,'/corridor/preview_cmd_vel' if args.preview else '/controller/cmd_vel',
                             lambda m:state.update(last_command=(m.linear.x,m.linear.y,m.angular.z)),10)
    arrival=node.create_publisher(String,'/corridor/test_arrival',10)
    result=node.create_publisher(String,'/corridor/work_result',10)
    start=node.create_client(Trigger,'/corridor/start');abort=node.create_client(Trigger,'/corridor/abort')
    interrupted=False
    def interrupt(signum,frame):
        nonlocal interrupted
        interrupted=True
    signal.signal(signal.SIGINT,interrupt);signal.signal(signal.SIGTERM,interrupt)
    child=None;arm_child=None;started=None;future=None;ack=False;driver=None;auxiliary=[]
    report={'passed':False,'motion_enabled':not args.preview,'work_mode':cfg['work_mode'],
            'arrival_source':cfg['arrival_source'],'arm_bridge_enabled':arm_enabled,'events':[]}
    if run:report.update(execution_mode='real_run',run_id=run['run_id'],physically_commissioned=False)
    trace=(out/'trace.jsonl').open('w')
    try:
        if taught_backend and cfg.get('vision_backend')=='rgbd_color_v1':
            arm_root=Path('/home/ubuntu/shared/landerpi_open_vocab')
            for module in ('robot.mission_vision_node','robot.cargo_monitor_node'):
                log=(out/(module.rsplit('.',1)[-1]+'.log')).open('w')
                try:proc=subprocess.Popen(['python3','-m',module],cwd=arm_root,
                    stdout=log,stderr=subprocess.STDOUT,start_new_session=True,stdin=subprocess.DEVNULL)
                finally:log.close()
                auxiliary.append(proc)
        if arm_enabled:
            arm_cmd=(['python3','-m','corridor.transport_bridge'] if taught_backend else
                     ['python3','-m','corridor.arm_node','--config',str(arm_path),'--run-token',token])
            if args.preview and not taught_backend:arm_cmd.append('--preview')
            with (out/'arm.log').open('w') as log:
                arm_child=subprocess.Popen(arm_cmd,cwd=root,stdout=log,stderr=subprocess.STDOUT,
                    start_new_session=True,stdin=subprocess.DEVNULL)
        cmd=['python3',str(root/'run_corridor.py'),'--config',str(nav_path),'--run-token',token]
        cmd+=['--mission-mode',cfg.get('mission_mode','single')]
        if not args.preview:cmd.append('--enable-motion')
        if cfg['arrival_source']=='distance_placeholder':cmd.append('--allow-test-arrivals')
        with (out/'stack.log').open('w') as log:
            child=subprocess.Popen(cmd,cwd=root,stdout=log,stderr=subprocess.STDOUT,
                                   start_new_session=True,stdin=subprocess.DEVNULL)
        if cfg['arrival_source']=='external':
            if taught_backend:
                print('THREE COLOR: stored green/blue -> red held last -> red marker first -> remaining markers',flush=True)
            elif arm_path:
                print('FULL ARM: visual block -> stopped -> system pick + verified grasp -> matching target -> stopped -> system place + verified release',flush=True)
            else:
                print('FULL FLOW: visual block -> stop within %.2fm -> pause %.1fs -> matching target -> stop within %.2fm -> pause %.1fs' %
                      (nav.pickup_distance,cfg['pickup_pause_seconds'],nav.dropoff_distance,cfg['dropoff_pause_seconds']),flush=True)
            print('Forward search -> detect -> stop -> slow approach; lateral box detours, fixed heading.' if nav.straight_visual else
                  'Waiting for RGB-D observer targets.' if cfg.get('vision_backend')=='rgbd_color_v1' else
                  'Waiting for external target observations; no image detector is included.',flush=True)
        else:
            print('DISTANCE PLACEHOLDER TEST: %.2fm / %.2fm' %
                  (cfg['pickup_stop_progress_m'],cfg['dropoff_stop_progress_m']),flush=True)
        print('Arrival source: '+cfg['arrival_source']+'; arm work: '+cfg['work_mode'],flush=True)
        deadline=time.monotonic()+50;last_state=None;last_update=0.
        while not interrupted:
            if run:current_run()
            rclpy.spin_once(node,timeout_sec=.02);now=time.monotonic();s=state['status']
            if child.poll() is not None:raise RuntimeError('Navigation stack exited')
            if arm_child and arm_child.poll() is not None:raise RuntimeError('Arm bridge exited; inspect arm.log')
            if any(p.poll() is not None for p in auxiliary):raise RuntimeError('Vision/cargo observer exited; inspect observer logs')
            if started is None and now>deadline:raise RuntimeError('Startup timeout: '+str(s))
            if (future is None and s.get('state')=='IDLE' and s.get('nav_ready') and
                    not s.get('input_issue') and start.service_is_ready() and state['odom']):
                if arm_enabled and now-state['arm_at']>.8:continue
                started=now
                driver=FlowDriver(cfg,s['session_id'])
                future=start.call_async(Trigger.Request())
            if future is not None and future.done() and not ack:
                answer=future.result()
                if not answer.success:raise RuntimeError('Start rejected: '+answer.message)
                ack=True
            if started is None:continue
            if not ack and now-started>3:raise RuntimeError('Start response timed out')
            if cfg['run_timeout_seconds'] and now-started>cfg['run_timeout_seconds']:raise RuntimeError('Full flow timeout')
            if s.get('state') in ('FAULT','ABORTED'):raise RuntimeError('Mission stopped: '+str(s))
            progress=s.get('progress_m')
            if isinstance(progress,(float,int)) and progress>nav.length-nav.robot_length/2:
                raise RuntimeError('End of configured corridor reached')
            if s.get('state')!=last_state:
                event={'state':s.get('state'),'progress_m':progress,'elapsed':now-started}
                report['events'].append(event);print(json.dumps(event),flush=True);last_state=s.get('state')
            if now-last_update>.1:
                trace.write(json.dumps(s)+'\n');trace.flush();last_update=now
                actions=driver.update(s,now)
                if 'arrival' in actions:
                    arrival.publish(json_message({**actions['arrival'],'run_token':token}))
                if 'result' in actions:
                    result.publish(json_message(actions['result']))
                    print('PLACEHOLDER FINISHED (no arm movement): '+actions['result']['operation'],flush=True)
            if s.get('state')=='COMPLETE':
                report['passed']=True
                break
        else:
            report['error']='operator_interrupted'
    except Exception as exc:
        report['error']=str(exc)
    finally:
        from corridor.process_cleanup import shutdown_group
        report['final_mission_status']=state['status']
        stop_pub=node.create_publisher(Twist,'/controller/cmd_vel',1) if started is not None and not args.preview else None
        def request_stop():
            if started is not None and state['status'].get('state')!='COMPLETE' and abort.service_is_ready():
                abort.call_async(Trigger.Request())
            until=time.monotonic()+1
            while time.monotonic()<until:
                if stop_pub:stop_pub.publish(Twist())
                rclpy.spin_once(node,timeout_sec=.02)
        report['cleanup']=shutdown_group([*auxiliary,arm_child,child],request_stop)
        until=time.monotonic()+.5
        while time.monotonic()<until:
            if stop_pub:stop_pub.publish(Twist())
            rclpy.spin_once(node,timeout_sec=.02)
        report.update(stack_exit=child.returncode if child else None,last_command=state['last_command'],
                      arm_exit=arm_child.returncode if arm_child else None,last_arm_status=state['arm'])
        if state['last_command']!=(0.,0.,0.):report['passed']=False
        m=state['map']
        if m:
            (out/'map.json').write_text(json.dumps({'width':m.info.width,'height':m.info.height,
                'resolution':m.info.resolution,'origin':[m.info.origin.position.x,m.info.origin.position.y],
                'origin_yaw':yaw(m.info.origin.orientation),'data':list(m.data)}))
        trace.close();(out/'report.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report,indent=2),flush=True);print('RESULT_PATH='+str(out),flush=True)
        node.destroy_node();rclpy.shutdown()
    return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
