"""PC red hold/release adapter using the existing guarded robot executor."""
import json,time,uuid,shlex
from pathlib import Path
import cv2
import numpy as np
from arm_transfer import ROOT,HOST_ROOT,ROBOT_ROOT,connect,command_lock,capture,move,select_front_target,shell,ros_command
from robot_model import forward
from robot_clock import robot_time

def scan_markers(client,job,events):
    program='cd '+shlex.quote(ROBOT_ROOT)+' && '+shlex.join([
        'python3','-u','-m','robot.marker_sweep','--gate-file',job['gate_file']])
    text=shell(client,ros_command(program),events)
    result=json.loads(text.strip().splitlines()[-1])
    return dict(base_pose=job['status']['pose'],positions_sdk_m=result['positions_sdk_m'])


def execute_red(job,detector,config):
    req=job['request'];op=req['operation']
    policy=json.loads((ROOT/'config/red_cargo_policy.json').read_text())
    from run_context import current_run
    run=current_run(config,job)
    if run is None and not (config.get('red_hold_commissioned') is True and policy.get('physically_commissioned') is True):
        raise RuntimeError('red_loaded_path_not_physically_commissioned')
    base=json.loads((ROOT/'config/arm_transfer.json').read_text())
    run_id='red_'+op+'_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]
    result=dict(id=run_id,events=[],color='red',operation=op,motion_started=False,
                motion_completed=False,step='prepare',evidence_ref=str(ROOT/'logs'/(run_id+'.json')))
    client=None
    try:
        with command_lock():
            client=connect(base,config['robot_host'])
            result['robot_clock_offset_seconds']=client.robot_clock_offset_seconds
            with client.open_sftp() as sftp:
                for name in ('visual_green_trial.py','inspect_taught_clearance.py','transport_gate.py','red_cargo.py','run_heartbeat.py','control_ownership.py','marker_sweep.py'):
                    sftp.put(str(ROOT/'robot'/name),HOST_ROOT+'/robot/'+name)
                sftp.put(str(ROOT/'config/red_cargo_policy.json'),HOST_ROOT+'/config/red_cargo_policy.json')
            common=['--red-operation',op,'--gate-file',job['gate_file'],'--bias',*base['front_bias']]
            if op=='pickup':
                move(client,['--phase','observe','--observe-pulses',*policy['observe_pulses'],
                             '--bias',*base['front_bias'],'--gate-file',job['gate_file']],result['events'])
                result['step']='capture'
                folder=capture(client,run_id+'_before')
                image=cv2.imread(str(folder/'rgb.png'));depth=np.load(folder/'depth.npy')
                metadata=json.loads((folder/'metadata.json').read_text())
                detection=detector.predict(image,'red cube.')
                handeye=json.loads((ROOT/base['handeye']).read_text())['end_from_rgb_optical']
                result['step']='perception'
                target=select_front_target(image,depth,metadata,detection['detections'],handeye,'red',base['front_extra_descent_m'])
                result['perception']=target
                common+=['--green-top',*target['top_sdk_m'],'--pitch',target['pitch'],
                         '--grasp-inset',.011,'--extra-descent',base['front_extra_descent_m']]
                if not 0<=robot_time(client)-metadata['capture_unix']<=35:raise RuntimeError('red_frame_expired')
            if op=='dropoff':
                result['step']='marker_sweep'
                result['marker_survey']=scan_markers(client,job,result['events'])
            result['step']='plan'
            move(client,['--phase','plan',*common],result['events'])
            if op=='pickup' and not 0<=robot_time(client)-metadata['capture_unix']<=35:raise RuntimeError('red_plan_frame_expired')
            result['step']='full';result['motion_started']=True
            move(client,['--phase','full',*common],result['events'])
            result['motion_completed']=True
            result['step']='after_capture'
            result['after_capture']=str(capture(client,run_id+'_after'))
            return result
    except Exception as exc:
        result.update(error=str(exc),uncertain=True)
        exc.transfer_outcome=result
        raise
    finally:
        if client:client.close()
        (ROOT/'logs').mkdir(exist_ok=True)
        (ROOT/'logs'/(run_id+'.json')).write_text(json.dumps(result,indent=2),encoding='utf-8')

def verify_red(outcome,detector,operation):
    # A fresh image near the expected held/released block is required in
    # addition to contact readback; command completion is not evidence.
    from transport_backend import project
    folder=Path(outcome['after_capture']);meta=json.loads((folder/'metadata.json').read_text())
    if not meta.get('joint_bracket',{}).get('stable'):
        return dict(verified=False,reason='unstable_red_verification_frame')
    if not 0<=time.time()-outcome['robot_clock_offset_seconds']-meta['capture_unix']<=35:
        return dict(verified=False,reason='old_red_verification_frame')
    policy=json.loads((ROOT/'config/red_cargo_policy.json').read_text())
    expected=(forward(policy['factory_initial_pulses'])[:3,3] if operation=='pickup'
              else np.asarray(policy['front_release_sdk_m'])+[0,0,.015])
    projection=project(expected,meta)
    detections=detector.predict(cv2.imread(str(folder/'rgb.png')),'red cube.')['detections']
    observed=False
    if projection is not None:
        radius=min(100.,max(35.,float(meta['rgb_info']['k'][0])*.035/projection[1]))
        observed=any('red' in d['label'] and d['score']>=.3 and
            np.linalg.norm((np.asarray(d['box_xyxy'][:2])+d['box_xyxy'][2:])/2-projection[0])<=radius for d in detections)
    terminal='held_for_transport' if operation=='pickup' else 'red_released_and_observing'
    finished=any(e.get('event')==terminal for e in outcome['events'])
    evidence=dict(verified=bool(observed and finished),color='red',operation=operation,
        method='fresh_red_image_and_guarded_physical_terminal',image_stamp=meta['rgb_stamp'],
        detections=detections,metric_placement_accuracy_verified=False)
    p=folder/'red_verification.json';p.write_text(json.dumps(evidence,indent=2),encoding='utf-8')
    return {**evidence,'evidence_ref':str(p)}
