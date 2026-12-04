"""Taught pickup and visual return-pickup routines for LanderPi."""
import argparse
import contextlib
from datetime import datetime
import getpass
import json
import os
from pathlib import Path
import shlex
import sys
import time
import uuid
from robot_clock import calibrate_client,robot_time

import cv2
import numpy as np
from scipy.optimize import least_squares
from robot.geometry import localize, quaternion_rotation
from robot_model import forward

ROOT=Path(__file__).resolve().parent
HOST_ROOT='/home/pi/docker/tmp/landerpi_open_vocab'
ROBOT_ROOT='/home/ubuntu/shared/landerpi_open_vocab'
LOW=np.array([375,125,0,42])
HIGH=np.array([625,875,1000,958])

def load_taught_point(cfg,point_id=None):
    registry=json.loads((ROOT/'config/taught_points.json').read_text(encoding='utf-8'))
    key=str(point_id or registry['default'])
    if key not in registry['points']:
        raise ValueError('示教点 '+key+' 尚未记录。')
    point=registry['points'][key]
    pulses=point['joint_pulses'];bias=point['bias']
    if (len(pulses)!=5 or len(bias)!=5 or
            any(not isinstance(v,int) for v in pulses+bias) or
            np.any(np.array(pulses[:4])<LOW) or np.any(np.array(pulses[:4])>HIGH) or
            not 480<=pulses[4]<=520 or max(map(abs,bias))>32):
        raise ValueError('示教点数据超出当前试抓接口范围。')
    color=point.get('color','green')
    if color not in ('green','blue','red'):raise ValueError('尚未支持此颜色的前景提取。')
    result=dict(cfg,taught_joint_pulses=list(pulses),taught_bias=list(bias),
                color=color,prompt=point.get('prompt',color+' cube.'),
                observe_joint_pulses=point.get('observe_joint_pulses',[604,512,191,133,500]))
    return key,result

def extra_descent(cfg):
    value=float(cfg.get('front_extra_descent_m',0.))
    if not np.isfinite(value) or not 0<=value<=.010:
        raise ValueError('额外下降量必须在 0–1 厘米之间。')
    return value

def choose_pitch(top,pitches=(55.,50.,45.),extra_descent_m=0.):
    """Check approach, contact and lift reachability before sending any motion."""
    for pitch in pitches:
        seed=np.array([500.,300.,270.,310.])
        valid=True
        for dz in (.035,-.011-extra_descent_m,.039):
            target=np.asarray(top)+[0,0,dz]
            def error(x):
                angle=np.deg2rad(-180-.24*sum(x[1:]-500))
                return np.r_[forward([*x,500])[:3,3]-target,
                             .06*(angle-np.deg2rad(pitch-90))]
            sol=least_squares(error,seed,bounds=(LOW,HIGH))
            seed=sol.x
            if (np.linalg.norm(error(np.rint(seed)))>.0025 or
                    np.minimum(seed-LOW,HIGH-seed).min()<8):
                valid=False
                break
        if valid:return pitch
    raise RuntimeError('色块超出当前机械臂可达范围；没有发送抓取指令。')

def select_front_target(bgr,depth,metadata,detections,handeye,color='green',extra_descent_m=0.):
    """No valid foreground depth -> no target, never a default pickup point."""
    if not metadata.get('joint_bracket',{}).get('stable'):
        raise RuntimeError('拍照时关节不稳定，不能使用这张图进行抓取。')
    fk=metadata['sdk_fk']
    transform=np.eye(4)
    transform[:3,:3]=quaternion_rotation(fk['quaternion_xyzw'])
    transform[:3,3]=fk['xyz']
    transform=transform@np.asarray(handeye)
    candidates=[]
    rejected=[]
    for detection in detections:
        if color not in detection.get('label','').lower() or detection.get('score',0)<.3:
            continue
        obs=localize(bgr,depth,metadata,detection)
        if not obs['localization_valid']:
            rejected.append(obs.get('reason','invalid depth'))
            continue
        top=(transform@np.r_[obs['point_camera_m'],1])[:3]
        if not (.15<=top[0]<=.25 and abs(top[1])<=.09 and .025<=top[2]<=.080):
            rejected.append('检测到的物体不在前方抓取区域')
            continue
        try:pitch=choose_pitch(top,extra_descent_m=extra_descent_m)
        except RuntimeError as exc:
            rejected.append(str(exc));continue
        candidates.append(dict(top_sdk_m=top.tolist(),pitch=pitch,observation=obs,
                               source='live_rgbd_detection'))
    if not candidates:
        raise RuntimeError('没有找到可抓取的前方目标色块；不会退回固定前方坐标。'+
                           (' 原因：'+'; '.join(rejected) if rejected else ''))
    candidates.sort(key=lambda c:c['observation']['score'],reverse=True)
    return candidates[0]

@contextlib.contextmanager
def command_lock():
    path=ROOT/'logs'/'arm_transfer.lock'
    path.parent.mkdir(exist_ok=True)
    f=path.open('a+b')
    f.seek(0);f.write(b'0');f.flush();f.seek(0)
    import msvcrt
    try:msvcrt.locking(f.fileno(),msvcrt.LK_NBLCK,1)
    except OSError:
        f.close()
        raise RuntimeError('另一个抓放指令正在运行，请等待它结束。')
    try:yield
    finally:
        f.seek(0);msvcrt.locking(f.fileno(),msvcrt.LK_UNLCK,1);f.close()

def connect(cfg,host):
    import paramiko
    client=paramiko.SSHClient()
    host = host or os.environ.get('LANDERPI_HOST') or cfg.get('host')
    username = os.environ.get('LANDERPI_USER') or cfg.get('username')
    if not host or not username:
        raise ValueError('Set LANDERPI_HOST and LANDERPI_USER or specify host and username in config/arm_transfer.json')
    client.load_system_host_keys()
    known_hosts = os.environ.get('LANDERPI_KNOWN_HOSTS')
    if known_hosts:
        client.load_host_keys(known_hosts)
    password = os.environ.get('LANDERPI_PASSWORD') or getpass.getpass('Robot SSH password: ')
    client.connect(host, username=username, password=password,
                   timeout=8, look_for_keys=False, allow_agent=False)
    try:calibrate_client(client)
    except Exception:
        client.close();raise
    return client

def shell(client,command,events=None,timeout=125):
    _,out,err=client.exec_command(command,timeout=timeout)
    lines=[]
    for line in iter(out.readline,''):
        lines.append(line)
        if events is not None:
            try:item=json.loads(line)
            except ValueError:continue
            events.append(item)
            text={'plan':'路径检查通过。','closed':'夹爪闭合，开始搬运。',
                  'lift':'已抬升。','transfer':'已到放置点上方。',
                  'release_confirmed':'已松爪。',
                  'released_and_observing':'抓放动作完成，夹爪已张开。'}
            if item.get('event') in text:print(text[item['event']],flush=True)
    diagnostics=err.read().decode(errors='replace')
    status=out.channel.recv_exit_status()
    if status:raise RuntimeError('小车程序已停止：'+diagnostics.strip()+''.join(lines)[-2000:])
    return ''.join(lines)

def ros_command(program):
    command=('source /opt/ros/humble/setup.bash; '
             'source /home/ubuntu/ros2_ws/install/setup.bash; '
             'export MACHINE_TYPE=LanderPi_Mecanum '
             'PYTHONPATH='+ROBOT_ROOT+'/robot:$PYTHONPATH; '+program)
    container = os.environ.get('LANDERPI_CONTAINER', 'MentorPi')
    container_user = os.environ.get('LANDERPI_CONTAINER_USER', 'ubuntu')
    return shlex.join(['docker', 'exec', '--user', container_user, container, 'bash', '-lc', command])

def deploy(client):
    with client.open_sftp() as sftp:
        for name in ['visual_green_trial.py','inspect_taught_clearance.py','transport_gate.py','run_heartbeat.py','control_ownership.py']:
            sftp.put(str(ROOT/'robot'/name),HOST_ROOT+'/robot/'+name)

def capture(client,name):
    folder=_capture_once(client,name)
    metadata=json.loads((folder/'metadata.json').read_text(encoding='utf-8'))
    if metadata.get('joint_bracket',{}).get('reason')=='Physical feedback unavailable':
        print('本次姿态反馈未读全，重新采集一次图像。',flush=True)
        return _capture_once(client,name+'_feedback_retry')
    return folder

def _capture_once(client,name):
    target=ROBOT_ROOT+'/captures/'+name
    shell(client,ros_command(shlex.join(['python3',ROBOT_ROOT+'/robot/capture_rgbd.py',
                                        '--output',target])))
    folder=ROOT/'captures'/name;folder.mkdir(parents=True,exist_ok=False)
    with client.open_sftp() as sftp:
        for name in ['rgb.png','depth.npy','metadata.json']:
            sftp.get(HOST_ROOT+'/captures/'+folder.name+'/'+name,str(folder/name))
    return folder

def move(client,args,events):
    program=shlex.join(['timeout','--signal=INT','80s','python3','-u',
                       ROBOT_ROOT+'/robot/visual_green_trial.py',*map(str,args)])
    return shell(client,ros_command(program),events)

def run(args,detector=None):
    cfg=json.loads((ROOT/'config/arm_transfer.json').read_text(encoding='utf-8'))
    point_id,cfg=load_taught_point(cfg,getattr(args,'point',None))
    descent=extra_descent(cfg)
    run_id='transfer_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]
    result={'id':run_id,'direction':args.direction,'point_id':point_id,'color':cfg['color'],'events':[],'physical_grasp_verified':False,
            'motion_started':False,'motion_completed':False,'step':'prepare'}
    log=ROOT/'logs'/(run_id+'.json')
    result['evidence_ref']=str(log)
    client=None
    try:
        with command_lock():
            client=connect(cfg,args.host or cfg['host'])
            deploy(client)
            common=['--taught-pulses',*cfg['taught_joint_pulses'],
                    '--observe-pulses',*cfg['observe_joint_pulses']]
            gate=getattr(args,'gate_file',None)
            if gate:common+=['--gate-file',gate]
            if args.direction=='to-front':
                command=['--destination','front','--pickup-pulses',*cfg['taught_joint_pulses'],
                         '--bias',*cfg['taught_bias'],
                         '--destination-bias',*cfg['front_bias'],*common]
                result['pickup_source']='fixed_taught_joint_pose'
            else:
                name={'green':'绿块','blue':'蓝块','red':'红块'}[cfg['color']]
                print('加载'+name+'识别模型……',flush=True)
                from detector import Detector
                if detector is None:detector=Detector()
                if not args.plan:
                    print('调整相机观察前方……',flush=True)
                    observation=['--phase','observe','--bias',*cfg['taught_bias'],
                                 '--observe-pulses',*cfg['observe_joint_pulses']]
                    if gate:observation+=['--gate-file',gate]
                    move(client,observation,result['events'])
                print('采集当前图像并识别'+name+'……',flush=True)
                result['step']='capture'
                folder=capture(client,run_id+'_before')
                image=cv2.imread(str(folder/'rgb.png'))
                depth=np.load(folder/'depth.npy')
                metadata=json.loads((folder/'metadata.json').read_text())
                detected=detector.predict(image,cfg['prompt'])
                (folder/'detections.json').write_text(json.dumps(detected,indent=2),encoding='utf-8')
                handeye=json.loads((ROOT/cfg['handeye']).read_text())['end_from_rgb_optical']
                result['step']='perception'
                target=select_front_target(image,depth,metadata,detected['detections'],handeye,cfg['color'],descent)
                if abs(robot_time(client)-metadata['capture_unix'])>35:
                    raise RuntimeError('当前图像已超过 35 秒，请重新运行识别；没有发送抓取指令。')
                result['perception']=target
                print('已确认当前'+name+'的位置。',flush=True)
                command=['--destination','taught','--green-top',*target['top_sdk_m'],
                         '--pitch',target['pitch'],'--bias',*cfg['front_bias'],
                         '--destination-bias',*cfg['taught_bias'],'--grasp-inset',.011,
                         '--extra-descent',descent,*common]
                if not args.plan:
                    result['step']='plan'
                    accepted=False
                    result['planner_rejections']=[]
                    for pitch in dict.fromkeys([target['pitch'],50.,45.,55.]):
                        try:choose_pitch(target['top_sdk_m'],(pitch,),descent)
                        except RuntimeError:continue
                        trial=list(command);trial[trial.index('--pitch')+1]=pitch
                        try:move(client,['--phase','plan',*trial],result['events'])
                        except RuntimeError as exc:
                            if not any(s in str(exc) for s in ['Model clearance below','No reachable IK']):raise
                            result['planner_rejections'].append(dict(pitch=pitch,error=str(exc)))
                            continue
                        command=trial;target['pitch']=pitch;accepted=True;break
                    if not accepted:raise RuntimeError('当前色块没有通过完整路径检查；未发送抓取指令。')
                    if abs(robot_time(client)-metadata['capture_unix'])>35:
                        raise RuntimeError('路径检查期间图像已过期；未发送抓取指令。')
            result['step']='plan' if args.plan else 'full'
            result['motion_started']=not args.plan
            move(client,['--phase','plan' if args.plan else 'full',*command],result['events'])
            result['motion_completed']=not args.plan
            if not args.plan:
                result['step']='after_capture'
                after=capture(client,run_id+'_after')
                result['after_capture']=str(after)
                print('结果图：'+str(after/'rgb.png'),flush=True)
                print('已执行完成；物块是否放准请核对结果图。',flush=True)
            else:print('检查完成：未发送机械臂运动指令。',flush=True)
            result['status']='plan_checked' if args.plan else 'motion_completed'
            return result
    except Exception as exc:
        result['status']='failed';result['error']=str(exc)
        exc.transfer_outcome=result
        raise
    finally:
        if client is not None:client.close()
        log.parent.mkdir(exist_ok=True)
        log.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')

def main():
    parser=argparse.ArgumentParser(description='固定示教点与动态识别的前方绿块之间搬运')
    parser.add_argument('direction',choices=['to-front','to-taught'])
    parser.add_argument('--host',help='小车当前 IP 地址')
    parser.add_argument('--point',help='示教点编号；默认 1')
    parser.add_argument('--plan',action='store_true',help='只识别和检查，不运动')
    args=parser.parse_args()
    try:run(args)
    except KeyboardInterrupt:
        print('已中断电脑端等待；请先核对小车实际状态，再运行下一条指令。',file=sys.stderr)
        raise SystemExit(130)
    except Exception as exc:
        print(str(exc),file=sys.stderr);raise SystemExit(1)

if __name__=='__main__':main()

