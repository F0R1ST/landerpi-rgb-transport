"""Real three-color entry; --prepare is optional read-only diagnosis."""
import argparse,json,os,shlex,signal,socket,sys,threading,time,uuid
from pathlib import Path
from arm_transfer import ROOT,HOST_ROOT,ROBOT_ROOT,connect,ros_command
from robot.run_heartbeat import motion_config
from robot.heartbeat_receiver import publish as write_heartbeat

NAV_ROOT='/home/ubuntu/shared/corridor_navigation_20261102/online_navigation'
ACTIVE=ROOT/'runtime/real_mission_active.json'

def active_run():
    """A stale marker is not a running robot task."""
    import psutil
    try:
        record=json.loads(ACTIVE.read_text(encoding='utf-8'));pid=record.get('pid')
        if type(pid) is not int or pid<=0:return False
        process=psutil.Process(pid)
        if not process.is_running():return False
        created=record.get('process_created_at')
        if created is not None and abs(process.create_time()-created)>.01:return False
        if not any(Path(arg).name.casefold()=='real_mission.py' for arg in process.cmdline()):return False
        return record
    except (OSError,ValueError,psutil.Error):return False

def atomic(path,value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    temp=path.with_suffix('.pending');temp.write_text(json.dumps(value,indent=2),encoding='utf-8');os.replace(temp,path)

def ledger_issue(path):
    if not path.exists():return ''
    rows=json.loads(path.read_text(encoding='utf-8'));cargo={}
    for row in rows.values():
        if row.get('state') in ('QUEUED','RUNNING','RECOVERY_REQUIRED'):return '有未完成或待人工恢复的抓放作业'
        if row.get('state')=='DONE':
            req=row['request'];loaded=cargo.setdefault(req['session_id'],set())
            if req['operation']=='pickup':loaded.add(req['color'])
            else:loaded.discard(req['color'])
    return '历史任务仍记录有物块在车上，需先人工核对' if any(cargo.values()) else ''

def resume_state(path):
    """Resume cargo in the same session; never replay a completed arm action."""
    rows=json.loads(path.read_text(encoding='utf-8'))
    actual=[row for row in rows.values() if (row.get('result') or {}).get('simulated') is False]
    if not actual:raise RuntimeError('没有可续跑的实车作业记录')
    session=actual[-1]['request']['session_id'];stored=set();delivered=set();red=False
    for row in rows.values():
        req=row['request']
        if req['session_id']!=session:continue
        if row['state']=='RECOVERY_REQUIRED':
            result=row['result']
            completed=(result.get('completion_basis')=='executor_completed' and bool(result.get('evidence_ref')))
            if result.get('motion_completed') is not True or not (completed or result.get('reason') in ('visual_transfer_not_verified','red_cargo_not_verified_for_transport')):
                raise RuntimeError('未完成机械臂动作，无法按图像漏检续跑：'+str(result.get('reason')))
            row['previous_result']=result
            row['result']={**result,'success':True,'completion_basis':'executor_completed',
                           'reason':'resumed_completed_motion_image_inconclusive'}
            row['state']='DONE'
        if row['state']!='DONE':continue
        color=req['color']
        if req['operation']=='pickup':
            if color=='red':red=True
            else:stored.add(color)
        else:
            if color=='red':red=False
            else:stored.discard(color)
            delivered.add(color)
    return dict(session_id=session,stored=sorted(stored),red_held=red,delivered=sorted(delivered)),rows

def preflight_failures(report):
    """Name only failed checks on the console; keep sources in the saved report."""
    failures=[]
    if report.get('ledger_issue'):failures.append('作业记录：'+report['ledger_issue'])
    owner=report.get('control_handoff',{})
    if owner.get('ready') is not True:
        failures.append('控制权：'+', '.join(map(str,owner.get('conflicts') or ['未就绪'])))
    sensors=report.get('sensors',{})
    if sensors.get('checked_by')!='navigation_runtime' and sensors.get('ready') is not True:
        failures.extend('传感器：'+str(value) for value in (sensors.get('issues') or ['检查未就绪']))
    return failures

def remote(client,module,args=()):
    program='cd '+shlex.quote(ROBOT_ROOT)+' && '+shlex.join(['python3','-m',module,*map(str,args)])
    _,stdout,stderr=client.exec_command(ros_command(program),timeout=45)
    output=stdout.read().decode('utf-8',errors='replace')
    diagnostics=stderr.read().decode('utf-8',errors='replace')
    code=stdout.channel.recv_exit_status()
    try:value=json.loads(output.strip().splitlines()[-1])
    except (ValueError,IndexError):
        raise RuntimeError(module+' 运行失败：'+(diagnostics.strip() or output.strip())[-1200:]) from None
    if code:value['ready']=False
    return value

def mkdirs(s,path):
    current=''
    for part in path.strip('/').split('/'):
        current+='/'+part
        try:s.stat(current)
        except FileNotFoundError:s.mkdir(current)

def write_remote(s,path,data):
    with s.file(path+'.pending','w') as f:f.write(json.dumps(data))
    s.chmod(path+'.pending',0o600);s.posix_rename(path+'.pending',path)

class Heartbeat:
    def __init__(self,client,local_dir,host_dir,run_id,stop_path):
        self.client=client;self.local_dir=local_dir;self.host_dir=host_dir;self.run_id=run_id
        self.stop_path=stop_path;self.stop=threading.Event();self.ready=threading.Event();self.error=''
        self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
        if not self.ready.wait(8) or self.error:raise RuntimeError('停止心跳连接未建立：'+self.error)
    def run(self):
        sender=None
        try:
            command=shlex.join(['python3','-u',HOST_ROOT+'/robot/heartbeat_receiver.py',
                '--path',self.host_dir+'/heartbeat.json','--run-id',self.run_id])
            sender,output,errors=self.client.exec_command(command,timeout=8)
            while not self.stop.is_set():
                revoked=self.stop_path.exists()
                write_heartbeat(self.local_dir/'heartbeat.json',self.run_id,revoked)
                sender.write('STOP\n' if revoked else 'TICK\n');sender.flush()
                if not self.ready.is_set():
                    if output.readline().strip()!='READY':
                        raise RuntimeError('心跳接收端未启动：'+errors.read().decode(errors='replace')[-400:])
                    self.ready.set()
                if revoked:self.stop.set();return
                self.stop.wait(.3)
            write_heartbeat(self.local_dir/'heartbeat.json',self.run_id,True)
            sender.write('STOP\n');sender.flush()
        except Exception as exc:
            self.error=str(exc);self.stop.set();self.ready.set()
            write_heartbeat(self.local_dir/'heartbeat.json',self.run_id,True)
        finally:
            if sender:sender.close()
    def close(self):
        self.stop.set();self.thread.join(4)

def stop_request():
    value=active_run()
    if not value:print('当前没有本入口启动的任务。');return 0
    atomic(value['stop_path'],dict(requested_at=time.time()))
    print('已请求停止本次任务；连接中断时，看护租约也会在2秒内失效。');return 0

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    action=p.add_mutually_exclusive_group();action.add_argument('--prepare',action='store_true');action.add_argument('--start',action='store_true');action.add_argument('--resume',action='store_true');action.add_argument('--stop',action='store_true')
    p.add_argument('--resume-forward',action='store_true',help='续跑时从当前位置向前搜索标靶')
    p.add_argument('--conditions',default=str(ROOT/'config/field_conditions.json'));args=p.parse_args(argv)
    if args.stop:return stop_request()
    resume=None;resumed_rows=None;starting=args.start or args.resume
    conditions=motion_config(json.loads(Path(args.conditions).read_text(encoding='utf-8-sig')))
    if starting:
        if active_run():raise RuntimeError('另一个实车流程仍在运行，请先停止原程序')
        if args.resume:
            resume,resumed_rows=resume_state(ROOT/'runtime/transport_jobs.json')
            if args.resume_forward:resume['near_dropoff']=False
        issue='' if args.resume else ledger_issue(ROOT/'runtime/transport_jobs.json')
        if issue:raise RuntimeError(issue)
    base=json.loads((ROOT/'config/arm_transfer.json').read_text(encoding='utf-8'))
    host = os.environ.get('LANDERPI_HOST') or base.get('host')
    if not host:
        raise ValueError('Set LANDERPI_HOST or configure host in config/arm_transfer.json')
    if not os.environ.get('LANDERPI_PASSWORD'):
        import getpass
        os.environ['LANDERPI_PASSWORD']=getpass.getpass('请输入小车 SSH 密码：')
    client=connect(base,host);api=heartbeat=None;owned=False;channel=None
    try:
        inventory=remote(client,'robot.control_handoff',['--inspect'])
        sensors=dict(checked_by='navigation_runtime') if starting else remote(client,'robot.real_preflight')
        issue='' if args.resume else ledger_issue(ROOT/'runtime/transport_jobs.json')
        report=dict(software_checks_passed=inventory.get('ready') is True and (starting or sensors.get('ready') is True) and not issue,
                    ledger_issue=issue,control_handoff=inventory,
                    sensors=sensors,
                    real_motion_started=False)
        report['failure_reasons']=preflight_failures(report)
        out=ROOT/'runtime/real_prepare.json';atomic(out,report)
        if not starting:
            print(json.dumps(dict(software_checks_passed=report['software_checks_passed'],
                current_control_programs=len(inventory.get('targets',[])),
                failure_reasons=report['failure_reasons'],
                report=str(out),real_motion_started=False),ensure_ascii=False,indent=2))
            return 0 if report['software_checks_passed'] else 1
        if not report['software_checks_passed']:
            raise RuntimeError('启动检查未通过：'+'；'.join(report['failure_reasons'])+'。完整报告：'+str(out))
        dims=conditions['planning_footprint']
        print('即将真实执行：绿/蓝入筐 → 红块手持 → 避障 → 红靶先放 → 另两色分别放置。',flush=True)
        print('规划外廓 %.1f×%.1f cm；速度上限 %.2f m/s。Ctrl+C 或 python real_mission.py --stop 停止。'%
            (dims['robot_length']*100,dims['robot_width']*100,conditions['max_linear_m_s']),flush=True)
        run_id='run_'+uuid.uuid4().hex
        local_dir=ROOT/'runtime/runs'/run_id;local_dir.mkdir(parents=True)
        host_dir=HOST_ROOT+'/runtime/runs/'+run_id
        robot_dir=ROBOT_ROOT+'/runtime/runs/'+run_id
        source=ROOT/'integration/online_navigation'
        flow=json.loads((source/'full_taught.json').read_text(encoding='utf-8'))
        if resume:
            flow['mission_resume']=resume
            ledger=ROOT/'runtime/transport_jobs.json'
            (local_dir/'transport_jobs_before_resume.json').write_bytes(ledger.read_bytes())
            atomic(ledger,resumed_rows)
            print('从当前进度续跑：'+json.dumps(resume,ensure_ascii=False),flush=True)
        nav=json.loads((source/flow['navigation_config']).read_text(encoding='utf-8'))
        nav.update(conditions['planning_footprint']);nav['max_linear']=min(nav['max_linear'],conditions['max_linear_m_s'])
        flow['navigation_config']='navigation.json'
        atomic(local_dir/'navigation.json',nav);atomic(local_dir/'flow.json',flow)
        with client.open_sftp() as s:
            mkdirs(s,host_dir);write_remote(s,host_dir+'/navigation.json',nav);write_remote(s,host_dir+'/flow.json',flow)
        stop_path=local_dir/'stop.json'
        ACTIVE.parent.mkdir(parents=True,exist_ok=True)
        import psutil
        atomic(ACTIVE,dict(run_id=run_id,pid=os.getpid(),process_created_at=psutil.Process().create_time(),stop_path=str(stop_path)))
        owned=True;heartbeat=Heartbeat(client,local_dir,host_dir,run_id,stop_path)
        from detector import Detector
        from transport_service import Runtime,ApiSession
        cfg=json.loads((ROOT/'config/transport_framework.json').read_text(encoding='utf-8'))
        cfg.update(robot_host=host,robot_clock_offset_seconds=client.robot_clock_offset_seconds,
                   heartbeat_file=str(local_dir/'heartbeat.json'),run_id=run_id)
        print('加载电脑视觉模型并接通实车抓放服务……',flush=True)
        runtime=Runtime(cfg,True,Detector());api=ApiSession(runtime,client)
        handoff=remote(client,'robot.control_handoff',['--apply','--heartbeat',robot_dir+'/heartbeat.json','--run-id',run_id])
        atomic(local_dir/'handoff.json',handoff)
        if handoff.get('ready') is not True:
            raise RuntimeError('控制权交接未完成：'+'；'.join(handoff.get('conflicts') or ['程序异常退出'])+
                               '。报告：'+str(local_dir/'handoff.json'))
        program='cd '+shlex.quote(NAV_ROOT)+' && exec '+shlex.join(['python3','-u','run_full_flow.py',
            '--config',robot_dir+'/flow.json','--heartbeat',robot_dir+'/heartbeat.json','--run-id',run_id])
        _,out,err=client.exec_command(ros_command(program));channel=out.channel
        channel.set_combine_stderr(True)
        with (local_dir/'mission.log').open('w',encoding='utf-8') as log:
            while True:
                if channel.recv_ready():
                    text=channel.recv(32768).decode('utf-8',errors='replace');log.write(text);log.flush();print(text,end='',flush=True)
                if channel.exit_status_ready() and not channel.recv_ready():return channel.recv_exit_status()
                if heartbeat.stop.is_set():raise RuntimeError('现场停止请求或看护连接丢失：'+heartbeat.error)
                time.sleep(.05)
    except KeyboardInterrupt:print('\n正在停止本次任务；夹爪保持当前状态。',flush=True);return 130
    finally:
        if heartbeat:heartbeat.close()
        if channel and not channel.exit_status_ready():
            # Revocation is the primary stop. Runner observes the lost lease,
            # aborts, sends zeros and reaps only its own children.
            deadline=time.monotonic()+10
            while time.monotonic()<deadline and not channel.exit_status_ready():time.sleep(.1)
            channel.close()
        if api:api.close()
        if owned and ACTIVE.exists():
            try:
                if json.loads(ACTIVE.read_text()).get('run_id')==run_id:ACTIVE.unlink()
            except (OSError,ValueError):pass
        client.close()
        os.environ.pop('LANDERPI_PASSWORD',None)

if __name__=='__main__':
    try:raise SystemExit(main())
    except Exception as exc:print('未启动或已停止：'+str(exc),file=sys.stderr);raise SystemExit(1)
