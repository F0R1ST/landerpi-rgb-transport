"""One persistent PC model and authenticated loopback job API, via SSH reverse tunnel."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import json
import os
from pathlib import Path
import secrets
import select
import socket
import threading
import time
from arm_transfer import ROOT,connect
from transport_backend import TaughtBackend
from transport_jobs import JobStore
from robot_clock import request_fresh

class Runtime:
    def __init__(self,cfg,motion=False,model=None,ledger=None):
        self.config=cfg;self.motion=motion
        self.backend=TaughtBackend(cfg,model)
        from run_context import current_run
        self.jobs=JobStore(ledger or ROOT/'runtime/transport_jobs.json',motion,
            (lambda:current_run(cfg)) if cfg.get('heartbeat_file') else None)
        self.pool=ThreadPoolExecutor(max_workers=1)

    def submit(self,job,now):
        if self.motion and self.config.get('heartbeat_file'):
            from run_context import current_run
            current_run(self.config,job=job)
        row,start=self.jobs.submit(job,now)
        if start:self.pool.submit(self.work,row['job_id'],job)
        return row

    def work(self,job_id,job):
        self.jobs.started(job_id)
        try:result=self.backend.execute(job,self.motion)
        except Exception as exc:
            outcome=getattr(exc,'transfer_outcome',{})
            result=dict(success=False,uncertain=self.motion,reason=str(exc),simulated=not self.motion,
                motion_completed=outcome.get('motion_completed',False),
                completion_basis='executor_completed' if outcome.get('motion_completed') else None,
                transfer_id=outcome.get('id'),evidence_ref=outcome.get('evidence_ref'))
        try:self.jobs.finish(job_id,result)
        except (ValueError,RuntimeError,OSError) as exc:
            self.jobs.finish(job_id,{**result,'success':False,'retryable':False,
                'uncertain':self.motion,'reason':'invalid_backend_result: '+str(exc)})

def make_handler(runtime,token):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):pass
        def reply(self,value,status=200):
            data=json.dumps(value,ensure_ascii=False,allow_nan=False).encode()
            self.send_response(status);self.send_header('Content-Type','application/json; charset=utf-8')
            self.send_header('Content-Length',str(len(data)));self.end_headers();self.wfile.write(data)
        def authorized(self):
            return secrets.compare_digest(self.headers.get('Authorization',''),'Bearer '+token)
        def do_GET(self):
            if not self.authorized():self.reply({'error':'unauthorized'},401);return
            try:
                if self.path=='/v1/capabilities':
                    self.reply({**runtime.backend.capabilities(),'motion_enabled':runtime.motion,
                        'execution_mode':'real_run' if runtime.config.get('heartbeat_file') else 'commissioned_or_preview',
                        'run_id':runtime.config.get('run_id'),
                        'robot_clock_offset_seconds':runtime.config.get('robot_clock_offset_seconds',0.)});return
                if self.path.startswith('/v1/jobs/'):
                    self.reply(runtime.jobs.get(self.path.rsplit('/',1)[-1]));return
                self.reply({'error':'not_found'},404)
            except KeyError:self.reply({'error':'unknown_job'},404)
        def do_POST(self):
            if not self.authorized():self.reply({'error':'unauthorized'},401);return
            if self.path!='/v1/jobs':self.reply({'error':'not_found'},404);return
            try:
                length=int(self.headers.get('Content-Length','0'))
                if not 0<length<=100000:raise ValueError('invalid_body_size')
                job=json.loads(self.rfile.read(length))
                # ROS timestamps are source times; do not replace an old status
                # timestamp with the time the computer received the HTTP call.
                now=time.time()
                if not request_fresh(float(job['robot_now']),now,runtime.config.get('robot_clock_offset_seconds',0.)):
                    raise ValueError('robot_clock_or_request_is_stale')
                self.reply(runtime.submit(job,float(job['robot_now'])),202)
            except (ValueError,KeyError,TypeError) as exc:self.reply({'error':str(exc)},409)
    return Handler

class ApiSession:
    """Owned service/tunnel used by the real launcher; secrets remain in memory."""
    def __init__(self,runtime,client,port=0):
        self.runtime=runtime;self.client=client;self.token=secrets.token_urlsafe(32)
        self.server=ThreadingHTTPServer(('127.0.0.1',port),make_handler(runtime,self.token))
        self.path='/home/pi/docker/tmp/landerpi_open_vocab/transport_runtime.json'
        def forward(channel,*unused):
            def copy():
                peer=None
                try:
                    peer=socket.create_connection(('127.0.0.1',self.server.server_port))
                    while True:
                        ready,_,_=select.select([peer,channel],[],[],3)
                        if not ready:
                            if not client.get_transport().is_active():return
                            continue
                        for source in ready:
                            data=source.recv(65536)
                            if not data:return
                            (channel if source is peer else peer).sendall(data)
                except (OSError,EOFError):pass
                finally:
                    if peer:peer.close()
                    channel.close()
            threading.Thread(target=copy,daemon=True).start()
        self.port=client.get_transport().request_port_forward('127.0.0.1',0,forward)
        payload=dict(url='http://127.0.0.1:'+str(self.port),token=self.token,motion_enabled=runtime.motion,
                     run_id=runtime.config.get('run_id'))
        with client.open_sftp() as s:
            with s.file(self.path+'.pending','w') as f:f.write(json.dumps(payload))
            s.chmod(self.path+'.pending',0o600);s.posix_rename(self.path+'.pending',self.path)
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()

    def close(self):
        self.server.shutdown();self.server.server_close()
        self.runtime.pool.shutdown(wait=True)
        try:
            with self.client.open_sftp() as s:
                with s.open(self.path) as f:current=json.load(f)
                if secrets.compare_digest(current.get('token',''),self.token):s.remove(self.path)
            self.client.get_transport().cancel_port_forward('127.0.0.1',self.port)
        except (OSError,EOFError,ValueError):pass

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--enable-motion',action='store_true')
    parser.add_argument('--port',type=int)
    parser.add_argument('--host')
    args=parser.parse_args()
    cfg=json.loads((ROOT/'config/transport_framework.json').read_text())
    base=json.loads((ROOT/'config/arm_transfer.json').read_text())
    cfg['robot_host']=args.host or os.environ.get('LANDERPI_HOST') or base['host']
    if not os.environ.get('LANDERPI_PASSWORD'):
        import getpass
        os.environ['LANDERPI_PASSWORD']=getpass.getpass('请输入小车 SSH 密码：')
    from detector import Detector
    model=Detector()
    runtime=Runtime(cfg,args.enable_motion,model)
    token=secrets.token_urlsafe(32)
    server=ThreadingHTTPServer(('127.0.0.1',args.port or cfg['listen_port']),make_handler(runtime,token))
    client=connect(base,cfg['robot_host'])
    cfg['robot_clock_offset_seconds']=client.robot_clock_offset_seconds
    transport=client.get_transport()
    def forward(channel,*unused):
        def copy():
            peer=socket.create_connection(('127.0.0.1',server.server_port))
            try:
                while True:
                    ready,_,_=select.select([peer,channel],[],[],60)
                    if not ready:return
                    for source in ready:
                        data=source.recv(65536)
                        if not data:return
                        (channel if source is peer else peer).sendall(data)
            finally:peer.close();channel.close()
        threading.Thread(target=copy,daemon=True).start()
    port=transport.request_port_forward('127.0.0.1',0,forward)
    runtime_path='/home/pi/docker/tmp/landerpi_open_vocab/transport_runtime.json'
    with client.open_sftp() as s:
        with s.file(runtime_path,'w') as f:
            f.write(json.dumps(dict(url='http://127.0.0.1:'+str(port),token=token,
                                   motion_enabled=runtime.motion)))
        s.chmod(runtime_path,0o600)
    print('电脑推理与抓放接口已启动，等待导航的停稳作业请求。',flush=True)
    print('模式：'+('机械臂执行已启用' if runtime.motion else '预览，不发送动作'),flush=True)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:
        server.server_close();runtime.pool.shutdown(wait=True)
        try:
            with client.open_sftp() as s:
                with s.open(runtime_path) as f:current=json.load(f)
                if secrets.compare_digest(current.get('token',''),token):s.remove(runtime_path)
        except (OSError,ValueError):pass
        client.close()

if __name__=='__main__':main()

