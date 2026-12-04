"""One SSH heartbeat stream to a local file; no ROS or actuator imports."""
import argparse,json,os,sys,time
from pathlib import Path
if __package__:
    from .run_heartbeat import heartbeat_file_lock
else:
    from run_heartbeat import heartbeat_file_lock


def publish(path,run_id,revoked):
    path=Path(path)
    value=dict(run_id=run_id,stamp=time.time(),monotonic_stamp=time.monotonic(),revoked=revoked)
    pending=path.with_suffix('.pending')
    with heartbeat_file_lock:
        pending.write_text(json.dumps(value),encoding='utf-8');os.replace(pending,path)


def receive(stream,path,run_id,output):
    ready=False
    try:
        for line in stream:
            command=line.strip()
            if command=='STOP':break
            if command=='TICK':
                publish(path,run_id,False)
                if not ready:
                    print('READY',file=output,flush=True);ready=True
    finally:publish(path,run_id,True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--path',required=True);parser.add_argument('--run-id',required=True)
    args=parser.parse_args()
    receive(sys.stdin,Path(args.path),args.run_id,sys.stdout)

if __name__=='__main__':main()
