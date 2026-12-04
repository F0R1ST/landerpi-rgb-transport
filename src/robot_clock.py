"""Measured PC/robot clock conversion; original sensor stamps stay unchanged."""
import math,time

def clock_offset(before,after,robot_stamp):
    if any(type(v) not in (float,int) or not math.isfinite(v) for v in (before,after,robot_stamp)) or not 0<=after-before<=1.:
        raise ValueError('robot_clock_calibration_roundtrip_unbounded')
    return (before+after)/2-robot_stamp

def calibrate_client(client):
    samples=[]
    for _ in range(3):
        before=time.time()
        _,out,err=client.exec_command('date +%s.%N',timeout=3)
        stamp=float(out.read().decode().strip());after=time.time()
        if out.channel.recv_exit_status()!=0:raise RuntimeError('robot_clock_read_failed')
        samples.append((after-before,clock_offset(before,after,stamp)))
    client.robot_clock_offset_seconds=min(samples)[1]
    return client.robot_clock_offset_seconds

def robot_time(client):return time.time()-client.robot_clock_offset_seconds

def request_fresh(robot_stamp,pc_now,offset=0.,maximum_age=2.):
    return (all(type(v) in (float,int) and math.isfinite(v) for v in (robot_stamp,pc_now,offset)) and
            abs(pc_now-offset-robot_stamp)<=maximum_age)
