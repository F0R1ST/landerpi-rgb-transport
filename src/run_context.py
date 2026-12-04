"""PC worker binding to the same stop heartbeat and current mission identity."""
import time
from robot.run_heartbeat import read_heartbeat

def current_run(config,job=None):
    path=config.get('heartbeat_file')
    if not path:return None
    value=read_heartbeat(path,time.time()-config.get('robot_clock_offset_seconds',0.),config.get('run_id'))
    if job is not None and job.get('status',{}).get('run_token')!=value['run_id']:
        raise ValueError('job_run_mismatch')
    return value

def evidence(config,run,operation):
    if run is None:return {}
    current=current_run(config)
    if current['run_id']!=run['run_id']:raise ValueError('run_changed')
    return dict(run_id=run['run_id'])
