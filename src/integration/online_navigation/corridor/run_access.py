"""Shared stop-heartbeat access for the real run; no approval receipt."""
import os,sys,time
from pathlib import Path

def modules():
    arm=Path('/home/ubuntu/shared/landerpi_open_vocab')
    if not arm.is_dir():arm=Path(__file__).resolve().parents[3]
    if str(arm) not in sys.path:sys.path.insert(0,str(arm))
    from robot import run_heartbeat,control_ownership
    return run_heartbeat,control_ownership

def current_run():
    path=os.environ.get('LANDERPI_HEARTBEAT_FILE')
    if not path:return None
    return modules()[0].read_heartbeat(path,time.time(),os.environ.get('LANDERPI_RUN_ID'))

def run_result(message,operation):
    run=current_run()
    return bool(run and modules()[0].verified_run_result(message,operation,run['run_id']))
