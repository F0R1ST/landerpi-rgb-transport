"""Bounded cleanup for process groups created by this supervisor only."""
import os,signal,subprocess

def shutdown_group(processes,request_stop):
    records=[]
    try:request_stop()
    except Exception as exc:records.append({'phase':'request_stop','errors':[str(exc)]})
    for process in processes:
        if process is None:continue
        row={'pid':process.pid,'errors':[]}
        for sig,timeout in ((signal.SIGINT,12),(signal.SIGTERM,3),(getattr(signal,'SIGKILL',9),3)):
            try:
                if process.poll() is not None:break
                os.killpg(process.pid,sig);process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:row['errors'].append('timeout_after_signal_'+str(sig))
            except Exception as exc:row['errors'].append(str(exc))
        row['exit_code']=process.poll();records.append(row)
    return records
