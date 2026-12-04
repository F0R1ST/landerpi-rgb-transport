import json
from pathlib import Path
import tempfile
import time
import unittest
from copy import deepcopy
import urllib.request
import urllib.error
from http.server import ThreadingHTTPServer
import threading

from robot.transport_gate import read_gate
from transport_jobs import JobStore,gate_file
from transport_backend import TaughtBackend
from transport_service import Runtime,make_handler
from integration.online_navigation.corridor.transport_batch import BatchMission
from integration.online_navigation.corridor.settings import Settings
from arm_transfer import ROOT

def job(now=100.,color='green',operation='pickup',session='s',rid='r',motion=True):
    req=dict(session_id=session,request_id=rid,operation=operation,color=color,target_id=color+'_cube')
    status=dict(stamp=now,session_id=session,state='WAIT_'+operation.upper(),request=req,
                mode='motion' if motion else 'preview',navigation_finished=True,nav_state='IDLE',
                base_stopped=True,velocity_permission=False,input_issue='',odom_pose=[0,0,0])
    guard=dict(stamp=now,session_id=session,ready=True,fault='',conflicts=[],motion_permitted=False,
               linear=0.,angular=0.,output_topic='/controller/cmd_vel' if motion else '/corridor/preview_cmd_vel')
    return dict(request=req,status=status,guard=guard,robot_now=now,gate_file=gate_file(req))

def verified(operation='pickup'):
    return dict(success=True,simulated=False,grasp_verified=operation=='pickup',
                place_verified=operation=='dropoff',transport_safe=True,evidence_ref='frame.json')

class JobTests(unittest.TestCase):
    def test_lateral_motion_cannot_start_arm_work(self):
        with tempfile.TemporaryDirectory() as d:
            store=JobStore(Path(d)/'jobs.json',True);payload=job()
            payload['guard']['lateral']=.02
            with self.assertRaises(ValueError):store.submit(payload,100.)

    def test_duplicate_does_not_execute_again_and_is_durable(self):
        with tempfile.TemporaryDirectory() as d:
            store=JobStore(Path(d)/'jobs.json',True)
            row,start=store.submit(job(),100);self.assertTrue(start)
            self.assertFalse(store.submit(job(),100)[1])
            store.started(row['job_id']);store.finish(row['job_id'],verified())
            reopened=JobStore(Path(d)/'jobs.json',True)
            self.assertFalse(reopened.submit(job(),100)[1])
            self.assertEqual(reopened.get(row['job_id'])['state'],'DONE')

    def test_stale_and_moving_base_never_reserve_work(self):
        with tempfile.TemporaryDirectory() as d:
            store=JobStore(Path(d)/'jobs.json',True)
            for change in ['stale','permit','odom_stop']:
                value=job()
                if change=='stale':value['guard']['stamp']=98.
                if change=='permit':value['status']['velocity_permission']=True
                if change=='odom_stop':value['status']['base_stopped']=False
                with self.assertRaises(ValueError):store.submit(value,100.)
            self.assertFalse(store.jobs)

    def test_request_id_cannot_be_rebound_to_another_color(self):
        with tempfile.TemporaryDirectory() as d:
            store=JobStore(Path(d)/'jobs.json',True);store.submit(job(),100.)
            with self.assertRaisesRegex(ValueError,'identity_conflict'):
                store.submit(job(color='blue'),100.)

    def test_restart_during_work_blocks_new_request(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'jobs.json';store=JobStore(p,True)
            row,_=store.submit(job(),100.);store.started(row['job_id'])
            reopened=JobStore(p,True)
            with self.assertRaises(ValueError):reopened.submit(job(rid='other'),100.)

    def test_no_motion_receipt_is_accepted_as_verified_success(self):
        with tempfile.TemporaryDirectory() as d:
            store=JobStore(Path(d)/'jobs.json',True);row,_=store.submit(job(),100.)
            with self.assertRaises(ValueError):
                store.finish(row['job_id'],dict(success=True,motion_completed=True))

    def test_existing_cargo_prevents_double_load_or_new_empty_session(self):
        with tempfile.TemporaryDirectory() as d:
            store=JobStore(Path(d)/'jobs.json',True);row,_=store.submit(job(),100.)
            store.finish(row['job_id'],verified())
            with self.assertRaises(ValueError):store.submit(job(rid='newgreen'),100.)
            with self.assertRaises(ValueError):store.submit(job(color='blue',session='newsession'),100.)

class GateTests(unittest.TestCase):
    def test_expired_or_revoked_lease_stops_new_motion(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'gate.json'
            p.write_text(json.dumps(dict(request=job()['request'],allowed=True,monotonic_stamp=10.)))
            self.assertTrue(read_gate(p,10.1)['allowed'])
            with self.assertRaises(RuntimeError):read_gate(p,11.)
            p.write_text(json.dumps(dict(request=job()['request'],allowed=False,monotonic_stamp=10.)))
            with self.assertRaises(RuntimeError):read_gate(p,10.1)

class BatchTests(unittest.TestCase):
    def test_integrated_configuration_is_loadable(self):
        root=ROOT/'integration/online_navigation'
        cfg=json.loads((root/'full_taught.json').read_text())
        nav=Settings.load(root/cfg['navigation_config'])
        from integration.online_navigation.corridor.flow import validate_arm_flow
        validate_arm_flow(cfg,nav)
        self.assertTrue(nav.require_work_verification)
        self.assertFalse(nav.navigation_only)

    def finish(self,mission,color,operation,t):
        mission.state='WAIT_'+operation.upper();mission.entered_at=t
        mission.request=job(color=color,operation=operation,rid=str(t))['request']
        result={**mission.request,**verified(operation)}
        self.assertTrue(mission.result(result,t+.1))

    def test_green_blue_either_order_red_last_and_red_delivery_first(self):
        for order in [('green','blue'),('blue','green')]:
            mission=BatchMission(Settings(require_work_verification=True))
            mission.start(0.)
            self.assertNotIn('red',mission.eligible('pickup'))
            self.finish(mission,order[0],'pickup',1.)
            self.assertEqual(mission.state,'TO_PICKUP')
            self.finish(mission,order[1],'pickup',2.)
            self.assertEqual(mission.eligible('pickup'),{'red'})
            self.finish(mission,'red','pickup',3.)
            self.assertEqual(mission.eligible('dropoff'),{'red'})
            wrong={**job(color='blue',operation='dropoff')['request'],**verified('dropoff')}
            self.assertFalse(mission.result(wrong,3.2))
            self.finish(mission,'red','dropoff',4.)
            self.assertEqual(mission.eligible('dropoff'),{'green','blue'})
            self.finish(mission,'blue','dropoff',5.)
            self.finish(mission,'green','dropoff',6.)
            self.assertEqual(mission.state,'COMPLETE')

    def test_unverified_pickup_does_not_create_cargo(self):
        m=BatchMission(Settings(require_work_verification=True));m.start(0)
        m.state='WAIT_PICKUP';m.request=job()['request'];m.entered_at=1.
        self.assertFalse(m.result({**m.request,'success':True},1.1))
        self.assertFalse(m.stored)

class BackendTests(unittest.TestCase):
    def config(self):
        return dict(robot_host='unused',marker_dropoff_commissioned=False,navigation_transport_commissioned=False)
    def test_preview_maps_both_points_without_hardware(self):
        def forbidden(*a,**k):raise AssertionError('physical executor invoked')
        backend=TaughtBackend(self.config(),executor=forbidden)
        for color,point in [('green','1'),('blue','2')]:
            result=backend.execute(job(color=color),False)
            self.assertFalse(result['success']);self.assertTrue(result['simulated'])
            self.assertEqual(result['preview']['point_id'],point)
        self.assertIn('not_commissioned',backend.execute(job(color='red'),False)['reason'])
        self.assertFalse(backend.capabilities()['lateral_adjustment_enabled'])

    def test_uncommissioned_marker_cannot_run_fixed_front_drop(self):
        result=TaughtBackend(self.config()).execute(job(operation='dropoff'),True)
        self.assertFalse(result['motion_completed'])

    def test_http_loopback_preview_and_auth(self):
        with tempfile.TemporaryDirectory() as d:
            cfg=self.config();runtime=Runtime(cfg,False,ledger=Path(d)/'jobs.json')
            server=ThreadingHTTPServer(('127.0.0.1',0),make_handler(runtime,'secret'))
            thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
            url='http://127.0.0.1:'+str(server.server_port)
            try:
                with self.assertRaises(urllib.error.HTTPError):urllib.request.urlopen(url+'/v1/capabilities')
                payload=job(now=time.time(),motion=False)
                request=urllib.request.Request(url+'/v1/jobs',data=json.dumps(payload).encode(),
                    headers={'Authorization':'Bearer secret','Content-Type':'application/json'})
                row=json.load(urllib.request.urlopen(request))
                deadline=time.monotonic()+3
                while row['state'] in ('QUEUED','RUNNING') and time.monotonic()<deadline:
                    time.sleep(.03)
                    request=urllib.request.Request(url+'/v1/jobs/'+row['job_id'],headers={'Authorization':'Bearer secret'})
                    row=json.load(urllib.request.urlopen(request))
                self.assertEqual(row['state'],'BLOCKED');self.assertFalse(row['result']['success'])
                self.assertTrue(row['result']['simulated'])
            finally:
                server.shutdown();server.server_close();runtime.pool.shutdown();thread.join()

if __name__=='__main__':unittest.main()

