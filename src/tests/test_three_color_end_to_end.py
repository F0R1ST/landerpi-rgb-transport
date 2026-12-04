"""Explicit fixture-only HTTP integration: never constructs a robot client."""
import json,tempfile,threading,time,unittest,urllib.request
from pathlib import Path
from http.server import ThreadingHTTPServer
from transport_jobs import JobStore
from transport_service import Runtime,make_handler
from tests.test_transport_framework import job,verified
from integration.online_navigation.corridor.transport_batch import BatchMission
from integration.online_navigation.corridor.settings import Settings

class FixtureBackend:
    def __init__(self):self.calls=[]
    def execute(self,value,motion=False):
        self.calls.append(value['request'])
        return {**verified(value['request']['operation']),'evidence_ref':'fixture://synthetic-only/no-hardware'}

class ThreeColorIntegrationTests(unittest.TestCase):
    def test_three_color_job_store_rejects_red_before_both_storage_blocks(self):
        with tempfile.TemporaryDirectory() as d:
            store=JobStore(Path(d)/'jobs.json',True)
            payload=job(color='red');payload['status']['mission_mode']='three_color'
            with self.assertRaisesRegex(ValueError,'three_color'):
                store.submit(payload,100.)

    def test_six_http_jobs_complete_both_storage_orders_without_duplicate_execution(self):
        for order in [('green','blue'),('blue','green')]:
            with self.subTest(order=order),tempfile.TemporaryDirectory() as d:
                runtime=Runtime(dict(marker_dropoff_commissioned=False,navigation_transport_commissioned=False),
                                True,ledger=Path(d)/'fixture_jobs.json')
                backend=FixtureBackend();runtime.backend=backend
                server=ThreadingHTTPServer(('127.0.0.1',0),make_handler(runtime,'fixture-test-token'))
                thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
                mission=BatchMission(Settings(require_work_verification=True));mission.start(0.)
                virtual=1.;trace=[]
                sequence=[('pickup',c) for c in (*order,'red')]+[('dropoff',c) for c in ('red',*order)]
                def request(path,data=None):
                    req=urllib.request.Request('http://127.0.0.1:'+str(server.server_port)+path,
                        data=None if data is None else json.dumps(data).encode(),
                        headers={'Authorization':'Bearer fixture-test-token','Content-Type':'application/json'})
                    with urllib.request.urlopen(req,timeout=3) as response:return json.load(response)
                try:
                    for operation,color in sequence:
                        self.assertIn(color,mission.eligible(operation))
                        self.assertTrue(mission.stop_for_work(operation,virtual))
                        mission.tick(virtual+.1,True,True,True,sample_time=virtual+.1)
                        mission.tick(virtual+.8,True,True,True,sample_time=virtual+.8)
                        self.assertEqual(mission.state,'WAIT_'+operation.upper())
                        payload=job(now=time.time(),color=color,operation=operation,
                                    session=mission.session_id,rid=mission.request['request_id'])
                        mission.request.update(color=color,target_id=payload['request']['target_id'])
                        payload['status']['mission_mode']='three_color'
                        row=request('/v1/jobs',payload);deadline=time.monotonic()+3
                        while row['state'] in ('QUEUED','RUNNING') and time.monotonic()<deadline:
                            time.sleep(.01);row=request('/v1/jobs/'+row['job_id'])
                        self.assertEqual(row['state'],'DONE')
                        self.assertTrue(mission.result(row['result'],virtual+.9))
                        self.assertEqual(request('/v1/jobs',payload)['job_id'],row['job_id'])
                        trace.append({'operation':operation,'color':color,'inventory':mission.inventory()})
                        virtual+=2
                    self.assertEqual(mission.state,'COMPLETE');self.assertEqual(len(backend.calls),6)
                    self.assertEqual(mission.delivered,{'red','green','blue'})
                    self.assertFalse(mission.stored);self.assertFalse(mission.red_held)
                finally:
                    server.shutdown();server.server_close();runtime.pool.shutdown();thread.join()

if __name__=='__main__':unittest.main()
