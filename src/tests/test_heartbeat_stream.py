"""Heartbeat transport and clocks only; no ROS nodes, sensors or actuators."""
import io,json,tempfile,threading,unittest,subprocess,sys
from pathlib import Path
from unittest.mock import Mock,patch
import real_mission
from robot.run_heartbeat import read_heartbeat


class HeartbeatClockTests(unittest.TestCase):
    def test_fresh_local_receipt_survives_wall_clock_change(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'heartbeat.json'
            p.write_text(json.dumps(dict(run_id='run',stamp=100.,monotonic_stamp=20.,revoked=False)))
            with patch('robot.run_heartbeat.time.monotonic',return_value=20.4):
                self.assertEqual(read_heartbeat(p,10000.,'run')['run_id'],'run')

    def test_wall_clock_rollback_cannot_extend_the_two_second_stop(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'heartbeat.json'
            p.write_text(json.dumps(dict(run_id='run',stamp=100.,monotonic_stamp=20.,revoked=False)))
            with patch('robot.run_heartbeat.time.monotonic',return_value=22.01):
                with self.assertRaises(RuntimeError):read_heartbeat(p,100.1,'run')

    def test_revocation_and_identity_still_stop_even_with_fresh_monotonic_stamp(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'heartbeat.json'
            for change in (dict(revoked=True),dict(run_id='another')):
                p.write_text(json.dumps(dict(dict(run_id='run',stamp=100.,monotonic_stamp=20.,revoked=False),**change)))
                with patch('robot.run_heartbeat.time.monotonic',return_value=20.2):
                    with self.assertRaises(RuntimeError):read_heartbeat(p,100.,'run')


class HeartbeatTransportTests(unittest.TestCase):
    def test_pc_uses_one_stream_and_closes_with_stop_instead_of_sftp_ticks(self):
        with tempfile.TemporaryDirectory() as d:
            beat=real_mission.Heartbeat.__new__(real_mission.Heartbeat)
            beat.local_dir=Path(d);beat.host_dir='/tmp/synthetic heartbeat';beat.run_id='run'
            beat.stop_path=Path(d)/'stop.json';beat.stop=threading.Event();beat.ready=threading.Event();beat.error=''
            sent=[]
            def write(value):
                sent.append(value)
                if value.strip()=='TICK':beat.stop.set()
            sender=Mock();sender.write.side_effect=write
            output=Mock();output.readline.return_value='READY\n'
            beat.client=Mock();beat.client.robot_clock_offset_seconds=0.
            beat.client.exec_command.return_value=(sender,output,io.BytesIO())
            beat.client.open_sftp.side_effect=AssertionError('heartbeat must not use SFTP round trips')
            beat.run()
            beat.client.open_sftp.assert_not_called()
            self.assertEqual([x.strip() for x in sent],['TICK','STOP'])
            beat.client.exec_command.assert_called_once();sender.close.assert_called_once()
            self.assertEqual(beat.error,'');self.assertTrue(beat.ready.is_set())
            self.assertTrue(json.loads((Path(d)/'heartbeat.json').read_text())['revoked'])

    def test_receiver_timestamps_arrival_then_revokes_on_eof(self):
        from robot.heartbeat_receiver import receive
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'heartbeat.json';live=[]
            class Output(io.StringIO):
                def write(self,value):
                    if value.strip()=='READY':live.append(json.loads(p.read_text()))
                    return super().write(value)
            with patch('robot.heartbeat_receiver.time.monotonic',return_value=50.),patch('robot.heartbeat_receiver.time.time',return_value=200.):
                receive(io.StringIO('TICK\n'),p,'run',Output())
            self.assertFalse(live[0]['revoked']);self.assertEqual(live[0]['monotonic_stamp'],50.)
            self.assertEqual(live[0]['stamp'],200.)
            self.assertTrue(json.loads(p.read_text())['revoked'])

    def test_receiver_stop_is_immediate_and_does_not_accept_a_later_tick(self):
        from robot.heartbeat_receiver import receive
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'heartbeat.json'
            receive(io.StringIO('TICK\nSTOP\nTICK\n'),p,'run',io.StringIO())
            self.assertTrue(json.loads(p.read_text())['revoked'])

class HeartbeatFileMutexTests(unittest.TestCase):
    def test_writer_waits_until_a_production_reader_closes_the_file(self):
        from robot.heartbeat_receiver import publish
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'heartbeat.json';publish(p,'run',False)
            opened=threading.Event();release=threading.Event();finished=threading.Event();errors=[]
            original=Path.read_text
            def held_read(path,*args,**kwargs):
                if path!=p:return original(path,*args,**kwargs)
                with path.open('r',encoding='utf-8') as f:
                    opened.set()
                    if not release.wait(3):raise AssertionError('test reader not released')
                    return f.read()
            def reader():
                try:read_heartbeat(p,run_id='run')
                except Exception as e:errors.append(e)
            def writer():
                try:publish(p,'run',False)
                except Exception as e:errors.append(e)
                finally:finished.set()
            with patch.object(Path,'read_text',held_read):
                r=threading.Thread(target=reader);w=threading.Thread(target=writer)
                r.start()
                try:
                    self.assertTrue(opened.wait(2));w.start()
                    self.assertFalse(finished.wait(.1),'Writer must wait for the open reader')
                finally:
                    release.set();r.join(3)
                    if w.ident is not None:w.join(3)
            self.assertFalse(r.is_alive());self.assertFalse(w.is_alive());self.assertEqual(errors,[])
            self.assertEqual(read_heartbeat(p,run_id='run')['run_id'],'run')

    def test_reader_waits_until_pending_file_replacement_finishes(self):
        from robot import heartbeat_receiver as receiver
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'heartbeat.json';receiver.publish(p,'run',False)
            entered=threading.Event();release=threading.Event();finished=threading.Event();errors=[]
            replace=receiver.os.replace
            def held_replace(*args):
                entered.set()
                if not release.wait(3):raise AssertionError('test writer not released')
                return replace(*args)
            def writer():
                try:receiver.publish(p,'run',False)
                except Exception as e:errors.append(e)
            def reader():
                try:read_heartbeat(p,run_id='run')
                except Exception as e:errors.append(e)
                finally:finished.set()
            with patch.object(receiver.os,'replace',held_replace):
                w=threading.Thread(target=writer);r=threading.Thread(target=reader);w.start()
                try:
                    self.assertTrue(entered.wait(2));r.start()
                    self.assertFalse(finished.wait(.1),'Reader must wait for replacement')
                finally:
                    release.set();w.join(3)
                    if r.ident is not None:r.join(3)
            self.assertFalse(r.is_alive());self.assertFalse(w.is_alive());self.assertEqual(errors,[])

    def test_real_concurrent_readers_and_writer_have_no_io_or_json_errors(self):
        from robot.heartbeat_receiver import publish
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'heartbeat.json';publish(p,'run',False)
            done=threading.Event();ready=threading.Barrier(3);errors=[];counts=[0,0]
            def reader(index):
                ready.wait()
                while not done.is_set():
                    try:read_heartbeat(p,run_id='run');counts[index]+=1
                    except Exception as e:errors.append(e)
            readers=[threading.Thread(target=reader,args=(i,)) for i in range(2)]
            for t in readers:t.start()
            ready.wait()
            try:
                for _ in range(1000):
                    try:publish(p,'run',False)
                    except Exception as e:errors.append(e)
            finally:
                done.set()
                for t in readers:t.join(3)
            self.assertTrue(all(not t.is_alive() for t in readers));self.assertEqual(errors,[])
            self.assertGreater(sum(counts),0)

    def test_existing_standalone_receiver_script_still_revokes_on_stop(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'heartbeat.json'
            result=subprocess.run([sys.executable,'-B',str(Path(real_mission.__file__).parent/'robot/heartbeat_receiver.py'),
                '--path',str(p),'--run-id','run'],input='TICK\nSTOP\nTICK\n',capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stderr);self.assertEqual(result.stdout.strip(),'READY')
            self.assertTrue(json.loads(p.read_text())['revoked'])


if __name__=='__main__':unittest.main()
