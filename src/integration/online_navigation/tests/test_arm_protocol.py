"""The handoff must never turn a stale request or a dry run into arm motion."""
from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest

try:
    from corridor import arm_protocol as arm
except ImportError:
    arm=None
from corridor.mission import Mission
from corridor.settings import Settings


def request(operation='pickup'):
    return dict(session_id='session', request_id=operation+'-request',
                operation=operation, color='blue', target_id=operation+'-target')


def context(operation='pickup', stamp=100.):
    return (dict(stamp=stamp, session_id='session', state='WAIT_'+operation.upper(),
                 request=request(operation), nav_state='IDLE', input_issue='', mode='motion',
                 navigation_finished=True, base_stopped=True, velocity_permission=False,
                 work_started_stamp=99., odom_pose=[0., 0., 0.]),
            dict(stamp=stamp, session_id='session', ready=True, fault=None,
                 conflicts=[], motion_permitted=False, linear=0., angular=0.,
                 output_topic='/controller/cmd_vel'))


def job(operation='pickup'):
    value=dict(**request(operation), capture_stamp=99.9, frame_id='sdk_base',
                position_sdk_m=[.20, 0., .047], support_plane_sdk=[0., 0., 1., 0.],
                position_semantics='factory_input', calibration_verified=True,
                calibration_ref='measured-calibration.json', evidence_ref='capture/rgb.png',
                capture_odom=[0., 0., 0.], pitch=65., yaw_pulse=500,
                gripper_pulse=500 if operation=='pickup' else 200, gripper_depth=.02)
    from corridor.arm_provenance import seal_job
    return seal_job(value,dict(request=request(operation),rgb_stamp=99.9,
                              capture_sha256='1'*64,calibration_sha256='2'*64,geometry_sha256='3'*64))


class ArmProtocolTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(arm,'Arm handoff integration has not been implemented')
        self.tmp=tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.journal=Path(self.tmp.name)/'journal.json'
        self.core=arm.ArmHandoff(self.journal)
        self.status,self.guard=context()

    def accept(self, value=None, now=100.):
        return self.core.accept(value or job(),self.status,self.guard,now)

    def evidence(self, operation='pickup', stamp=101.):
        return dict(**request(operation), stamp=stamp,
                    **{('grasp_verified' if operation=='pickup' else 'place_verified'):True},
                    source='operator', evidence_ref='fresh-field-check', simulated=False)

    def test_started_request_survives_restart_without_reexecution(self):
        self.assertEqual(self.accept()['execute']['position_sdk_m'],[.20,0.,.047])
        restarted=arm.ArmHandoff(self.journal)
        with self.assertRaisesRegex(ValueError,'already_started'):
            restarted.accept(job(),self.status,self.guard,100.)

    def test_mismatched_identity_and_missing_stop_handshake_never_execute(self):
        for key,value in [('session_id','old'),('request_id','old'),('color','red'),
                          ('target_id','other'),('operation','dropoff')]:
            value_job=job();value_job[key]=value
            with self.subTest(key=key),self.assertRaises(ValueError):self.accept(value_job)
        for key,value in [('state','STOPPING_PICKUP'),('navigation_finished',False),
                          ('base_stopped',False),('velocity_permission',True),
                          ('nav_state','CANCELING'),('input_issue','stale_odom'),('stamp',98.)]:
            status=deepcopy(self.status);status[key]=value
            with self.subTest(key=key),self.assertRaises(ValueError):
                self.core.accept(job(),status,self.guard,100.)

    def test_guard_must_confirm_zero_output_and_closed_permission(self):
        for key,value in [('motion_permitted',True),('linear',.01),('angular',.02),
                          ('fault','sensor_lost'),('stamp',98.),
                          ('session_id','old'),('conflicts',['other_controller'])]:
            guard=deepcopy(self.guard);guard[key]=value
            with self.subTest(key=key),self.assertRaises(ValueError):
                self.core.accept(job(),self.status,guard,100.)

    def test_navigation_readiness_blip_does_not_interrupt_an_already_stopped_arm(self):
        for op in ('pickup','dropoff'):
            status,guard=context(op);guard['ready']=False
            for issue in ('','velocity_guard_not_ready'):
                status['input_issue']=issue
                self.assertEqual(arm.interlock(status,guard,100.,status['request']),'')

    def test_navigation_readiness_exception_keeps_actual_motion_and_fault_rejections(self):
        status,guard=context();guard['ready']=False;status['input_issue']='velocity_guard_not_ready'
        for change in (dict(base_stopped=False),dict(velocity_permission=True),dict(input_issue='stale_odometry')):
            self.assertNotEqual(arm.interlock({**status,**change},guard,100.,status['request']),'')
        for change in (dict(linear=.01),dict(lateral=.01),dict(fault='collision_monitor_failed'),dict(conflicts=['other_controller']),dict(stamp=98.)):
            self.assertNotEqual(arm.interlock(status,{**guard,**change},100.,status['request']),'')

    def test_camera_points_old_capture_and_unverified_calibration_are_rejected(self):
        for key,value in [('frame_id','camera_optical'),('capture_stamp',98.),
                          ('capture_stamp',101.),('calibration_verified',False),
                          ('position_semantics','visible_surface'),('calibration_ref',''),
                          ('position_sdk_m',[float('nan'),0,.05]),
                          ('support_plane_sdk',[0.,0.,0.,0.]),('capture_odom',[.1,0.,0.])]:
            value_job=job();value_job[key]=value
            with self.subTest(key=key,value=value),self.assertRaises(ValueError):self.accept(value_job)

    def test_preview_never_requests_execution_or_accepts_confirmation(self):
        core=arm.ArmHandoff(self.journal,preview=True)
        self.status['mode']='preview';self.guard['output_topic']='/corridor/preview_cmd_vel'
        value=job();value['calibration_verified']=False
        from corridor.arm_provenance import seal_job
        proof=value.pop('provenance');proof.pop('target_sha256');value=seal_job(value,proof)
        outcome=core.accept(value,self.status,self.guard,100.)
        self.assertIn('preview',outcome);self.assertNotIn('execute',outcome)
        with self.assertRaises(ValueError):core.verify(self.evidence(),101.)

    def test_function_return_is_not_grasp_success_and_transport_must_be_safe(self):
        self.accept()
        self.assertIsNone(self.core.execution_finished(True,transport_safe=True,now=100.5))
        self.assertEqual(self.core.phase,'AWAITING_VERIFICATION')
        self.assertNotIn('result',json.loads(self.journal.read_text())['entries'][0])
        for change in [dict(stamp=100.4),dict(grasp_verified=False),dict(simulated=True),
                       dict(target_id='wrong'),dict(evidence_ref='')]:
            evidence=self.evidence();evidence.update(change)
            with self.assertRaises(ValueError):self.core.verify(evidence,101.)
        result=self.core.verify(self.evidence(),101.)
        self.assertTrue(result['success']);self.assertTrue(result['grasp_verified'])
        self.assertTrue(result['transport_safe'])

    def test_unsafe_transport_or_execution_failure_never_resumes(self):
        self.accept()
        result=self.core.execution_finished(True,transport_safe=False,now=100.5)
        self.assertFalse(result['success'])
        self.assertIn('transport',result['reason'])

    def test_motion_or_heartbeat_loss_during_work_aborts(self):
        self.accept()
        self.status['base_stopped']=False
        result=self.core.check(self.status,self.guard,100.1)
        self.assertFalse(result['success']);self.assertEqual(self.core.phase,'FAILED')
        self.assertIsNone(self.core.check(self.status,self.guard,100.2))

    def test_verification_wait_has_a_bounded_timeout(self):
        self.accept()
        self.core.execution_finished(True,transport_safe=True,now=100.5)
        self.status['stamp']=self.guard['stamp']=181.
        result=self.core.check(self.status,self.guard,181.)
        self.assertFalse(result['success']);self.assertIn('timeout',result['reason'])

    def test_corrupt_journal_does_not_reset_deduplication(self):
        self.journal.write_text('{broken')
        with self.assertRaises(ValueError):arm.ArmHandoff(self.journal)

    def test_exclusive_worker_lease_prevents_concurrent_execution(self):
        self.assertTrue(hasattr(arm,'WorkerLease'),'Exclusive worker lease is missing')
        path=Path(self.tmp.name)/'worker.lock'
        first=arm.WorkerLease(path)
        try:
            with self.assertRaises(FileExistsError):arm.WorkerLease(path)
        finally:first.close()
        second=arm.WorkerLease(path);second.close()

    def test_verification_after_timeout_cannot_win_a_timer_race(self):
        self.accept();self.core.execution_finished(True,True,100.5)
        with self.assertRaises(ValueError):self.core.verify(self.evidence(stamp=181.),181.)


class StrictMissionTests(unittest.TestCase):
    def waiting(self,operation='pickup'):
        self.assertIn('require_work_verification',Settings.__dataclass_fields__,
                      'Mission has no strict arm result policy')
        cfg=replace(Settings(),require_work_verification=True)
        m=Mission(cfg,'session');m.state='WAIT_'+operation.upper();m.entered_at=99.
        m.request=request(operation)
        return m

    def test_unverified_or_placeholder_success_cannot_resume(self):
        for extra in ({},{'simulated':True},{'grasp_verified':True,'transport_safe':False},
                      {'grasp_verified':'true','transport_safe':True}):
            m=self.waiting()
            self.assertFalse(m.result(dict(**request(),success=True,**extra),100.))
            self.assertEqual(m.state,'WAIT_PICKUP')

    def test_verified_grasp_then_verified_place_completes(self):
        m=self.waiting()
        self.assertTrue(m.result(dict(**request(),success=True,grasp_verified=True,
                                     transport_safe=True,evidence_ref='image.png'),100.))
        self.assertEqual(m.state,'TO_DROPOFF')
        m=self.waiting('dropoff')
        self.assertTrue(m.result(dict(**request('dropoff'),success=True,place_verified=True,
                                     evidence_ref='placed.png'),100.))
        self.assertEqual(m.state,'COMPLETE')


if __name__=='__main__':unittest.main()
