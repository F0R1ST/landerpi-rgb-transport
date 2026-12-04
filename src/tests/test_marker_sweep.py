import ast,json,unittest
from contextlib import nullcontext
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import MagicMock,patch
import numpy as np
from robot.marker_sweep import run_sweep,locate_markers
from robot_model import forward


class MarkerSweepTests(unittest.TestCase):
    def test_sweep_uses_existing_arm_owner_identity(self):
        from robot.control_ownership import TOPICS,TYPES,graph_conflicts
        import robot.marker_sweep as sweep
        tree=ast.parse(Path(sweep.__file__).read_text(encoding='utf-8'))
        name=next(n.args[0].value for n in ast.walk(tree) if isinstance(n,ast.Call)
                  and isinstance(n.func,ast.Attribute) and n.func.attr=='create_node')
        endpoint=lambda name,topic:dict(name=name,namespace='/',type=TYPES[topic])
        graph={topic:[] for topic in TOPICS}
        graph['/servo_controller']=[endpoint(name,'/servo_controller')]
        graph['/ros_robot_controller/bus_servo/set_position']=[endpoint('servo_manager','/ros_robot_controller/bus_servo/set_position')]
        graph['/ros_robot_controller/set_motor']=[endpoint('odom_publisher','/ros_robot_controller/set_motor')]
        self.assertEqual(graph_conflicts(graph,'trial'),[])

    def test_sweep_samples_both_existing_limits_and_returns_to_original_yaw(self):
        yaw=[499];moves=[];observed=[]
        def turn(value):moves.append(value);yaw[0]=value
        def observe():
            observed.append(yaw[0])
            return {'blue':[.2,-.6,0]} if yaw[0]==375 else {'green':[.2,.3,0]}
        result=run_sweep(499,turn,observe)
        self.assertEqual(observed,[499,625,375])
        self.assertEqual(moves,[625,375,499])
        self.assertEqual(set(result),{'blue','green'})

    def test_missing_color_does_not_prevent_return_or_release(self):
        moves=[]
        self.assertEqual(run_sweep(500,moves.append,lambda:{}),{})
        self.assertEqual(moves[-1],500)

    def test_observation_error_still_returns_to_original_yaw(self):
        moves=[]
        with self.assertRaisesRegex(RuntimeError,'fixture'):
            run_sweep(501,moves.append,lambda:(_ for _ in ()).throw(RuntimeError('fixture')))
        self.assertEqual(moves,[501])

    def test_each_rotated_view_uses_its_physical_joint_pose(self):
        expected=np.array([.4,.35,.0]);handeye=np.eye(4)
        for yaw in (375,625):
            joints=[yaw,730,130,100,500];transform=forward(joints)@handeye
            camera=(np.linalg.inv(transform)@np.r_[expected,1.])[:3]
            with patch('robot.marker_sweep.detect_targets',return_value=[dict(color='green',point_camera_m=camera.tolist())]) as detect:
                found=locate_markers(None,None,{},joints,handeye)
            np.testing.assert_allclose(found['green'],expected,atol=1e-10)
            np.testing.assert_allclose(detect.call_args.args[2]['sdk_from_camera'],transform)
            self.assertEqual(detect.call_args.args[3:],('dropoff',{'blue','green'}))

    def test_survey_survives_backend_result_and_inconclusive_image(self):
        from transport_backend import TaughtBackend
        survey=dict(base_pose=[1,2,0],positions_sdk_m={'blue':[.2,-.4,0]})
        outcome=dict(id='fixture',after_capture='fixture',marker_survey=survey)
        backend=TaughtBackend(dict(navigation_transport_commissioned=False))
        with patch('run_context.evidence',return_value={}):
            result=backend._finish(outcome,lambda outcome:dict(verified=False),
                                   'dropoff',{'run_id':'fixture'})
        self.assertEqual(result['marker_survey'],survey)
        self.assertTrue(result['success'])

    def test_red_dropoff_sweeps_before_original_plan_and_release(self):
        import red_transfer
        calls=[];client=MagicMock();client.robot_clock_offset_seconds=0
        source=Path(red_transfer.ROOT)
        survey=dict(base_pose=[1,2,0],positions_sdk_m={})
        with TemporaryDirectory() as folder:
            root=Path(folder);(root/'config').mkdir()
            for name in ('red_cargo_policy.json','arm_transfer.json'):
                (root/'config'/name).write_bytes((source/'config'/name).read_bytes())
            with (patch.object(red_transfer,'ROOT',root),
                  patch('run_context.current_run',return_value={'run_id':'fixture'}),
                  patch.object(red_transfer,'command_lock',side_effect=nullcontext),
                  patch.object(red_transfer,'connect',return_value=client),
                  patch.object(red_transfer,'scan_markers',side_effect=lambda *args:(calls.append('scan') or survey)),
                  patch.object(red_transfer,'move',side_effect=lambda c,args,e:calls.append(args[1])),
                  patch.object(red_transfer,'capture',return_value=root/'after')):
                result=red_transfer.execute_red(dict(request=dict(operation='dropoff'),
                    gate_file='fixture',status=dict(pose=[1,2,0])),None,dict(robot_host='fixture'))
        self.assertEqual(calls,['scan','plan','full'])
        self.assertEqual(result['marker_survey'],survey)

if __name__=='__main__':unittest.main()
