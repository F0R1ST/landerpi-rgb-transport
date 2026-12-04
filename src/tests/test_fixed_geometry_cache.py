"""Pure geometry/cache tests; no ROS nodes or actuator interfaces are loaded."""
import ast,importlib.util,json,os,subprocess,sys,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
from robot import inspect_taught_clearance as geometry

ROOT=Path(__file__).resolve().parents[1]
XML=b'''<robot>
<joint name="fixed_base" type="fixed"><parent link="base_footprint"/><child link="base_link"/><origin xyz="0 0 .05"/></joint>
<joint name="joint1" type="revolute"><parent link="base_link"/><child link="link5"/><origin xyz=".1 0 .1"/><axis xyz="0 0 1"/></joint>
<joint name="gripper_base_joint" type="prismatic"><parent link="link5"/><child link="left_jaw_link"/><origin xyz=".02 0 0"/><axis xyz="0 1 0"/></joint>
<joint name="right_mimic" type="prismatic"><parent link="link5"/><child link="right_jaw_link"/><origin xyz="-.02 0 0"/><axis xyz="0 1 0"/><mimic joint="gripper_base_joint" multiplier="-1" offset=".01"/></joint>
<link name="base_link"><collision><geometry><mesh filename="package://landerpi_description/cube.stl"/></geometry></collision></link>
<link name="link5"><collision><origin xyz="0 0 .03"/><geometry><mesh filename="package://landerpi_description/cube.stl"/></geometry></collision></link>
<link name="left_jaw_link"><collision><geometry><mesh filename="package://landerpi_description/cube.stl"/></geometry></collision></link>
<link name="right_jaw_link"><collision><geometry><mesh filename="package://landerpi_description/cube.stl"/></geometry></collision></link>
</robot>'''

def load_reference():
    spec=importlib.util.spec_from_file_location('original_geometry',ROOT/'tests/fixtures/fixed_geometry_reference.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);return module

class FixedGeometryCacheTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name);self.description=self.root/'description'
        (self.description/'urdf').mkdir(parents=True)
        (self.description/'urdf/landerpi.xacro').write_text('source')
        layout=np.dtype([('normal','<f4',3),('vertex','<f4',(3,3)),('flags','<u2')])
        data=np.zeros(3,dtype=layout)
        points=np.array([[x,y,z] for x in (-.01,.01) for y in (-.01,.01) for z in (-.01,.01)])
        data['vertex']=np.vstack([points,points[0]]).reshape(3,3,3)
        (self.description/'cube.stl').write_bytes(b'\0'*80+(3).to_bytes(4,'little')+data.tobytes())
        self.enterContext(patch.object(geometry,'DESCRIPTION',self.description))
        self.enterContext(patch.object(geometry,'CACHE_DIR',self.root/'cache',create=True))
        self.enterContext(patch.dict(os.environ,MACHINE_TYPE='LanderPi_Mecanum'))

    def test_separate_instances_reuse_fixed_model_without_reloading_meshes(self):
        with patch.object(geometry.subprocess,'check_output',return_value=XML) as expand, \
                patch.object(geometry,'stl_vertices',wraps=geometry.stl_vertices) as mesh:
            first=geometry.Geometry();reads=mesh.call_count;second=geometry.Geometry()
        self.assertEqual(expand.call_count,1)
        self.assertEqual(mesh.call_count,reads)
        for name in first.mesh:np.testing.assert_array_equal(first.mesh[name],second.mesh[name])

    def test_warm_cache_is_reused_in_another_python_process(self):
        with patch.object(geometry.subprocess,'check_output',return_value=XML):first=geometry.Geometry()
        script="""import json,sys
from pathlib import Path
from robot import inspect_taught_clearance as g
g.DESCRIPTION=Path(sys.argv[1]);g.CACHE_DIR=Path(sys.argv[2])
def no_expand(*a,**k):raise AssertionError('warm cache expanded xacro')
g.subprocess.check_output=no_expand
print(json.dumps(g.Geometry().clearance([510,520,190,140,500],374)))
"""
        result=subprocess.run([sys.executable,'-B','-c',script,str(self.description),str(geometry.CACHE_DIR)],
                              cwd=ROOT,capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertEqual(json.loads(result.stdout),first.clearance([510,520,190,140,500],374))

    def test_model_source_and_machine_changes_rebuild_the_cache(self):
        with patch.object(geometry.subprocess,'check_output',return_value=XML) as expand:
            geometry.Geometry();(self.description/'urdf/landerpi.xacro').write_text('changed source')
            geometry.Geometry()
            with patch.dict(os.environ,MACHINE_TYPE='LanderPi_Tank'):geometry.Geometry()
        self.assertEqual(expand.call_count,3)

    def test_corrupt_or_unwritable_cache_falls_back_to_original_loading(self):
        with patch.object(geometry.subprocess,'check_output',return_value=XML) as expand:
            expected=geometry.Geometry().clearance([500]*5,150)
            paths=list(geometry.CACHE_DIR.glob('*.npz'))
            self.assertEqual(len(paths),1);paths[0].write_bytes(b'broken cache')
            self.assertEqual(geometry.Geometry().clearance([500]*5,150),expected)
            blocked=self.root/'not_a_directory';blocked.write_text('file')
            with patch.object(geometry,'CACHE_DIR',blocked):
                self.assertEqual(geometry.Geometry().clearance([500]*5,150),expected)
        self.assertEqual(expand.call_count,3)

    def test_cached_geometry_matches_original_for_new_joint_and_payload_inputs(self):
        reference=load_reference();reference.DESCRIPTION=self.description
        with patch.object(geometry.subprocess,'check_output',return_value=XML):
            old=reference.Geometry();cold=geometry.Geometry();warm=geometry.Geometry()
        for q in ([500]*5,[375,125,0,42,500],[625,875,1000,958,500],[510,520,190,140,501]):
            for grip in (150,374,500):
                for payload in ({},{'payload':True},{'payload_points':np.array([[.1,.2,.3],[.2,.3,.4]])}):
                    expected=old.clearance(q,grip,**payload)
                    self.assertEqual(cold.clearance(q,grip,**payload),expected)
                    self.assertEqual(warm.clearance(q,grip,**payload),expected)

def extracted_check(path,namespace):
    tree=ast.parse(path.read_text(encoding='utf-8'))
    main=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='main')
    check=next(n for n in main.body if isinstance(n,ast.FunctionDef) and n.name=='check')
    exec(compile(ast.Module(body=[check],type_ignores=[]),str(path),'exec'),namespace)
    return namespace['check']

class FixedPathCalculationTests(unittest.TestCase):
    def test_one_inverse_per_segment_with_identical_samples_and_results(self):
        records=[]
        class Geometry:
            def clearance(self,q,grip,payload_points=None):
                records.append((q.copy(),grip,payload_points.copy()))
                return dict(minimum_robot_height_m=.02,minimum_arm_height_m=.02,
                            minimum_payload_height_m=.03,minimum_proven_body_gap_m=.04)
        def tool(q,grip):
            t=np.eye(4);t[:3,3]=np.asarray(q[:3])*.00001;return t
        namespace=dict(np=np,geom=Geometry(),tool_pose=tool,grasp_pose=tool([500]*5,374),
                       cube_bound=np.array([[.01,.02,.03,1.],[-.01,-.02,.03,1.]]))
        check=extracted_check(ROOT/'robot/visual_green_trial.py',namespace)
        start=np.array([500]*5);end=np.array([510,520,190,140,500])
        inverse=np.linalg.inv
        with patch.object(np.linalg,'inv',wraps=inverse) as calls:
            self.assertEqual(check(start,end,374,True),.02)
        self.assertEqual(calls.call_count,1)
        self.assertEqual(len(records),25)
        for (q,grip,points),expected in zip(records,np.linspace(start,end,25)):
            np.testing.assert_array_equal(q,expected);self.assertEqual(grip,374)
            wanted=(namespace['cube_bound']@(tool(expected,374)@inverse(namespace['grasp_pose'])).T)[:,:3]
            np.testing.assert_array_equal(points,wanted)
