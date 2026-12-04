"""Read-only CAD clearance check for the taught pickup and candidate joint paths."""
import argparse
import json
import hashlib
import os
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from zipfile import BadZipFile

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

DESCRIPTION = Path('/home/ubuntu/ros2_ws/src/simulations/landerpi_description')
CACHE_DIR = Path(__file__).resolve().parents[1]/'runtime/fixed_geometry'


def origin(element):
    pose = np.eye(4)
    tag = element.find('origin')
    if tag is not None:
        pose[:3, 3] = np.fromstring(tag.get('xyz', '0 0 0'), sep=' ')
        pose[:3, :3] = Rotation.from_euler('xyz', np.fromstring(tag.get('rpy', '0 0 0'), sep=' ')).as_matrix()
    return pose


def stl_vertices(path):
    layout = np.dtype([('normal', '<f4', 3), ('vertex', '<f4', (3, 3)), ('flags', '<u2')])
    points = np.frombuffer(path.read_bytes()[84:], dtype=layout)['vertex'].reshape(-1, 3)
    return points[ConvexHull(points).vertices].astype(float)


def fixed_model():
    """Reuse only fixed XML/mesh data across the existing planning processes."""
    cache = None
    try:
        sources = [(str(p.relative_to(DESCRIPTION)),p.stat().st_size,p.stat().st_mtime_ns)
                   for p in sorted(DESCRIPTION.rglob('*')) if p.is_file()]
        signature = ('fixed-model-v1',str(DESCRIPTION.resolve()),os.environ.get('MACHINE_TYPE',''),sources)
        cache = CACHE_DIR/(hashlib.sha256(json.dumps(signature).encode()).hexdigest()+'.npz')
        with np.load(cache,allow_pickle=False) as data:
            return data['xml'].tobytes(), {str(name):data['mesh_'+str(i)]
                for i,name in enumerate(data['names'])}
    except (OSError,ValueError,KeyError,EOFError,BadZipFile):
        pass
    xml = subprocess.check_output(['xacro',str(DESCRIPTION/'urdf/landerpi.xacro')])
    mesh = {}
    for link in ET.fromstring(xml).findall('link'):
        collision = link.find('collision')
        if collision is None:continue
        shape = collision.find('geometry/mesh')
        if shape is None:continue
        vertices = stl_vertices(DESCRIPTION/shape.get('filename').removeprefix('package://landerpi_description/'))
        local = origin(collision)
        mesh[link.get('name')] = vertices@local[:3,:3].T+local[:3,3]
    if cache is not None:
        try:
            CACHE_DIR.mkdir(parents=True,exist_ok=True)
            with tempfile.TemporaryDirectory(dir=CACHE_DIR) as folder:
                pending = Path(folder)/'model.npz'
                np.savez(pending,xml=np.frombuffer(xml,dtype=np.uint8),names=np.asarray(list(mesh)),
                         **{'mesh_'+str(i):v for i,v in enumerate(mesh.values())})
                pending.replace(cache)
        except OSError:
            pass  # An unavailable optional cache must not change the original calculation.
    return xml,mesh


class Geometry:
    def __init__(self):
        xml,self.mesh = fixed_model()
        self.joints = [(tag,origin(tag)) for tag in ET.fromstring(xml).findall('joint')]
        self._joint_data = []
        for tag,local in self.joints:
            mimic,axis = tag.find('mimic'),tag.find('axis')
            self._joint_data.append((tag.get('name'),tag.find('parent').get('link'),
                tag.find('child').get('link'),tag.get('type'),local,
                None if mimic is None else (mimic.get('joint'),float(mimic.get('multiplier','1')),float(mimic.get('offset','0'))),
                None if axis is None else np.fromstring(axis.get('xyz'),sep=' ')))

    @staticmethod
    def transform(vertices, transform):
        return vertices@transform[:3,:3].T + transform[:3,3]

    def link_poses(self, q, gripper):
        angles = {f'joint{i}': np.deg2rad((pulse-500)*.24) for i, pulse in enumerate(q, 1)}
        angles['gripper_base_joint'] = np.deg2rad((gripper-500)*.24)
        poses = {'base_footprint': np.eye(4)}
        for name,parent,child,kind,local,mimic,axis in self._joint_data:
            motion = np.eye(4)
            value = angles.get(name, 0.) if mimic is None else angles[mimic[0]]*mimic[1]+mimic[2]
            if axis is not None:
                vector = axis*value
                if kind == 'revolute':
                    motion[:3,:3] = Rotation.from_rotvec(vector).as_matrix()
                elif kind == 'prismatic':
                    motion[:3,3] = vector
            poses[child] = poses[parent] @ local @ motion
        return poses

    def bodies(self, q, gripper):
        poses = self.link_poses(q, gripper)
        return {name: self.transform(v, poses[name]) for name, v in self.mesh.items()}

    def clearance(self, q, gripper, payload=False, payload_points=None):
        bodies = self.bodies(q, gripper)
        car = {name: p for name, p in bodies.items() if name.startswith(('base_', 'back_shell', 'wheel_', 'lidar'))}
        arm = {name: p for name, p in bodies.items() if name not in car and name not in ('link1','imu_link')}
        if payload_points is not None:
            arm['payload_bound'] = np.asarray(payload_points)
        elif payload:
            center = .5*(arm['left_jaw_link'].mean(0)+arm['right_jaw_link'].mean(0))
            # Enclose a 30 mm cube at any orientation, plus grasp-centering error.
            arm['payload_bound'] = center + np.array([[x,y,z] for x in (-.030,.030)
                for y in (-.030,.030) for z in (-.030,.030)])
        worst = (float('inf'), None)
        for name, points in arm.items():
            for body, obstacle in car.items():
                delta = points.mean(0)-obstacle.mean(0)
                axes = np.vstack([np.eye(3), delta/max(np.linalg.norm(delta), 1e-9)])
                a, b = points@axes.T, obstacle@axes.T
                gap = float(max((a.min(0)-b.max(0)).max(), (b.min(0)-a.max(0)).max()))
                if gap < worst[0]:
                    worst = (gap, [name, body])
        return {'minimum_proven_body_gap_m': worst[0], 'closest_pair': worst[1],
                'minimum_arm_height_m': min(float(v[:,2].min()) for v in arm.values()),
                'minimum_robot_height_m': min(float(v[:,2].min()) for name,v in arm.items() if name!='payload_bound'),
                'minimum_payload_height_m': (float(arm['payload_bound'][:,2].min()) if 'payload_bound' in arm else None),
                'left_jaw_center': arm['left_jaw_link'].mean(0).tolist(),
                'right_jaw_center': arm['right_jaw_link'].mean(0).tolist()}


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('pulses', type=float, nargs=5)
    parser.add_argument('--gripper', type=float, default=374)
    args = parser.parse_args()
    print(json.dumps(Geometry().clearance(args.pulses, args.gripper)))
