"""Convert a fresh physical-SDK target error to a Nav2 map goal."""
import numpy as np
from .grid import Goal

def transform_matrix(message):
    t=message.transform.translation;q=message.transform.rotation
    x,y,z,w=np.asarray([q.x,q.y,q.z,q.w],dtype=float)
    if not np.isclose(x*x+y*y+z*z+w*w,1.,atol=.001):raise ValueError('invalid_tf_quaternion')
    result=np.eye(4)
    result[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                  [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                  [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    result[:3,3]=[t.x,t.y,t.z]
    return result

def alignment_goal(value,map_from_camera,robot_pose,now):
    packet=value['sdk_alignment']
    stamp=value['header']['stamp'];source=stamp['sec']+stamp['nanosec']*1e-9
    physical=packet['physical_stamp']
    cached=value.get('operation')=='dropoff' and packet.get('pose_cached') is True
    if not 0<=now-source<=.5 or (not cached and not 0<=now-physical<=.3):raise ValueError('stale_sdk_alignment')
    sdk_from_camera=np.asarray(packet['sdk_from_camera'],dtype=float)
    world=np.asarray(map_from_camera,dtype=float)
    for t in (sdk_from_camera,world):
        if (t.shape!=(4,4) or not np.isfinite(t).all() or
            not np.allclose(t[3],[0,0,0,1]) or
            not np.allclose(t[:3,:3].T@t[:3,:3],np.eye(3),atol=1e-3) or
            not np.isclose(np.linalg.det(t[:3,:3]),1,atol=1e-3)):
            raise ValueError('invalid_alignment_transform')
    point=np.asarray(packet['position_sdk_m'],dtype=float)
    camera=np.array([value['position'][k] for k in ('x','y','z')])
    if point.shape!=(3,) or not np.isfinite(point).all() or not np.allclose((sdk_from_camera@np.r_[camera,1])[:3],point,atol=.003):
        raise ValueError('camera_sdk_coordinate_mismatch')
    error_sdk=point-np.array([.2052081,.0106332,point[2]])
    error_map=(world@np.linalg.inv(sdk_from_camera))[:3,:3]@error_sdk
    if np.linalg.norm(error_map[:2])>1.5:raise ValueError('alignment_error_too_large')
    return Goal(robot_pose[0]+float(error_map[0]),robot_pose[1]+float(error_map[1]),robot_pose[2],()),float(np.linalg.norm(error_sdk[:2]))
