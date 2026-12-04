"""Translate a fresh arm capture into the navigation work contract."""
import math
from .arm_protocol import fresh,identity,number,validate_target,vector
from .arm_provenance import seal_job,validate_geometry


def prepare_target(status,metadata,geometry,calibration,calibration_ref,evidence_ref,now):
    req=identity(status.get('request'))
    proof=validate_geometry(geometry,metadata,req,calibration)
    if (status.get('state')!='WAIT_'+req['operation'].upper() or
            not fresh(status.get('stamp'),now,.8)):
        raise ValueError('fresh_wait_state_required')
    bracket=metadata.get('joint_bracket',{})
    pulses=metadata.get('physical_servo_pulses',{})
    if (bracket.get('stable') is not True or bracket.get('frame_is_between_reads') is not True or
            any(not number(pulses.get(str(i))) or not 0<=pulses[str(i)]<=1000 for i in range(1,6))):
        raise ValueError('capture_requires_bracketed_physical_joint_feedback')
    rgb,depth=metadata.get('rgb_stamp'),metadata.get('depth_stamp')
    if (not number(rgb) or not number(depth) or abs(rgb-depth)>.05 or
            not number(metadata.get('sync_delta_s')) or not 0<=metadata['sync_delta_s']<=.05 or
            metadata.get('driver_parameters',{}).get('align_mode') not in (True,1)):
        raise ValueError('capture_rgb_depth_not_synchronized_and_aligned')
    odom=metadata.get('base_odometry',{}).get('/odom',{})
    xyz,q=odom.get('xyz'),odom.get('quaternion_xyzw')
    if (not vector(xyz,3) or not vector(q,4) or
            abs(sum(v*v for v in q)-1)>.02 or not fresh(odom.get('stamp'),rgb,.5)):
        # Feedback may be just after the image, but it must still be contemporary.
        if (not vector(xyz,3) or not vector(q,4) or abs(sum(v*v for v in q)-1)>.02 or
                not number(odom.get('stamp')) or abs(odom['stamp']-rgb)>.5):
            raise ValueError('capture_odometry_unavailable')
    x,y,z,w=q
    heading=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
    if 'cube_size_m' in geometry:
        if (req['operation']!='pickup' or req['color']!='blue' or geometry.get('cube_size_m')!=.03 or
                geometry.get('silhouette_fit_accepted') is not True):
            raise ValueError('snapshot_fit_only_supports_30mm_blue_pickup')
        matrix=geometry.get('base_from_tag3');center=geometry.get('center_tag3_m')
        if (not isinstance(matrix,list) or len(matrix)!=4 or any(not vector(row,4) for row in matrix) or
                matrix[3]!=[0,0,0,1] or not vector(center,3)):
            raise ValueError('invalid_cube_sdk_transform')
        # Same factory input height as arm/robot/factory_single_pick.py.
        # The factory adds 10mm, descends 40mm, closes at 17mm, then lifts.
        p=[center[0],center[1],.047,1.]
        position=[sum(a*b for a,b in zip(row,p)) for row in matrix[:3]]
        normal=[matrix[i][2] for i in range(3)]
        plane=normal+[-sum(normal[i]*matrix[i][3] for i in range(3))]
    else:
        if (geometry.get('frame_id')!='sdk_base' or geometry.get('position_semantics')!='factory_input' or
                geometry.get('target_id')!=req['target_id'] or geometry.get('color')!=req['color']):
            raise ValueError('explicit_sdk_target_identity_and_semantics_required')
        position=geometry.get('position_sdk_m');plane=geometry.get('support_plane_sdk')
    verified=all(calibration.get(k) is True for k in
                 ('calibration_verified','position_consistency_passed','orientation_consistency_passed'))
    if 'grasp_ready' in geometry:verified=verified and geometry['grasp_ready'] is True
    job={**req,'capture_stamp':rgb,'frame_id':'sdk_base','position_semantics':'factory_input',
         'position_sdk_m':position,'support_plane_sdk':plane,'capture_odom':[xyz[0],xyz[1],heading],
         'calibration_verified':verified,'calibration_ref':str(calibration_ref),'evidence_ref':str(evidence_ref),
         'pitch':65.,'yaw_pulse':500,'gripper_pulse':500 if req['operation']=='pickup' else 200,
         'gripper_depth':.02,'physical_servo_pulses':pulses}
    job=seal_job(job,proof)
    validate_target(job,status,now,preview=True)
    return job
