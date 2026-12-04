"""Computer-side taught transfer backend. No model reload per request."""
import json
from pathlib import Path
from types import SimpleNamespace
import time
import cv2
import numpy as np
from arm_transfer import ROOT,run,load_taught_point
from robot.geometry import quaternion_rotation
from robot_model import forward
from robot.transport_gate import identity,key

def camera_transform(metadata):
    fk=metadata['sdk_fk'];t=np.eye(4)
    t[:3,:3]=quaternion_rotation(fk['quaternion_xyzw']);t[:3,3]=fk['xyz']
    return t@np.asarray(json.loads((ROOT/'config/handeye_position_candidate_20261030.json').read_text())['end_from_rgb_optical'])

def project(point,metadata):
    p=np.linalg.inv(camera_transform(metadata))@np.r_[point,1.]
    if p[2]<=0:return None
    k=np.asarray(metadata['rgb_info']['k']).reshape(3,3)
    return np.array([k[0,0]*p[0]/p[2]+k[0,2],k[1,1]*p[1]/p[2]+k[1,2]]),p[2]

def verify_image(result,cfg,detector,operation):
    folder=Path(result['after_capture']);m=json.loads((folder/'metadata.json').read_text())
    if not m.get('joint_bracket',{}).get('stable'):return dict(verified=False,reason='unstable_verification_frame')
    image=cv2.imread(str(folder/'rgb.png'))
    taught=forward(cfg['taught_joint_pulses'])[:3,3]+[0,0,.015]
    front=np.array([.2052081,.0106332,.055])
    destination=taught if operation=='pickup' else front
    source=(np.array(result['perception']['top_sdk_m']) if operation=='pickup' else taught)
    wanted=project(destination,m);old=project(source,m)
    if wanted is None or old is None:return dict(verified=False,reason='verification_target_behind_camera')
    good=[];uncleared=[]
    hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
    bounds={'green':((35,65,25),(85,255,255)),'blue':((85,65,25),(135,255,255))}
    low,high=bounds[cfg['color']]
    foreground=cv2.inRange(hsv,low,high)
    # The basket rim hides part of a loaded cube. Use the existing color
    # mask directly, rather than requiring a full-cube model detection.
    # Full-frame components also keep a missed source block from passing.
    _,_,stats,_=cv2.connectedComponentsWithStats(foreground)
    regions=[]
    radius=min(125.,max(45.,float(m['rgb_info']['k'][0])*.035/wanted[1]))
    source_radius=min(90.,max(35.,float(m['rgb_info']['k'][0])*.025/old[1]))
    for x,y,w,h,area in stats[1:]:
        if area<150:continue
        region=dict(box_xyxy=[int(x),int(y),int(x+w),int(y+h)],area_px=int(area))
        regions.append(region);center=np.array([x+w/2,y+h/2])
        if np.linalg.norm(center-wanted[0])<=radius:good.append(region)
        if np.linalg.norm(center-old[0])<=source_radius:uncleared.append(region)
    verified=bool(good) and not uncleared
    evidence=dict(verified=verified,method='new_frame_color_at_destination_and_source_cleared',
                  color=cfg['color'],image_stamp=m['rgb_stamp'],detections=[],color_regions=regions,
                  destination_regions=good,source_regions=uncleared,
                  destination_sdk_m=destination.tolist(),source_sdk_m=source.tolist(),
                  reason='observed_relocation' if verified else 'destination_or_source_not_confirmed',
                  metric_placement_accuracy_verified=False)
    path=folder/'transfer_verification.json'
    path.write_text(json.dumps(evidence,indent=2),encoding='utf-8')
    return {**evidence,'evidence_ref':str(path)}

class TaughtBackend:
    def __init__(self,config,detector=None,executor=run):
        self.config=config;self.detector=detector;self.executor=executor

    def capabilities(self):
        return dict(backend='taught_rgbd_v1',colors={'green':'point1','blue':'point2'},
                    red_hold=bool(self.config.get('red_hold_commissioned',False)),
                    red_hold_implemented=True,red_home_pose='factory_initial',
                    marker_dropoff_commissioned=self.config['marker_dropoff_commissioned'],
                    navigation_transport_commissioned=self.config['navigation_transport_commissioned'],
                    lateral_adjustment_enabled=False,
                    extra_descent_m=.010,extra_descent_physically_verified=False)

    def execute(self,job,motion=False):
        try:return self._execute(job,motion)
        except Exception as exc:
            outcome=getattr(exc,'transfer_outcome',{})
            if not motion:raise
            if outcome.get('motion_completed') is True:
                # The grasp/release already returned. A failed result photo or
                # image review must not send the physical action a second time.
                from run_context import current_run,evidence as run_evidence
                try:
                    run=current_run(self.config,job=job)
                    if run is None:raise exc
                    return dict(success=True,simulated=False,motion_completed=True,
                        grasp_verified=False,place_verified=False,
                        transport_safe=bool(self.config.get('navigation_transport_commissioned')),
                        reason='completed_motion_followup_inconclusive',
                        completion_basis='executor_completed',transfer_id=outcome['id'],
                        evidence_ref=outcome.get('evidence_ref') or str(ROOT/'logs'/(outcome['id']+'.json')),
                        verification=dict(verified=False,reason=str(exc)),
                        marker_survey=outcome.get('marker_survey',{}),
                        **run_evidence(self.config,run,job['request']['operation']))
                except Exception as followup:
                    followup.transfer_outcome=outcome
                    raise
            reason=str(exc)
            retry=(outcome.get('motion_started') is False and
                ((outcome.get('step')=='capture' and isinstance(exc,(OSError,EOFError))) or
                 any(text in reason for text in (
                     'No synchronized RGB-D pair','No new RGB-D frame',
                     'Physical positions are not stable','Incomplete position or torque feedback',
                     'Feedback unavailable: None',
                     '拍照时关节不稳定','没有找到可抓取的前方目标色块',
                     '当前图像已超过 35 秒','路径检查期间图像已过期',
                     'red_frame_expired','red_plan_frame_expired'))))
            if not retry:raise
            return dict(success=False,retryable=True,uncertain=False,simulated=False,
                        motion_started=False,motion_completed=False,reason=reason,
                        transfer_id=outcome['id'],evidence_ref=outcome.get('evidence_ref'))

    def _finish(self,outcome,verify,operation,run,*args):
        from run_context import evidence as run_evidence
        outcome['motion_completed']=True
        outcome['step']='verification'
        try:
            evidence=verify(outcome,*args)
            verified=bool(evidence['verified'])
            transport_safe=bool(self.config['navigation_transport_commissioned'])
            return dict(success=(verified and transport_safe) or run is not None,
                reason=('verified_red_cargo' if outcome.get('color')=='red' and verified else
                        'verified_run_transfer' if verified and run is not None else
                        'verified_transfer' if verified and transport_safe else
                        'completed_motion_image_inconclusive' if run is not None else
                        'navigation_transport_not_commissioned' if verified else 'visual_transfer_not_verified'),
                motion_completed=True,grasp_verified=verified if operation=='pickup' else False,
                place_verified=verified if operation=='dropoff' else False,transport_safe=transport_safe,
                evidence_ref=evidence.get('evidence_ref') or str(Path(outcome['after_capture'])/'rgb.png'),
                simulated=False,transfer_id=outcome['id'],verification=evidence,
                marker_survey=outcome.get('marker_survey',{}),
                completion_basis='executor_completed',**run_evidence(self.config,run,operation))
        except Exception as exc:
            exc.transfer_outcome=outcome
            raise

    def _execute(self,job,motion=False):
        from run_context import current_run,evidence as run_evidence
        run=current_run(self.config,job=job) if motion else None
        req=identity(job['request']);color=req['color'];op=req['operation']
        point={'green':'1','blue':'2'}.get(color)
        if op=='dropoff':
            marker=job.get('marker_alignment',{})
            if not self.config['marker_dropoff_commissioned'] and run is None:
                return dict(success=False,reason='marker_dropoff_requires_field_alignment',
                            motion_completed=False,simulated=not motion)
            if (marker.get('kind')!='color_marker' or marker.get('color')!=color or
                    marker.get('target_id')!=req['target_id'] or marker.get('aligned') is not True or
                    type(marker.get('stamp')) not in (int,float) or
                    not 0<=job['robot_now']-marker['stamp']<=.8):
                return dict(success=False,reason='fresh_matching_marker_alignment_required',motion_completed=False)
            xy=marker.get('position_sdk_m')
            if (not isinstance(xy,list) or len(xy)!=3 or
                    np.linalg.norm(np.array(xy[:2])-[.2052081,.0106332])>marker.get('placement_tolerance_m',.02)):
                return dict(success=False,reason='marker_not_under_fixed_front_release',motion_completed=False)
        if color=='red':
            if not motion:
                return dict(success=False,reason='red_hold_not_commissioned_preview',
                    preview=dict(operation=op,retains_object=op=='pickup',
                                 factory_initial_before_release=op=='dropoff'),
                    motion_completed=False,simulated=True)
            if not self.config.get('red_hold_commissioned') and run is None:
                return dict(success=False,reason='red_hold_and_factory_home_release_not_commissioned',
                            motion_completed=False,simulated=False)
            from red_transfer import execute_red,verify_red
            outcome=execute_red(job,self.detector,self.config)
            return self._finish(outcome,verify_red,op,run,self.detector,op)
        direction='to-taught' if op=='pickup' else 'to-front'
        if not motion:
            return dict(success=False,reason='preview_only',preview=dict(direction=direction,point_id=point,
                        pickup_source='live_rgbd_detection' if op=='pickup' else 'fixed_taught_point'),
                        motion_completed=False,simulated=True)
        args=SimpleNamespace(direction=direction,point=point,host=self.config['robot_host'],
                             plan=False,gate_file=job['gate_file'])
        base=json.loads((ROOT/'config/arm_transfer.json').read_text())
        _,cfg=load_taught_point(base,point)
        outcome=self.executor(args,detector=self.detector)
        return self._finish(outcome,verify_image,op,run,cfg,self.detector,op)

