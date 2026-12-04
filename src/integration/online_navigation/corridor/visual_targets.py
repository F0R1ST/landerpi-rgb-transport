"""Vision interface, stable identity tracking and target-relative Nav2 goals.

This module consumes observations. It does not detect objects in images.
"""
from dataclasses import dataclass
import math

from .grid import Goal


@dataclass(frozen=True)
class Observation:
    operation: str
    color: str
    target_id: str
    stamp: float
    sec: int
    nanosec: int
    frame_id: str
    position: tuple


def parse_observation(value, session_id, operation, ros_now, cfg):
    """Reject malformed, old, ambiguous or wrong-stage visual observations."""
    try:
        if (not isinstance(value, dict) or operation not in ('pickup', 'dropoff') or
                value['session_id'] != session_id or value['operation'] != operation or
                value['kind'] != {'pickup': 'color_block', 'dropoff': 'concentric_target'}[operation] or
                value['color'] not in ('red', 'green', 'blue')):
            raise ValueError('Wrong visual session, stage, kind or color')
        identity=value['target_id'];frame=value['header']['frame_id']
        if any(not isinstance(s,str) or not s.strip() or len(s)>128 for s in (identity,frame)):
            raise ValueError('target_id and frame_id must be nonempty bounded strings')
        sec=value['header']['stamp']['sec'];ns=value['header']['stamp']['nanosec']
        if type(sec) is not int or type(ns) is not int or sec<0 or not 0<=ns<1_000_000_000:
            raise ValueError('Invalid ROS source timestamp')
        stamp=sec+ns*1e-9
        if stamp<=0 or not 0<=ros_now-stamp<=cfg.vision_timeout:
            raise ValueError('Visual observation is stale or in the future')
        position=tuple(value['position'][k] for k in ('x','y','z'))
        confidence=value['confidence']
        if any(type(x) not in (float,int) or not math.isfinite(x) for x in (*position,confidence)):
            raise ValueError('Position/confidence must be finite numeric values')
        if not cfg.visual_min_confidence<=confidence<=1:
            raise ValueError('Visual confidence too low')
        return Observation(operation,value['color'],identity,stamp,sec,ns,frame,position)
    except (KeyError,TypeError,AttributeError) as exc:
        raise ValueError('Incomplete visual observation') from exc


class TargetTracker:
    def __init__(self,cfg):
        self.cfg=cfg
        self.selected_color=None
        self.operation=None
        self.set_operation(None)

    def set_operation(self,operation):
        if operation == self.operation and hasattr(self,'confirmed'):
            return
        self.operation=operation
        self.confirmed=False
        self.target_id=self.color=self.xy=None
        self.last_sample=self.last_source=float('-inf')
        self.count=0
        self.ready=False

    def receive(self,obs,xy,sample,now):
        """Return acceptance; readiness is separate so arrival can count the same frames."""
        if (obs.operation!=self.operation or obs.stamp<=self.last_source or
                not 0<=now-sample<=self.cfg.vision_timeout or
                not all(math.isfinite(x) for x in xy)):
            return False
        if self.operation=='dropoff' and obs.color!=self.selected_color:
            return False
        same=obs.target_id==self.target_id and obs.color==self.color
        close=self.xy is None or math.hypot(xy[0]-self.xy[0],xy[1]-self.xy[1])<=self.cfg.visual_position_jump
        if self.confirmed and (not same or not close):
            return False
        if not same or not close or sample-self.last_sample>self.cfg.detection_gap:
            self.count=0
        self.target_id,self.color,self.xy=obs.target_id,obs.color,xy
        self.last_sample,self.last_source=sample,obs.stamp
        self.count+=1
        self.ready=self.count>=self.cfg.confirmation_frames
        if self.ready:
            self.confirmed=True
            if self.operation=='pickup':self.selected_color=self.color
        return True

    def mode(self,now,search_on_loss=True):
        if search_on_loss and now-self.last_sample>self.cfg.vision_timeout:
            # Reacquire from fresh observations instead of holding a lost lock.
            self.target_id=self.color=self.xy=None
            self.count=0
            self.ready=self.confirmed=False
            if self.operation=='pickup':self.selected_color=None
        if not self.confirmed:
            if self.target_id is None:return 'SEARCHING'
            return 'CONFIRMING'
        if not self.ready or not 0<=now-self.last_sample<=self.cfg.vision_timeout:
            return 'APPROACH_LAST'
        return 'APPROACHING'

    def relative(self,pose):
        dx,dy=self.xy[0]-pose[0],self.xy[1]-pose[1]
        c,s=math.cos(pose[2]),math.sin(pose[2])
        return c*dx+s*dy,-s*dx+c*dy


def approach_goal(target,pose,lane,cfg,operation):
    """Stop short of the observed target, without leaving the lane or reversing.

    Nav2 remains responsible for validating the path and footprint collisions.
    A small inward margin lets its goal tolerance coexist with visual stopping.
    """
    ts,tl=lane.project(*target)
    ps,_=lane.project(*pose[:2])
    half_w=(cfg.robot_width/2 if cfg.robot_width else cfg.robot_radius)+cfg.clearance_margin
    half_l=(cfg.robot_length/2 if cfg.robot_length else cfg.robot_radius)+cfg.clearance_margin
    lateral=max(-lane.half_width+half_w,min(lane.half_width-half_w,tl)) if lane.enforce_width else tl
    offset=tl-lateral
    stop=cfg.pickup_distance if operation=='pickup' else cfg.dropoff_distance
    desired=stop-cfg.approach_stop_margin
    if abs(offset)>min(cfg.target_lateral_window,desired) or not lane.contains(*target):
        return None
    along=ts-math.sqrt(desired*desired-offset*offset)
    if along<=ps or along>lane.length-half_l or along< -lane.back_margin+half_l:
        return None
    c,s=math.cos(lane.yaw),math.sin(lane.yaw)
    gx,gy=lane.x+c*along-s*lateral,lane.y+s*along+c*lateral
    travel=math.hypot(gx-pose[0],gy-pose[1])
    if travel>cfg.goal_step:
        scale=cfg.goal_step/travel
        gx,gy=pose[0]+(gx-pose[0])*scale,pose[1]+(gy-pose[1])*scale
    return Goal(gx,gy,lane.yaw,())
