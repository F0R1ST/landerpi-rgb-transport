"""Three-color cargo policy; no ROS imports or physical commands."""
from .mission import Mission
from .visual_targets import TargetTracker
from .grid import Goal
import math

class BatchMission(Mission):
    def __init__(self,*args,resume=None,**kwargs):
        if resume:kwargs['session_id']=resume['session_id']
        super().__init__(*args,**kwargs)
        resume=resume or {}
        self.stored=set(resume.get('stored',[]));self.delivered=set(resume.get('delivered',[]))
        self.red_held=bool(resume.get('red_held',False))
        self.pickup_origin=None
        self.pickup_side=1
        self.dropoff_origin=None
        self.dropoff_side=1
        self.marker_positions={};self.dropoff_color=None;self.searched_markers=set()
        # Keep the usual near-target resume unless the operator moved to start.
        self.resume_near_dropoff=bool(resume.get('near_dropoff',self.red_held or self.delivered))

    def pickup_search_goal(self,pose,lane,turn_at_edge=True):
        """Sweep the pickup row, never cruise ahead with an incomplete load."""
        if self.operation!='pickup' or not self.stored:return None
        if self.pickup_origin is None:self.pickup_origin=pose[:2]
        c,s=math.cos(lane.yaw),math.sin(lane.yaw)
        x,y=self.pickup_origin
        side=(pose[0]-x)*(-s)+(pose[1]-y)*c
        if turn_at_edge and abs(.2*self.pickup_side-side)<=self.cfg.approach_goal_tolerance:
            self.pickup_side=-self.pickup_side
        target=(x-s*.2*self.pickup_side,y+c*.2*self.pickup_side)
        return Goal(*target,lane.yaw,())

    @property
    def dropoff_searching(self):
        return self.operation=='dropoff' and bool(self.delivered or self.resume_near_dropoff or self.dropoff_origin is not None)

    def dropoff_search_goal(self,pose,lane,turn_at_edge=True):
        """Sweep the delivery row at +/-40cm after a release or loaded resume."""
        if not self.dropoff_searching:return None
        if self.dropoff_origin is None:self.dropoff_origin=pose[:2]
        c,s=math.cos(lane.yaw),math.sin(lane.yaw)
        self.choose_marker(pose)
        color=self.dropoff_color
        if not turn_at_edge and color is not None and color not in self.searched_markers:
            self.searched_markers.add(color)
            self.dropoff_origin=pose[:2]
        if color is not None and color not in self.searched_markers:
            tx,ty=self.marker_positions[color];x,y=self.dropoff_origin
            lateral=(tx-x)*(-s)+(ty-y)*c
            target=(x-s*lateral,y+c*lateral)
            if math.hypot(target[0]-pose[0],target[1]-pose[1])>self.cfg.approach_goal_tolerance:
                return Goal(*target,lane.yaw,())
            self.searched_markers.add(color)
            self.dropoff_origin=target;self.dropoff_side=1
        x,y=self.dropoff_origin
        side=(pose[0]-x)*(-s)+(pose[1]-y)*c
        if turn_at_edge and abs(.4*self.dropoff_side-side)<=self.cfg.approach_goal_tolerance:
            self.dropoff_side=-self.dropoff_side
        return Goal(x-s*.4*self.dropoff_side,y+c*.4*self.dropoff_side,lane.yaw,())

    def choose_marker(self,pose):
        if self.red_held:return
        if self.dropoff_color in self.stored:return
        recorded=self.stored & self.marker_positions.keys()
        self.dropoff_color=(min(recorded,key=lambda color:
            math.hypot(self.marker_positions[color][0]-pose[0],self.marker_positions[color][1]-pose[1]))
            if recorded else None)

    def remember_markers(self,survey):
        x,y,yaw=survey['base_pose'];c,s=math.cos(yaw),math.sin(yaw)
        for color,point in survey['positions_sdk_m'].items():
            dx,dy=point[0]-.2052081,point[1]-.0106332
            self.marker_positions[color]=(x+c*dx-s*dy,y+s*dx+c*dy)

    def start(self,now):
        if not super().start(now):return False
        if self.delivered=={'red','green','blue'}:self._enter('COMPLETE',now)
        elif self.red_held or self.delivered:self._enter('TO_DROPOFF',now)
        return True

    def eligible(self,operation):
        if operation=='pickup':
            missing={'green','blue'}-self.stored
            return missing if missing else ({'red'} if not self.red_held else set())
        if operation=='dropoff':
            if self.red_held:return {'red'}
            if self.dropoff_color in self.stored:return {self.dropoff_color}
            return set(self.stored)
        return set()

    def result(self,message,now):
        color=message.get('color') if isinstance(message,dict) else None
        operation=self.operation
        if color not in self.eligible(operation):return False
        if not super().result(message,now):return False
        if not message.get('success'):return True
        if operation=='pickup':
            if color=='red':self.red_held=True
            else:self.stored.add(color)
            self._enter('TO_DROPOFF' if self.red_held else 'TO_PICKUP',now)
        else:
            if message.get('marker_survey'):self.remember_markers(message['marker_survey'])
            if color=='red':self.red_held=False
            else:self.stored.remove(color)
            self.delivered.add(color)
            self.dropoff_color=None
            self._enter('COMPLETE' if self.delivered=={'red','green','blue'} else 'TO_DROPOFF',now)
        return True

    def inventory(self):
        return {'stored':sorted(self.stored),'red_held':self.red_held,
                'delivered':sorted(self.delivered),'eligible':sorted(self.eligible(self.operation))}

class BatchTargetTracker(TargetTracker):
    def __init__(self,cfg,mission):
        self.mission=mission
        super().__init__(cfg)

    def receive(self,obs,xy,sample,now):
        if obs.color not in self.mission.eligible(obs.operation):return False
        if obs.operation=='dropoff' and not self.confirmed:self.selected_color=obs.color
        return super().receive(obs,xy,sample,now)
