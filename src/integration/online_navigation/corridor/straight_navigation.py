"""Fixed-heading Mecanum search/approach; no ROS or global path planner."""
import math


class StraightNavigation:
    def __init__(self,settings,pose,stationary,publish):
        self.cfg=settings;self.pose=pose;self.stationary=stationary;self.publish=publish
        self.state='IDLE';self.error=None;self.kind='search';self._goal=None
        self._result=None;self._still_since=None;self._heading=0.
        self.route=();self._waypoints=[]
        self._settled=True

    @property
    def idle(self):return self.state=='IDLE'

    @property
    def active(self):return self.state=='ACTIVE'

    @property
    def remaining_route(self):return tuple(self._waypoints)

    def server_is_ready(self):return True

    def send(self,request,now):
        if not self.idle:return False
        p=request.pose.pose
        self._goal=(p.position.x,p.position.y)
        self._heading=2*math.atan2(p.orientation.z,p.orientation.w)
        # Routes begin at the current pose/cell. Its center can be behind the
        # chassis; returning to it on every replan prevents forward progress.
        self._waypoints=list(self.route[1:])
        self.state='ACTIVE';self._result=None
        self._settled=False
        return True

    def replace(self,request,now):
        if self.state=='CANCELING':return False
        self.state='IDLE'
        return self.send(request,now)

    def cancel(self,now):
        self.publish(0.,0.,0.)
        if self.state!='CANCELING' and not self._settled:
            self.state='CANCELING';self._goal=None;self._still_since=None
        return not self.idle

    def tick(self,now):
        if self.state=='CANCELING':
            self.publish(0.,0.,0.)
            stopped,sample=self.stationary()
            if not stopped:self._still_since=None
            elif self._still_since is None:self._still_since=sample
            elif sample-self._still_since>=self.cfg.settle_seconds:
                self.state='IDLE';self._result='CANCELED';self._settled=True
            return
        if not self.active:
            self.publish(0.,0.,0.);return
        x,y,heading=self.pose();dx,dy=self._goal[0]-x,self._goal[1]-y
        distance=math.hypot(dx,dy)
        remaining=math.cos(self._heading)*dx+math.sin(self._heading)*dy
        if (remaining<=self.cfg.approach_goal_tolerance if self.kind=='search' and not self.route
                else distance<=self.cfg.approach_goal_tolerance):
            self.state='IDLE';self._result='SUCCEEDED';self.publish(0.,0.,0.);return
        while self._waypoints and math.hypot(self._waypoints[0][0]-x,self._waypoints[0][1]-y)<.005:
            self._waypoints.pop(0)
        if self._waypoints:
            dx,dy=self._waypoints[0][0]-x,self._waypoints[0][1]-y
            distance=math.hypot(dx,dy)
        c,s=math.cos(heading),math.sin(heading)
        limit=self.cfg.max_linear if self.kind=='search' else min(self.cfg.max_linear,.10)
        if self.kind in ('pickup_search','dropoff_search'):limit=min(limit,.08)
        speed=min(limit,2*distance)
        self.publish(speed*(c*dx+s*dy)/distance,speed*(-s*dx+c*dy)/distance,0.)

    def take_result(self):
        result,self._result=self._result,None
        return result

    def destroy(self):self.publish(0.,0.,0.)
