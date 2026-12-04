"""Bounded native-plan probes for cruise waypoints; no velocity publishing."""
from dataclasses import replace
import math
from .grid import Goal


def route_quality(path):
    if not path or any(len(p)!=3 or not all(math.isfinite(v) for v in p) for p in path):
        return None
    length=sum(math.dist(a[:2],b[:2]) for a,b in zip(path,path[1:]))
    chord=math.dist(path[0][:2],path[-1][:2])
    # A preference for seeking a better endpoint, not a motion veto.
    limit=max(1.2,2.2*chord)
    return dict(length=length,chord=chord,limit=limit,acceptable=length<=limit)


def probe_candidates(grid,lane,pose,preferred,visited=()):
    """Original target first, then known-center fan points with forward bias.

    These are suggestions, not collision certificates. Native SE2 planning
    still validates routes; existing DWB and collision monitor remain in place.
    """
    candidates=[preferred];ranked=[]
    origin_s,_=lane.project(*pose[:2])
    for distance in (.60,.40):
        for offset in (0.,-math.pi/6,math.pi/6,-math.pi/3,math.pi/3):
            angle=pose[2]+offset
            x,y=pose[0]+distance*math.cos(angle),pose[1]+distance*math.sin(angle)
            if not lane.contains(x,y) or not 0<=grid.value_at(x,y)<99:continue
            along,lateral=lane.project(x,y);advance=along-origin_s
            if advance<-.05:continue
            reuse=max((max(0.,1-math.hypot(x-a,y-b)/.25) for a,b in visited),default=0.)
            score=3*advance-.8*abs(lateral)-2.5*abs(offset)-.4*reuse
            ranked.append((score,Goal(x,y,math.remainder(angle,2*math.pi),((pose[0],pose[1]),(x,y)))))
    for _,goal in sorted(ranked,key=lambda row:row[0],reverse=True):
        if any(math.hypot(goal.x-g.x,goal.y-g.y)<.08 and
               abs(math.remainder(goal.yaw-g.yaw,2*math.pi))<.15 for g in candidates):continue
        candidates.append(goal)
    return candidates


class RouteProbe:
    """One outstanding ComputePathToPose, bounded retries, cancel-before-accept.

    A request adapter and a path assessor keep ROS messages out of this state
    machine. No result can authorize navigation after cancellation or expiry.
    """
    def __init__(self,client,request,assess,log=lambda row:None):
        self.client,self.request,self.assess,self.log=client,request,assess,log
        self.record=None;self.queue=[];self.fallback_queue=[];self.ready=None;self.running=False
        self.approved_response=None
        self.started=0.;self.now=0.;self.failure=None;self._serial=0
        self.blocked=False
        self.best=None

    @property
    def busy(self):return not self.blocked and (self.running or self.record is not None)

    def begin(self,candidates,start,now):
        if self.blocked or self.busy or self.ready is not None:return False
        # Prefer normal routes. If every normal candidate fails, let the
        # installed tight-turn planner participate before declaring no route.
        self.queue=[(g,'GridBased') for g in candidates]
        self.fallback_queue=[(g,'TightTurn') for g in candidates]
        self.start=tuple(start);self.started=now;self.running=True;self.failure=None
        self.best=None
        return True

    def cancel(self):
        self.running=False;self.queue=[];self.fallback_queue=[];self.ready=None
        self.approved_response=None
        if self.record is not None:
            self.record['discard']=True
            self._cancel_handle(self.record)

    def _cancel_handle(self,record):
        if record.get('handle') is not None and not record.get('cancel_sent'):
            record['cancel_sent']=True
            try:record['handle'].cancel_goal_async()
            except Exception as exc:self.log(dict(event='cancel_error',error=str(exc)))

    def _accepted(self,record,future):
        try:
            handle=future.result()
            if not handle.accepted:
                record['response']=None;record['finished']=True;return
            record['handle']=handle
            handle.get_result_async().add_done_callback(lambda f:self._finished(record,f))
            if record['discard']:self._cancel_handle(record)
        except Exception as exc:
            record['finished']=True;record['response']=None
            self.log(dict(event='accept_error',error=str(exc)))

    def _finished(self,record,future):
        try:
            value=future.result()
            record['status']=value.status
            record['response']=value.result.path if value.status==4 else None
        except Exception as exc:
            record['response']=None;self.log(dict(event='result_error',error=str(exc)))
        record['finished']=True

    def tick(self,now):
        self.now=now
        if self.running and now-self.started>10.:
            best=self.best
            self.failure='route_probe_budget_exhausted';self.cancel()
            if best:self._approve(best)
        record=self.record
        if record is not None:
            if not record['finished']:
                if now-record['sent']>3.:
                    record['discard']=True;self._cancel_handle(record)
                if now-record['sent']>6.:
                    self.failure='route_probe_transport_timeout';self.running=False;self.blocked=True
                return
            self.record=None
            if self.running and not record['discard'] and record['response'] is not None:
                try:path=self.assess(record['response'],record['goal'])
                except Exception as exc:
                    path=None;self.log(dict(event='assessment_error',error=str(exc)))
                if path:
                    goal=replace(record['goal'],path=tuple((p[0],p[1]) for p in path))
                    quality=route_quality(path)
                    score=(quality['length']/max(quality['chord'],.05),quality['length'])
                    candidate=(score,goal,record['planner'],record['response'],quality)
                    if self.best is None or score<self.best[0]:self.best=candidate
                    if quality['acceptable']:
                        self._approve(candidate);return
                    self.log(dict(event='seeking_shorter_endpoint',goal=[goal.x,goal.y,goal.yaw],**quality))
            self.log(dict(event='rejected',planner=record['planner'],status=record.get('status'),goal=[record['goal'].x,record['goal'].y,record['goal'].yaw],discarded=record['discard']))
        if not self.running:return
        if not self.queue:
            if self.best:
                self._approve(self.best);return
            if self.fallback_queue:
                self.queue,self.fallback_queue=self.fallback_queue,[]
                self.log(dict(event='trying_tight_turn_fallback'))
            else:
                self.running=False;self.failure='no_native_route';return
        if not self.client.server_is_ready():return
        goal,planner=self.queue.pop(0)
        self._serial+=1
        record=dict(goal=goal,planner=planner,sent=now,handle=None,finished=False,
                    response=None,discard=False,cancel_sent=False,serial=self._serial)
        self.record=record
        try:
            self.client.send_goal_async(self.request(goal,planner,self.start)).add_done_callback(lambda f:self._accepted(record,f))
        except Exception as exc:
            record['finished']=True;self.log(dict(event='send_error',error=str(exc)))

    def take_result(self):
        value,self.ready=self.ready,None
        return value

    def _approve(self,candidate):
        _,goal,planner,response,quality=candidate
        self.ready=(goal,planner);self.running=False;self.queue=[];self.fallback_queue=[];self.failure=None
        self.approved_response=response
        self.log(dict(event='accepted',planner=planner,goal=[goal.x,goal.y,goal.yaw],**quality))

    def revalidate(self,goal):
        try:return bool(self.approved_response is not None and self.assess(self.approved_response,goal))
        except Exception as exc:
            self.log(dict(event='revalidation_error',error=str(exc)));return False
