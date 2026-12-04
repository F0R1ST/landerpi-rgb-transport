"""Pure pipeline replay with variable target placement; no ROS or hardware."""
import random
import unittest

from corridor.flow import FlowDriver
from corridor.grid import Corridor
from corridor.mission import Mission
from corridor.settings import Settings
from corridor.visual_targets import TargetTracker, parse_observation, approach_goal
from test_visual_targets import observation


class VisualReplayTests(unittest.TestCase):
    def test_random_positions_both_relative_stops_pause_and_match_color(self):
        rng=random.Random(20261103)
        for case in range(12):
            pick=rng.uniform(.7,1.3);drop=rng.uniform(2.,3.1)
            cfg=Settings.from_dict(dict(visual_targets_required=True,robot_length=.3,
                robot_width=.2,half_width=.2,clearance_margin=.02,length=3.5))
            mission=Mission(cfg,'session');mission.start(0.)
            tracker=TargetTracker(cfg)
            driver=FlowDriver(dict(arrival_source='external',work_mode='pause_placeholder',
                pickup_pause_seconds=.3,dropoff_pause_seconds=.3,run_timeout_seconds=240.),'session')
            x=0.;stops={};requested=set();color=('red','green','blue')[case%3]
            for i in range(1,2400):
                now=i*.1;op=mission.operation
                if mission.motion_requested:
                    tracker.set_operation(op)
                    tx=pick if op=='pickup' else drop
                    value=observation(op,color,'block' if op=='pickup' else 'ring',now)
                    value['position']['x']=tx
                    obs=parse_observation(value,'session',op,now,cfg)
                    if tracker.receive(obs,(tx,0.),now,now):
                        rx,ry=tracker.relative((x,0,0))
                        if mission.observe(op,rx,ry,now,now,target_key=(obs.color,obs.target_id),
                                           target_confirmed=tracker.ready):
                            stops[op]=(x,rx)
                    if mission.motion_requested:
                        if tracker.mode(now)=='SEARCHING':x+=cfg.max_linear*.1
                        elif tracker.mode(now)=='APPROACHING':
                            goal=approach_goal(tracker.xy,(x,0,0),Corridor(0,0,0,3.5,.2,.5),cfg,op)
                            if goal:x+=min(cfg.max_linear*.1,max(0,goal.x-x))
                mission.tick(now,True,not mission.motion_requested,True,sample_time=now)
                if mission.request:
                    mission.request.update(color=tracker.selected_color,target_id=tracker.target_id)
                    requested.add(mission.request['operation'])
                result=driver.update(dict(session_id='session',state=mission.state,
                    progress_m=x,request=mission.request),now).get('result')
                if result:mission.result(result,now)
                if mission.state=='COMPLETE':break
            self.assertEqual(mission.state,'COMPLETE',f'case {case}: {pick}, {drop}')
            self.assertEqual(requested,{'pickup','dropoff'})
            self.assertLessEqual(stops['pickup'][1],cfg.pickup_distance)
            self.assertLessEqual(stops['dropoff'][1],cfg.dropoff_distance)
            self.assertGreater(stops['dropoff'][0],stops['pickup'][0])
            self.assertEqual(tracker.selected_color,color)

    def test_missing_observations_never_complete_even_beyond_old_stop_distances(self):
        cfg=Settings();mission=Mission(cfg,'session');mission.start(0.)
        flow=FlowDriver(dict(arrival_source='external',work_mode='pause_placeholder',
            pickup_pause_seconds=3.,dropoff_pause_seconds=3.,run_timeout_seconds=240.),'session')
        for now in (1.,10.,100.):
            self.assertEqual(flow.update(dict(session_id='session',state=mission.state,
                progress_m=3.2,request=mission.request),now),{})
            self.assertEqual(mission.state,'TO_PICKUP')
        mission.tick(241.,True,False,True)
        self.assertEqual(mission.state,'FAULT')


if __name__=='__main__':unittest.main()
