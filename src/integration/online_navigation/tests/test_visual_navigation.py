"""Offline coordinator tests; ROS transport is explicitly stubbed, not simulated."""
import importlib.util
from dataclasses import replace
import json
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from corridor.grid import Corridor, Grid, Goal
from corridor.mission import Mission, ObservationClock
from corridor.settings import Settings
from corridor.visual_targets import parse_observation
from test_visual_targets import observation


def load_coordinator():
    def module(name,**values):
        m=ModuleType(name);m.__dict__.update(values);return m
    class PoseStamped:
        def __init__(self):
            self.header=NS(frame_id='',stamp=None)
            self.pose=NS(position=NS(x=0.,y=0.),orientation=NS(z=0.,w=1.))
    class PointStamped:
        def __init__(self):
            self.header=NS(frame_id='',stamp=NS(sec=0,nanosec=0))
            self.point=NS(x=0.,y=0.,z=0.)
    modules={
        'rclpy':module('rclpy'), 'rclpy.action':module('rclpy.action',ActionClient=object),
        'rclpy.node':module('rclpy.node',Node=object),
        'rclpy.qos':module('rclpy.qos',qos_profile_sensor_data=None),
        'rclpy.time':module('rclpy.time',Time=object),
        'geometry_msgs.msg':module('geometry_msgs.msg',PointStamped=PointStamped,PoseStamped=PoseStamped),
        'nav_msgs.msg':module('nav_msgs.msg',OccupancyGrid=object,Odometry=object),
        'nav2_msgs.action':module('nav2_msgs.action',NavigateToPose=NS(Goal=lambda:NS())),
        'sensor_msgs.msg':module('sensor_msgs.msg',LaserScan=object),
        'std_msgs.msg':module('std_msgs.msg',String=object),
        'std_srvs.srv':module('std_srvs.srv',Trigger=object),
        'tf2_ros':module('tf2_ros',Buffer=object,TransformListener=object),
        'tf2_geometry_msgs':module('tf2_geometry_msgs'),
        'corridor.ros_common':module('corridor.ros_common',LATCHED=None,configure=None,
                                    seconds=None,yaw=None,json_message=lambda x:x,run=None)}
    spec=importlib.util.spec_from_file_location('corridor.coordinator_under_test',Path(__file__).parents[1]/'corridor/node.py')
    m=importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules,modules):spec.loader.exec_module(m)
    return m


class Navigation:
    def __init__(self):
        self.idle=False;self.active=True;self.state='ACTIVE';self.error=None
        self.result=None;self.sent=[];self.cancels=0
    def tick(self,now):pass
    def take_result(self):
        result,self.result=self.result,None;return result
    def cancel(self,now):
        if not self.idle:self.active=False;self.state='CANCELING';self.cancels+=1
    def send(self,request,now):
        self.sent.append(request);self.idle=False;self.active=True;self.state='ACTIVE';return True
    def terminal(self,result):
        self.result=result;self.idle=True;self.active=False;self.state='IDLE'


class VisualCoordinatorTests(unittest.TestCase):
    def setUp(self):
        from corridor.visual_targets import TargetTracker
        self.module=load_coordinator();n=self.module.CorridorNode.__new__(self.module.CorridorNode)
        self.n=n
        n.cfg=Settings.from_dict(dict(visual_targets_required=True,live_costmap_navigation=True,
            robot_length=.3,robot_width=.2,clearance_margin=.02,half_width=.2,length=3.5))
        n.mission=Mission(n.cfg,'session');n.mission.start(0.)
        n.tracker=TargetTracker(n.cfg);n.tracker.set_operation('pickup')
        n.observation_clock=ObservationClock(.5)
        n.lane=Corridor(0,0,0,3.5,.2,.5)
        n.grid=Grid(80,40,.05,-1,-1,0,(0,)*3200)
        n.nav=Navigation();n.last_goal=Goal(.75,0,0,());n.last_goal_kind='search'
        n.last_target_xy=None
        n.goal_origin=(0.,0.);n.goal_sent_at=0.
        n.visited=[];n.failed_goals=[];n.failures=0;n.no_goal_since=None;n.map_ready_at=0;n.next_plan_at=0
        n.odom=None;n.odom_at=0;n.odom_sample_at=0
        n.last_status=n.last_request=0;n.motion=False;n.run_token='test'
        n.client=NS(server_is_ready=lambda:True)
        n.health=lambda now:((0.,0.,0.),'')
        n.healthy_reason=''
        n.pose=lambda:(0.,0.,0.)
        n.get_logger=lambda:Mock()
        n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=10_000_000_000,to_msg=lambda:None))
        n.status_pub=Mock();n.request_pub=Mock();n.permit_pub=Mock();n.goal_pub=Mock()

    def confirm(self,start=1.,xy=(1.,0.)):
        for t in (start,start+.1,start+.2):
            obs=parse_observation(observation(stamp=t),'session','pickup',t,self.n.cfg)
            self.n.tracker.receive(obs,xy,t,t)

    def tick(self,now):
        with patch.object(self.module.time,'monotonic',return_value=now):self.n.tick()

    def test_acquisition_cancels_search_then_plans_target_relative_goal(self):
        self.confirm();self.tick(1.2)
        self.assertGreater(self.n.nav.cancels,0)
        self.assertFalse(self.n.permit_pub.publish.call_args.args[0]['enabled'])
        self.n.nav.terminal('CANCELED');self.tick(1.25)
        self.assertEqual(self.n.failures,0)
        self.assertEqual(len(self.n.nav.sent),1)
        self.assertAlmostEqual(self.n.nav.sent[0].pose.pose.position.x,.65)
        self.assertEqual(self.n.last_goal_kind,'approach')

    def test_first_frame_stops_then_unconfirmed_loss_resumes_search(self):
        n=self.n
        obs=parse_observation(observation(stamp=1.),'session','pickup',1.,n.cfg)
        n.tracker.receive(obs,(1.,0.),1.,1.)
        self.tick(1.)
        self.assertGreater(n.nav.cancels,0)
        self.assertFalse(n.permit_pub.publish.call_args.args[0]['enabled'])
        n.nav.terminal('CANCELED')
        self.tick(1.1)
        self.assertFalse(n.nav.sent)
        self.assertFalse(n.permit_pub.publish.call_args.args[0]['enabled'])
        self.tick(3.)
        self.assertEqual(len(n.nav.sent),1)
        self.assertEqual(n.last_goal_kind,'search')
        self.assertTrue(n.permit_pub.publish.call_args.args[0]['enabled'])
        self.assertIsNone(n.tracker.target_id)
        self.confirm(start=3.1);self.tick(3.31)
        n.nav.terminal('CANCELED');self.tick(3.51)
        self.assertEqual(len(n.nav.sent),2)
        self.assertEqual(n.last_goal_kind,'approach')

    def test_visible_block_stops_search_before_sdk_alignment_is_available(self):
        n=self.n;n.cfg=replace(n.cfg,require_sdk_alignment=True)
        value=observation(stamp=10.)
        n.buffer=NS(lookup_transform=Mock(return_value=object()))
        with (patch.object(self.module.time,'monotonic',return_value=1.),
              patch.object(self.module,'Time',NS(from_msg=lambda m:m)),
              patch.object(self.module,'transform_matrix',return_value=None),
              patch.object(self.module,'alignment_goal',side_effect=ValueError('sdk_sample_not_ready'))):
            n.on_observation(NS(data=json.dumps(value)))
        self.assertEqual(n.tracker.target_id,value['target_id'])
        self.assertEqual(n.tracker.mode(1.),'CONFIRMING')
        self.tick(1.)
        self.assertGreater(n.nav.cancels,0)
        self.assertFalse(n.permit_pub.publish.call_args.args[0]['enabled'])
        self.assertEqual(n.mission.state,'TO_PICKUP')

    def test_confirmed_loss_cancels_old_approach_then_resumes_search(self):
        n=self.n;self.confirm();self.tick(1.2)
        n.nav.terminal('CANCELED');self.tick(1.25)
        self.assertEqual(n.last_goal_kind,'approach')
        cancels=n.nav.cancels;self.tick(2.)
        self.assertGreater(n.nav.cancels,cancels)
        self.assertFalse(n.permit_pub.publish.call_args.args[0]['enabled'])
        self.assertEqual(len(n.nav.sent),1)
        n.nav.terminal('CANCELED');self.tick(2.1)
        self.assertEqual(len(n.nav.sent),2)
        self.assertEqual(n.last_goal_kind,'search')
        self.assertTrue(n.permit_pub.publish.call_args.args[0]['enabled'])
        self.assertIsNone(n.approach_memory_goal)
        self.assertIsNone(n.precision_goal)
        self.assertEqual(n.mission.state,'TO_PICKUP')

    def test_missing_pose_disables_motion_then_recovers_without_latching_fault(self):
        n=self.n;n.health=lambda now:(None,'temporary_TF_unavailable')
        self.tick(1.)
        self.assertEqual(n.mission.state,'TO_PICKUP')
        self.assertFalse(n.permit_pub.publish.call_args.args[0]['enabled'])
        n.health=lambda now:((0.,0.,0.),'')
        self.tick(1.1)
        self.assertEqual(n.mission.state,'TO_PICKUP')
        self.assertTrue(n.permit_pub.publish.call_args.args[0]['enabled'])

    def test_loss_resumes_search_and_cancellation_does_not_consume_failure_budget(self):
        self.confirm();self.n.last_goal_kind='approach';self.tick(2.)
        self.assertFalse(self.n.permit_pub.publish.call_args.args[0]['enabled'])
        self.n.nav.terminal('CANCELED');self.tick(2.1)
        self.assertEqual(len(self.n.nav.sent),1)
        self.assertEqual(self.n.last_goal_kind,'search')
        self.assertEqual(self.n.failures,0)
        self.assertEqual(self.n.mission.state,'TO_PICKUP')
        self.confirm(start=2.2);self.tick(2.41)
        self.n.nav.terminal('CANCELED');self.tick(2.61)
        self.assertEqual(len(self.n.nav.sent),2)
        self.assertEqual(self.n.last_goal_kind,'approach')

    def test_target_loss_during_arm_work_does_not_change_active_request(self):
        n=self.n;self.confirm()
        n.mission.state='WAIT_PICKUP';n.mission.entered_at=1.3
        n.mission.request=dict(session_id='session',request_id='work',operation='pickup',
                               color='red',target_id='block-1')
        request=dict(n.mission.request)
        self.tick(2.);self.tick(2.2)
        self.assertEqual(n.mission.request,request)
        self.assertFalse(n.nav.sent)

    def test_near_target_holds_instead_of_resuming_search_before_confirmation(self):
        self.confirm(xy=(.3,0));self.tick(1.2)
        self.assertFalse(self.n.permit_pub.publish.call_args.args[0]['enabled'])
        self.n.nav.terminal('CANCELED');self.tick(1.3)
        self.assertFalse(self.n.nav.sent)

    def test_old_point_interface_cannot_bypass_color_check(self):
        self.n.fresh_stamp=Mock(side_effect=AssertionError('Legacy point was processed'))
        self.n.on_target('pickup',object())
        self.n.fresh_stamp.assert_not_called()

    def test_navigation_only_ignores_all_arrival_interfaces(self):
        n=self.n
        n.cfg=replace(n.cfg,navigation_only=True)
        n.allow_test_arrivals=True
        n.fresh_stamp=Mock(side_effect=AssertionError('Point processed during drive4'))
        for _ in range(3):
            n.on_target('pickup',object())
            value=observation(stamp=10.);value['position']['x']=.3
            n.on_observation(NS(data=json.dumps(value)))
            n.on_test_arrival(NS(data=json.dumps(dict(source='distance_placeholder',
                run_token='test',session_id='session',operation='pickup'))))
        self.assertEqual(n.mission.state,'TO_PICKUP')
        self.assertIsNone(n.tracker.target_id)
        n.fresh_stamp.assert_not_called()

    def test_success_resets_consecutive_navigation_failures(self):
        self.n.failures=2
        self.n.nav.terminal('SUCCEEDED')
        self.tick(1.)
        self.assertEqual(self.n.failures,0)

    def test_cruise_tree_is_only_used_for_intermediate_goals(self):
        n=self.n;n.cfg=replace(n.cfg,cruise_waypoints=True)
        n.nav.terminal('SUCCEEDED');n.next_plan_at=100.
        self.tick(1.)
        self.assertTrue(n.nav.sent)
        self.assertTrue(n.nav.sent[-1].behavior_tree.endswith('corridor_cruise.xml'))
        self.confirm(start=1.1)
        self.tick(1.3);n.nav.terminal('CANCELED');n.next_plan_at=0
        self.tick(1.4)
        self.assertEqual(n.last_goal_kind,'approach')
        self.assertEqual(n.nav.sent[-1].behavior_tree,'')

    def test_failed_waypoint_is_excluded_from_next_detour(self):
        self.n.failed_goals=[]
        self.n.nav.terminal('FAILED')
        self.tick(1.)
        self.assertIn((.75,0),self.n.failed_goals)

    def test_navigation_costmap_is_used_for_route_and_stale_data_stops(self):
        from test_detour import field
        n=self.n;n.cfg=replace(n.cfg,use_costmap_route=True,visual_targets_required=False,
            navigation_only=True,goal_step=.6,enforce_corridor_width=False)
        n.lane=Corridor(0,0,0,5.,2.,.5,False)
        n.costmap=field();n.costmap_at=1.
        n.nav.terminal('CANCELED');self.tick(1.1)
        self.assertTrue(n.nav.sent)
        self.assertEqual(n.last_goal_kind,'route')
        # Exercise production health, rather than the test fixture's stub.
        n.map_at=n.odom_at=n.scan_at=n.guard_at=10.
        n.guard_ready=True
        self.assertEqual(self.module.CorridorNode.health(n,10.)[1],
            'missing_or_stale_navigation_costmap')
        n.costmap_at=10.
        self.assertEqual(self.module.CorridorNode.health(n,10.)[1],'')

    def test_exactly_three_fresh_same_identity_near_observations_stop(self):
        for index in range(3):
            now=10.+index*.1
            self.n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=round(now*1e9)))
            value=observation(stamp=now);value['position']['x']=.3
            with patch.object(self.module.time,'monotonic',return_value=now):
                self.n.on_observation(NS(data=json.dumps(value)))
            self.assertEqual(self.n.mission.state,'TO_PICKUP' if index<2 else 'STOPPING_PICKUP')
        self.assertFalse(self.n.permit_pub.publish.call_args.args[0]['enabled'])

    def test_different_near_objects_cannot_combine_into_arrival(self):
        for index in range(6):
            now=10.+index*.1
            self.n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=round(now*1e9)))
            value=observation(stamp=now,target_id='block-'+str(index));value['position']['x']=.3
            with patch.object(self.module.time,'monotonic',return_value=now):
                self.n.on_observation(NS(data=json.dumps(value)))
        self.assertEqual(self.n.mission.state,'TO_PICKUP')

    def setup_rolling(self):
        n=self.n
        n.cfg=replace(n.cfg,continuous_cruise=True,cruise_waypoints=True,use_costmap_route=True,
                      enforce_corridor_width=False)
        n.last_goal=Goal(.3,0,0,());n.last_goal_kind='route'
        n.goal_origin=(-.2,0);n.goal_sent_at=0
        n.nav.can_replace=True;n.nav.replace=Mock(side_effect=n.nav.send)
        n.costmap=n.grid
        return n

    def test_rolling_goal_keeps_permit_without_cancel_or_terminal_result(self):
        n=self.setup_rolling()
        self.tick(1.2)
        n.nav.replace.assert_called_once()
        self.assertEqual(n.nav.cancels,0)
        self.assertTrue(n.permit_pub.publish.call_args.args[0]['enabled'])
        self.assertGreater(n.last_goal.x,.3)

    def test_stable_rolling_keeps_lateral_goal_until_route_can_extend(self):
        n=self.setup_rolling();n.cfg=replace(n.cfg,route_stability=True)
        n.lane=Corridor(0,0,0,3.5,.2,.5,False)
        n.last_goal=Goal(0., .3, 1.57, ((0., 0.), (0., .1), (0., .2), (0., .3)))
        previous=n.last_goal
        self.tick(1.2)
        n.nav.replace.assert_not_called()
        self.assertEqual(n.last_goal, previous)
        self.assertTrue(n.permit_pub.publish.call_args.args[0]['enabled'])

    def test_same_endpoint_still_refreshes_motion_permit(self):
        n=self.setup_rolling()
        with patch.object(self.module,'choose_costmap_goal',return_value=n.last_goal):
            self.tick(1.2)
        n.nav.replace.assert_not_called()
        self.assertTrue(n.permit_pub.publish.call_args.args[0]['enabled'])
        self.assertTrue(n.status_pub.publish.called)

    def test_missing_next_route_does_not_cancel_current_valid_goal(self):
        n=self.setup_rolling();n.no_goal_since=-10
        with patch.object(self.module,'choose_costmap_goal',return_value=None):
            self.tick(1.2)
        n.nav.replace.assert_not_called()
        self.assertEqual(n.nav.cancels,0)
        self.assertTrue(n.permit_pub.publish.call_args.args[0]['enabled'])
        self.assertEqual(n.mission.state,'TO_PICKUP')

    def test_visual_acquisition_prevents_cruise_replacement(self):
        n=self.setup_rolling();self.confirm();self.tick(1.2)
        n.nav.replace.assert_not_called()
        self.assertGreater(n.nav.cancels,0)
        self.assertFalse(n.permit_pub.publish.call_args.args[0]['enabled'])


if __name__=='__main__':unittest.main()
