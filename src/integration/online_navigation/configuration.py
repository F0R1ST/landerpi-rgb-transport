"""Build private, online-only parameters from this robot's existing config."""
from copy import deepcopy
from pathlib import Path
import json
import math
from corridor.cruise import CRUISE_GOAL_TOLERANCE

NAV_NODES = ('controller_server', 'planner_server', 'smoother_server',
             'behavior_server', 'bt_navigator')
TEST_VELOCITY_TOPIC = '/landerpi_check/nav_cmd_vel'


def build_collision_monitor_parameters(settings):
    """Installed Humble 1.1.15 monitor; output still passes through our lease guard."""
    settings.validate()
    if not settings.robot_width:
        raise ValueError('Collision monitor requires body dimensions')
    x,y=(v/2 for v in settings.planning_footprint)
    # Extra 3cm only in front; no large radial exclusion around the robot.
    return {'use_sim_time':False,'base_frame_id':'base_footprint','odom_frame_id':'odom',
        'cmd_vel_in_topic':'/corridor/nav_cmd_vel',
        'cmd_vel_out_topic':'/corridor/collision_checked_cmd_vel',
        'transform_tolerance':.2,'source_timeout':settings.sensor_timeout,
        'base_shift_correction':False,'stop_pub_timeout':2.,
        'polygons':['BodyStop','FootprintApproach'],
        'BodyStop':{'type':'polygon','action_type':'stop',
            'points':[-x,-y,x+.03,-y,x+.03,y,-x,y],
            'max_points':0,'visualize':False},
        'FootprintApproach':{'type':'polygon','action_type':'approach',
            'footprint_topic':('/corridor/footprint' if settings.straight_visual else '/local_costmap/published_footprint'),
            'time_before_collision':1.,'simulation_time_step':.05,
            'max_points':1,'visualize':False},
        'observation_sources':['scan'],
        'scan':{'type':'scan','topic':'/scan_raw'}}

def build_probe_parameters(navigation):
    """Separate native planning action: probes cannot preempt BT planning.

    Same live map, lidar, planners and padded body; no controller or motor
    publisher exists in this namespace. Only drive4's opt-in launch uses it.
    """
    probe=deepcopy({name:navigation[name] for name in ('planner_server','global_costmap')})
    probe['planner_server']['ros__parameters']['expected_planner_frequency']=1.0
    probe['global_costmap']['global_costmap']['ros__parameters']['publish_frequency']=1.0
    return {'corridor_probe':probe}


def build_navigation_parameters(base, controller):
    combined = deepcopy(base)
    combined.update(deepcopy(controller))
    names = NAV_NODES + ('local_costmap', 'global_costmap')
    result = {name: combined[name] for name in names}
    for name in NAV_NODES:
        result[name]['ros__parameters']['use_sim_time'] = False
    bt = result['bt_navigator']['ros__parameters']
    bt.update(global_frame='map', robot_base_frame='base_footprint', odom_topic='/odom')
    bt['default_server_timeout']=200
    cp = result['controller_server']['ros__parameters']
    cp['controller_frequency'] = 10.0
    cp['progress_checker'].update(required_movement_radius=0.1, movement_time_allowance=25.0)
    cp['FollowPath'].update(max_vel_x=0.08, max_speed_xy=0.08, max_vel_y=0.0,
                           max_vel_theta=0.3, rotate_to_heading_angular_vel=0.3,
                           max_rotational_vel=0.3, trans_stopped_velocity=0.01)
    for name in ('local_costmap', 'global_costmap'):
        params = result[name][name]['ros__parameters']
        params.update(use_sim_time=False, robot_base_frame='base_footprint', robot_radius=0.22)
        params.pop('footprint', None)
        for layer in params.values():
            if isinstance(layer, dict):
                if 'scan' in layer:
                    layer['scan']['topic'] = '/scan_raw'
                if 'inflation_radius' in layer:
                    layer['inflation_radius'] = 0.35
        if name == 'global_costmap':
            params.update(global_frame='map', track_unknown_space=True)
            params['static_layer'].update(map_topic='/map', map_subscribe_transient_local=True,
                                          subscribe_to_updates=True)
    result['planner_server']['ros__parameters']['GridBased']['allow_unknown'] = False
    return result

def build_slam_parameters(vendor):
    params = deepcopy(vendor['/**']['ros__parameters'])
    for key in ('map_file_name', 'map_start_pose', 'map_start_at_dock'):
        params.pop(key, None)
    params.update(mode='mapping', use_sim_time=False, map_frame='map', odom_frame='odom',
                  base_frame='base_footprint', scan_topic='/scan_raw', map_update_interval=1.0,
                  scan_queue_size=10)
    return params


def build_corridor_parameters(base, controller, settings, behavior_tree):
    """Private online task parameters; never mutate installed vendor inputs."""
    settings.validate()
    result = build_navigation_parameters(base, controller)
    cp = result['controller_server']['ros__parameters']
    cp['min_y_velocity_threshold'] = 0.001
    goal_tolerance=settings.approach_goal_tolerance if settings.visual_targets_required else 0.08
    cp['general_goal_checker'].update(xy_goal_tolerance=goal_tolerance, yaw_goal_tolerance=0.25)
    cp['FollowPath'].update(max_vel_x=settings.max_linear, max_speed_xy=settings.max_linear,
                           max_vel_theta=settings.max_angular,
                           rotate_to_heading_angular_vel=settings.max_angular,
                           max_rotational_vel=settings.max_angular,
                           acc_lim_x=0.15, decel_lim_x=-0.25,
                           acc_lim_theta=0.6, decel_lim_theta=-0.6,
                           max_angular_accel=0.6, xy_goal_tolerance=goal_tolerance)
    result['planner_server']['ros__parameters']['GridBased']['tolerance'] = (
        settings.approach_goal_tolerance if settings.visual_targets_required else 0.05)
    if settings.live_costmap_navigation:
        result['planner_server']['ros__parameters']['GridBased']['allow_unknown'] = True
    if settings.pose_based_route:
        # Installed Nav2 1.1.15 Hybrid-A*: collision-check the padded polygon
        # at searched orientations instead of rejecting gaps at a fixed yaw.
        result['planner_server']['ros__parameters']['GridBased'] = {
            'plugin':'nav2_smac_planner/SmacPlannerHybrid',
            'tolerance':.05, 'allow_unknown':False,
            'motion_model_for_search':'DUBIN', 'minimum_turning_radius':.30,
            'angle_quantization_bins':72, 'max_planning_time':1.0,
            'max_iterations':1000000, 'smooth_path':False,
            'downsample_costmap':False, 'cost_penalty':2.0,
            'reverse_penalty':2.0, 'change_penalty':0.0,
            'non_straight_penalty':1.2, 'analytic_expansion_max_length':.5,
            'lookup_table_size':5.0}
        if settings.tight_turn_radius:
            planner=result['planner_server']['ros__parameters']
            planner['TightTurn']=dict(planner['GridBased'],minimum_turning_radius=settings.tight_turn_radius)
            planner['planner_plugins']=list(dict.fromkeys(planner.get('planner_plugins',['GridBased'])+['TightTurn']))
            if 'planner_plugin_types' in planner:
                planner['planner_plugin_types']=[planner[n]['plugin'] for n in planner['planner_plugins']]
            bt=result['bt_navigator']['ros__parameters']
            bt['plugin_lib_names']=list(dict.fromkeys(bt.get('plugin_lib_names',[])+
                ['corridor_route_selection_bt_node']))
    approach_tree=(Path(behavior_tree).with_name('corridor_approach.xml')
                   if settings.visual_targets_required and settings.tight_turn_radius else behavior_tree)
    result['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(approach_tree)
    # Humble activates both navigators, even when only NavigateToPose is used.
    result['bt_navigator']['ros__parameters']['default_nav_through_poses_bt_xml'] = (
        Path(behavior_tree).with_name('corridor_through_poses.xml').as_posix())
    behavior = result['behavior_server']['ros__parameters']
    behavior.update(max_rotational_vel=settings.max_angular, min_rotational_vel=0.05,
                    rotational_acc_lim=0.6)
    if settings.robot_width:
        critics = cp['FollowPath'].get('critics', ['BaseObstacle'])
        cp['FollowPath']['critics'] = list(dict.fromkeys(critics + ['ObstacleFootprint']))
        cp['FollowPath']['ObstacleFootprint.scale'] = 1.0
    if settings.cruise_waypoints:
        cp['controller_plugins']=list(dict.fromkeys(cp.get('controller_plugins',['FollowPath'])+['CruisePath']))
        cp['goal_checker_plugins']=list(dict.fromkeys(cp.get('goal_checker_plugins',['general_goal_checker'])+['cruise_goal_checker']))
        cp['cruise_goal_checker']={'plugin':'nav2_controller::SimpleGoalChecker',
            'xy_goal_tolerance':CRUISE_GOAL_TOLERANCE,'yaw_goal_tolerance':math.pi,'stateful':False}
        cp['CruisePath']=deepcopy(cp['FollowPath'])
        cp['CruisePath']['BaseObstacle.scale']=0.03
        cp['CruisePath'].update(xy_goal_tolerance=CRUISE_GOAL_TOLERANCE,rotate_to_goal_heading=False)
        if settings.cruise_local_plan_distance:
            # Let DWB score the upcoming path section instead of attracting its
            # nose toward the far endpoint across a returning curve. Nav2 keeps
            # the full global path; this only bounds its transformed local plan.
            cp['CruisePath'].update(prune_plan=True,shorten_transformed_plan=True,
                prune_distance=settings.cruise_local_plan_distance,
                forward_prune_distance=settings.cruise_local_plan_distance)
        if settings.cruise_prediction_time:
            # Replan locally at 10Hz without rejecting every startup sample
            # against distant unknown cells. Keep footprint collision checks.
            cp['CruisePath']['sim_time'] = settings.cruise_prediction_time
        if settings.cruise_min_linear:
            cp['CruisePath'].update(min_speed_xy=settings.cruise_min_linear,
                min_speed_theta=settings.cruise_min_angular,
                # Humble 1.1.15 shim caps each command against measured
                # angular velocity. A first step below the effective turn
                # floor can never accelerate a stationary real base.
                max_angular_accel=max(cp['CruisePath']['max_angular_accel'],
                    settings.cruise_min_angular*cp['controller_frequency']))
        cp['CruisePath']['critics']=[c for c in cp['CruisePath'].get('critics',[]) if c!='RotateToGoal']
        if settings.cruise_rotation_penalty:
            # Native DWB critic: prefer translation/path tracking over gratuitous
            # spin. Collision critics still reject unsafe candidates first.
            cp['CruisePath']['critics']=list(dict.fromkeys(cp['CruisePath']['critics']+['Twirling']))
            cp['CruisePath']['Twirling.scale']=settings.cruise_rotation_penalty
        if settings.actuator_angular_floor:
            critic='corridor_dwb_extensions::PathHeading'
            cp['CruisePath']['critics'].append(critic)
            cp['CruisePath'][critic+'.scale']=12.0
            cp['CruisePath'][critic+'.min_effective_angular']=settings.actuator_angular_floor
            # Collision rejection remains mandatory before auxiliary path scoring.
            cp['CruisePath']['publish_evaluation']=True
        if 'controller_plugin_types' in cp:
            cp['controller_plugin_types']=[cp[name]['plugin'] for name in cp['controller_plugins']]
    for name in ('local_costmap', 'global_costmap'):
        params = result[name][name]['ros__parameters']
        # The local controller may use live measured obstacles without treating
        # unseen SLAM cells as collisions. Global routing remains conservative.
        params['track_unknown_space'] = (settings.local_unknown_is_obstacle
                                         if name == 'local_costmap' else True)
        params['always_send_full_costmap'] = True
        if settings.live_costmap_navigation:
            for layer in params.values():
                if isinstance(layer,dict) and 'scan' in layer:
                    layer['scan'].update(clearing=True,marking=True,
                        raytrace_min_range=0.06,obstacle_min_range=0.06)
                    layer['footprint_clearing_enabled']=True
        params['robot_radius'] = settings.robot_radius + settings.clearance_margin
        inflation_base = params['robot_radius']
        if settings.robot_width:
            x, y = settings.robot_length / 2, settings.robot_width / 2
            params.pop('robot_radius')
            params['footprint'] = json.dumps([[-x, -y], [x, -y], [x, y], [-x, y]])
            params['footprint_padding'] = settings.clearance_margin
            inflation_base = y + settings.clearance_margin
        params['plugins'] = ['static_layer'] + [p for p in params['plugins'] if p != 'static_layer']
        params['static_layer'].update(plugin='nav2_costmap_2d::StaticLayer',
            map_topic='/corridor/navigation_map', map_subscribe_transient_local=True,
            subscribe_to_updates=True, transform_tolerance=0.3)
        params['inflation_layer']['inflation_radius'] = (
            settings.obstacle_inflation_radius or inflation_base + 0.12)
    if settings.visual_targets_required:
        # CruisePath already has its independent speed settings. Visual
        # approach uses the original controller at 3 cm/s for precise stopping.
        cp['FollowPath'].update(max_vel_x=min(settings.max_linear,.03),
                              max_speed_xy=min(settings.max_linear,.03))
    return result
