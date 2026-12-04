"""Online SLAM + bounded corridor mission. Existing drivers must already run."""
import importlib.util
import os
from pathlib import Path
import sys
import tempfile
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, EmitEvent, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    root = Path(__file__).resolve().parent
    sys.path.insert(0, str(root))
    from corridor.settings import Settings
    spec = importlib.util.spec_from_file_location('corridor_configuration', root / 'configuration.py')
    config_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(config_module)
    config_path = LaunchConfiguration('config').perform(context)
    enable_motion = LaunchConfiguration('enable_motion').perform(context).lower()
    run_token = LaunchConfiguration('run_token').perform(context)
    test_arrivals = LaunchConfiguration('allow_test_arrivals').perform(context)
    mission_mode=LaunchConfiguration('mission_mode').perform(context)
    if enable_motion not in ('true', 'false'):
        raise ValueError('enable_motion must be true or false')
    cfg = Settings.load(config_path)
    environment=[]
    if not cfg.straight_visual and cfg.actuator_angular_floor:
        native=root.parent/'corridor_dwb_extensions_install'
        if not (native/'share/ament_index/resource_index/packages/corridor_dwb_extensions').exists():
            raise RuntimeError('Private DWB extension is not installed: '+str(native))
        environment=[SetEnvironmentVariable('AMENT_PREFIX_PATH',str(native)+os.pathsep+os.environ.get('AMENT_PREFIX_PATH','')),
                     SetEnvironmentVariable('LD_LIBRARY_PATH',str(native/'lib')+os.pathsep+os.environ.get('LD_LIBRARY_PATH',''))]
    if not cfg.straight_visual and cfg.tight_turn_radius:
        route_native=root.parent/'corridor_route_bt_v2_install'
        if not (route_native/'share/ament_index/resource_index/packages/corridor_route_bt').exists():
            raise RuntimeError('Private route comparison is not installed: '+str(route_native))
        prefixes=[root.parent/'corridor_dwb_extensions_install'] if cfg.actuator_angular_floor else []
        prefixes.insert(0,route_native)
        environment=[SetEnvironmentVariable('AMENT_PREFIX_PATH',os.pathsep.join(str(p) for p in prefixes)+os.pathsep+os.environ.get('AMENT_PREFIX_PATH','')),
                     SetEnvironmentVariable('LD_LIBRARY_PATH',os.pathsep.join(str(p/'lib') for p in prefixes)+os.pathsep+os.environ.get('LD_LIBRARY_PATH',''))]
    if enable_motion == 'true':
        cfg.validate_motion()
    vendor = Path(LaunchConfiguration('vendor_root').perform(context))
    if not cfg.straight_visual:
        params = config_module.build_corridor_parameters(
            yaml.safe_load((vendor / 'navigation/config/nav2_params.yaml').read_text()),
            yaml.safe_load((vendor / 'navigation/config/nav2_controller_dwb.yaml').read_text()),
            cfg, root / 'corridor_navigate.xml')
        with tempfile.NamedTemporaryFile(mode='w', prefix='corridor_', suffix='.yaml', delete=False) as f:
            yaml.safe_dump(params, f)
            params_path = f.name
    slam = config_module.build_slam_parameters(
        yaml.safe_load((vendor / 'slam/config/slam.yaml').read_text()))
    slam['scan_topic'] = '/corridor/slam_scan'
    nodes = [ExecuteProcess(cmd=[sys.executable,'-m','corridor.scan_normalizer'],
                  cwd=str(root),output='screen'),
             Node(package='slam_toolbox', executable='sync_slam_toolbox_node',
                  name='slam_toolbox', parameters=[slam], output='screen')]
    navigation_nodes=[] if cfg.straight_visual else [('nav2_controller', 'controller_server'),
                                ('nav2_planner', 'planner_server'),
                                ('nav2_smoother', 'smoother_server'),
                                ('nav2_behaviors', 'behavior_server'),
                                ('nav2_bt_navigator', 'bt_navigator')]
    for package, executable in navigation_nodes:
        remappings=[('cmd_vel', '/corridor/nav_cmd_vel'),
                    ('/controller/cmd_vel', '/corridor/nav_cmd_vel')]
        if executable=='bt_navigator' and cfg.retain_valid_path:
            remappings.append(('is_path_valid','/corridor/is_path_valid'))
        nodes.append(Node(package=package, executable=executable, name=executable,
                          parameters=[params_path], output='screen',
                          remappings=remappings))
    lifecycle_names=[] if cfg.straight_visual else list(config_module.NAV_NODES)
    if cfg.collision_monitor_enabled:
        nodes.append(Node(package='nav2_collision_monitor',executable='collision_monitor',
            name='corridor_collision_monitor',output='screen',
            parameters=[config_module.build_collision_monitor_parameters(cfg)]))
        lifecycle_names.append('corridor_collision_monitor')
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='corridor_lifecycle_manager', output='screen',
                      parameters=[{'autostart': True, 'use_sim_time': False,
                                   'node_names': lifecycle_names}]))
    if not cfg.straight_visual and cfg.route_probe_enabled:
        with tempfile.NamedTemporaryFile(mode='w',prefix='corridor_probe_',suffix='.yaml',delete=False) as f:
            yaml.safe_dump(config_module.build_probe_parameters(params),f)
            probe_params_path=f.name
        nodes.append(Node(package='nav2_planner',executable='planner_server',name='planner_server',
            namespace='corridor_probe',parameters=[probe_params_path],output='screen'))
        nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',
            namespace='corridor_probe',name='lifecycle_manager',output='screen',
            parameters=[{'autostart':True,'use_sim_time':False,'node_names':['planner_server']}]))
    for module in ('corridor.velocity_guard', 'corridor.node'):
        nodes.append(ExecuteProcess(cmd=[sys.executable, '-m', module, '--ros-args',
            '-p', 'config:=' + config_path, '-p', 'enable_motion:=' + enable_motion,
            '-p', 'run_token:=' + run_token, '-p', 'allow_test_arrivals:=' + test_arrivals,
            *(['-p','mission_mode:='+mission_mode] if module=='corridor.node' else [])],
            cwd=str(root), output='screen'))
    # Register first so even startup failures shut down this launch's processes.
    handlers = [RegisterEventHandler(OnProcessExit(target_action=node,
        on_exit=[EmitEvent(event=Shutdown(reason='corridor stack process exited'))])) for node in nodes]
    return environment + handlers + nodes


def generate_launch_description():
    root = Path(__file__).resolve().parent
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(root / 'corridor_config.json')),
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('run_token', default_value='unmanaged'),
        DeclareLaunchArgument('allow_test_arrivals', default_value='false'),
        DeclareLaunchArgument('mission_mode', default_value='single'),
        DeclareLaunchArgument('vendor_root', default_value='/home/ubuntu/ros2_ws/src'),
        OpaqueFunction(function=setup)])
