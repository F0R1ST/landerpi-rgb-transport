"""Preflight duplicate stacks, then launch. Does not start the mission itself."""
import argparse
import os
from pathlib import Path
import subprocess
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', default=str(Path(__file__).with_name('corridor_config.json')))
    parser.add_argument('--enable-motion', action='store_true')
    parser.add_argument('--run-token', default='unmanaged')
    parser.add_argument('--allow-test-arrivals', action='store_true')
    parser.add_argument('--mission-mode',choices=['single','three_color'],default='single')
    args = parser.parse_args()
    from corridor.settings import Settings
    cfg = Settings.load(args.config)
    if args.enable_motion:
        cfg.validate_motion()
    import rclpy
    rclpy.init()
    node = rclpy.create_node('corridor_launch_preflight')
    try:
        until = time.monotonic() + 3.0
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
        forbidden = {'slam_toolbox', 'amcl', 'map_server', 'controller_server',
                     'planner_server', 'bt_navigator', 'corridor_mission', 'corridor_velocity_guard',
                     'corridor_collision_monitor'}
        conflicts = forbidden.intersection(node.get_node_names())
        if conflicts or node.get_publishers_info_by_topic('/map'):
            raise RuntimeError('Existing SLAM/navigation stack; stop it explicitly first: ' + str(conflicts))
        for topic in ('/scan_raw', '/odom'):
            if not node.get_publishers_info_by_topic(topic):
                raise RuntimeError('Driver discovery missing on ' + topic + '; check ROS/DDS environment')
        if args.enable_motion:
            for topic in ('/cmd_vel', '/controller/cmd_vel'):
                writers = [p.node_name for p in node.get_publishers_info_by_topic(topic)]
                if writers:
                    raise RuntimeError('Other velocity publishers on ' + topic + ': ' + str(writers))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    command = ['ros2', 'launch', str(Path(__file__).with_name('corridor_stack.launch.py')),
               'config:=' + str(Path(args.config).resolve()),
               'run_token:=' + args.run_token,
               'allow_test_arrivals:=' + str(args.allow_test_arrivals).lower(),
               'mission_mode:='+args.mission_mode,
               'enable_motion:=' + str(args.enable_motion).lower()]
    # Keep the supervised PID alive until ros2 launch has reaped its nodes.
    # A wrapper catching SIGINT early would hide still-running child processes.
    os.execvp(command[0], command)


if __name__ == '__main__':
    raise SystemExit(main())
