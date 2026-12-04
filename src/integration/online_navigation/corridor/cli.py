"""Small manual integration client; target injects synthetic observations."""
import argparse
import json
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    for name in ('start', 'abort', 'status'):
        commands.add_parser(name)
    target = commands.add_parser('target', help='Inject fake target frames for preview integration')
    target.add_argument('operation', choices=('pickup', 'dropoff'))
    target.add_argument('--x', type=float, required=True)
    target.add_argument('--y', type=float, default=0.0)
    target.add_argument('--frame', default='base_footprint')
    result = commands.add_parser('result')
    result.add_argument('operation', choices=('pickup', 'dropoff'))
    result.add_argument('--session-id', required=True)
    result.add_argument('--request-id', required=True)
    success = result.add_mutually_exclusive_group(required=True)
    success.add_argument('--success', action='store_true')
    success.add_argument('--failure', action='store_true')
    args = parser.parse_args()

    import rclpy
    from geometry_msgs.msg import PointStamped
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from .ros_common import LATCHED, json_message
    rclpy.init()
    node = rclpy.create_node('corridor_manual_integration_client')
    try:
        if args.command in ('start', 'abort'):
            client = node.create_client(Trigger, '/corridor/' + args.command)
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError('Service unavailable')
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            if not future.done():
                raise RuntimeError('Service timed out')
            response = future.result()
            print(json.dumps({'success': response.success, 'message': response.message}))
            return 0 if response.success else 1
        if args.command == 'status':
            received = []
            node.create_subscription(String, '/corridor/status', lambda m: received.append(m.data), LATCHED)
            deadline = time.monotonic() + 5
            while not received and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            if not received:
                raise RuntimeError('No status received')
            print(json.dumps(json.loads(received[-1]), indent=2))
            return 0
        if args.command == 'target':
            pub = node.create_publisher(PointStamped, '/corridor/' + args.operation + '_target', 1)
        else:
            pub = node.create_publisher(String, '/corridor/work_result', 10)
        deadline = time.monotonic() + 5
        while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if pub.get_subscription_count() == 0:
            raise RuntimeError('No receiver; check node and ROS domain')
        for _ in range(5):
            if args.command == 'target':
                msg = PointStamped()
                msg.header.stamp, msg.header.frame_id = node.get_clock().now().to_msg(), args.frame
                msg.point.x, msg.point.y = args.x, args.y
            else:
                msg = json_message({'operation': args.operation, 'session_id': args.session_id,
                                    'request_id': args.request_id, 'success': args.success})
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.1)
            time.sleep(0.1)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
