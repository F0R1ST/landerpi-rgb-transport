"""Preflight and execute one supervised, stationary taught pick-to-front trial."""
import argparse
import json
import time
import uuid

import numpy as np
from scipy.optimize import least_squares
from kinematics.forward_kinematics import ForwardKinematics
from kinematics.transform import pulse2angle

from inspect_taught_clearance import Geometry

PICKUP = np.array([613, 435, 107, 249, 501])
JOINT_LOW = np.array([375, 125, 0, 42, 480])
JOINT_HIGH = np.array([625, 875, 1000, 958, 520])
OPEN = 150
CLOSE = 400


def plan(initial, shift=None):
    geometry = Geometry()
    fk = ForwardKinematics(debug=False)

    def pose(q):
        angles = pulse2angle(q)
        return np.asarray(fk.get_fk(angles)[0]), float(sum(angles[1:4]))

    def solve(previous, xyz, angle):
        def error(q):
            p, a = pose([*q, initial[4]])
            return np.r_[p - xyz, .06*(a-angle)]
        solution = least_squares(error, previous[:4], bounds=(JOINT_LOW[:4], JOINT_HIGH[:4]))
        q = np.r_[np.rint(solution.x), initial[4]].astype(int)
        if np.linalg.norm(error(q[:4])) > .0025:
            raise ValueError('No reachable IK for waypoint')
        return q

    def check(start, end, gripper, payload=False):
        minimum = [float('inf'), float('inf')]
        for q in np.linspace(start, end, 25):
            report = geometry.clearance(q, gripper, payload)
            minimum[0] = min(minimum[0], report['minimum_proven_body_gap_m'])
            minimum[1] = min(minimum[1], report['minimum_arm_height_m'])
        if min(minimum) < .006:
            raise ValueError(f'CAD clearance below 6 mm: {minimum}')
        return minimum

    xyz, angle = pose(initial)
    pickup = initial
    approach = None
    if shift is not None:
        pickup = solve(initial, xyz+shift, angle)
        approach = check(initial, pickup, OPEN)
        xyz, angle = pose(pickup)
    # Verify finger travel at the stationary taught pose before closing.
    for grip in range(150, 401, 25):
        check(pickup, pickup, grip)
    failures = {}
    for lift in (.035, .05, .07):
        for x in (.21, .23, .19, .25):
            for pitch in (65, 55, 75):
                try:
                    phase = 'lift IK'
                    raised = solve(pickup, xyz+[0,0,lift], angle)
                    place_angle = np.deg2rad(pitch-90)
                    phase = 'above IK'
                    above = solve(raised, [x, 0, .11], place_angle)
                    phase = 'lower IK'
                    lower = solve(above, [x, 0, .039], place_angle)
                    checks = []
                    for phase, start, end, grip, payload in (
                        ('lift clearance', pickup, raised, 374, True),
                        ('transfer clearance', raised, above, 374, True),
                        ('lower clearance', above, lower, 374, True),
                        ('retract clearance', lower, above, OPEN, False),
                    ):
                        checks.append(check(start, end, grip, payload))
                    phase = 'open clearance'
                    for grip in range(150, 401, 25):
                        check(lower, lower, grip)
                    return (raised, above, lower), checks, check, pickup, approach
                except ValueError as exc:
                    failures[phase] = str(exc)
    raise RuntimeError('No preflight-safe lift/place path: '+json.dumps(failures))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--shift-mm', type=float, nargs=2, metavar=('X', 'Y'))
    args = parser.parse_args()
    import rclpy
    from interfaces.srv import SetString
    from servo_controller_msgs.msg import ServosPosition
    from servo_controller.bus_servo_control import set_servo_position
    from ros_robot_controller_msgs.srv import GetBusServoState
    from ros_robot_controller_msgs.msg import GetBusServoCmd

    rclpy.init()
    node = rclpy.create_node('taught_pick_front')
    state_client = node.create_client(SetString, '/ros_robot_controller/teach/transaction')
    health_client = node.create_client(GetBusServoState, '/ros_robot_controller/bus_servo/get_state')
    pub = node.create_publisher(ServosPosition, '/servo_controller', 1) if args.execute else None

    def wait(seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.025)

    def call(client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        if not future.done() or future.result() is None or not future.result().success:
            raise RuntimeError('Physical feedback failed')
        return future.result()

    def read():
        token = uuid.uuid4().hex
        request = SetString.Request()
        request.data = json.dumps(dict(operation='status', request_id=token, expires_at=time.time()+2))
        report = json.loads(call(state_client, request).message)
        if report['request_id'] != token or report['writes_attempted']:
            raise RuntimeError('Unexpected status reply')
        state = report['after']
        if not all(state[str(i)]['torque']==1 for i in (1,2,3,4,5,10)):
            raise RuntimeError('Holding torque is not enabled')
        return np.array([state[str(i)]['position'] for i in range(1,6)]), state['10']['position']

    def temperature():
        r = GetBusServoState.Request(); item = GetBusServoCmd(); item.id = 10; item.get_temperature = 1
        r.cmd.append(item)
        values = call(health_client, r).state
        if len(values) != 1 or not values[0].temperature:
            raise RuntimeError('Gripper temperature unavailable')
        return values[0].temperature[0]

    def send(duration, values):
        if pub.get_subscription_count() != 1:
            raise RuntimeError('Servo command controller unavailable')
        set_servo_position(pub, duration, tuple(values))
        wait(duration+.18)

    try:
        if not state_client.wait_for_service(timeout_sec=4) or not health_client.wait_for_service(timeout_sec=4):
            raise RuntimeError('Feedback services unavailable')
        initial, gripper = read()
        if np.max(abs(initial-PICKUP)) > 5 or not 100 <= gripper <= 175:
            raise RuntimeError('Taught pickup pose or gripper opening changed')
        raised, above, lower = (), (), ()
        shift = None if args.shift_mm is None else np.r_[np.asarray(args.shift_mm)*.001, 0.]
        if shift is not None and not (.008 <= np.linalg.norm(shift) <= .025 and shift[0] > 0):
            raise RuntimeError('Shift outside the small forward pickup adjustment envelope')
        (raised, above, lower), clearance, check, pickup, approach = plan(initial, shift)
        print(json.dumps(dict(event='plan', initial=initial.tolist(), pickup=pickup.tolist(),
                              approach_clearance=approach, raised=raised.tolist(), above=above.tolist(),
                              lower=lower.tolist(), clearance=clearance, temperature_c=temperature(), execute=args.execute)),flush=True)
        if not args.execute:
            return
        wait(.3)
        actual, grip = read()
        if np.max(abs(actual-initial)) > 3 or grip > 175 or temperature() >= 45:
            raise RuntimeError('Preflight pose or gripper temperature changed')
        if shift is not None:
            check(actual, pickup, grip)
            send(1.05, [(i,int(p)) for i,p in enumerate(pickup,1)])
            actual, grip = read()
            print(json.dumps(dict(event='pickup_approached', actual=actual.tolist(), gripper=grip)),flush=True)
            if np.max(abs(actual-pickup)) > 12 or grip > 175:
                raise RuntimeError('Shifted pickup tracking failed with the gripper open')
        send(.8, [(10,CLOSE)])
        actual, grip = read()
        print(json.dumps(dict(event='closed', gripper=grip)),flush=True)
        if not 345 <= grip <= 382 or np.max(abs(actual-pickup)) > 12:
            send(.5, [(10,OPEN)])
            raise RuntimeError('No plausible contact at original pickup; gripper reopened')
        for label, target in [('lifted', raised), ('at_front', above), ('lowered', lower)]:
            check(actual, target, grip, True)
            if temperature() >= 48:
                raise RuntimeError('Gripper temperature reached 48 C; stopped at '+label)
            send(1.05, [(i,int(p)) for i,p in enumerate(target,1)])
            actual, grip = read()
            print(json.dumps(dict(event=label, actual=actual.tolist(), gripper=grip)),flush=True)
            if np.max(abs(actual-target)) > 16 or not 330 <= grip <= 388:
                raise RuntimeError('Arm tracking or grip out of bounds')
        send(.6, [(10,OPEN)])
        actual, grip = read()
        if grip > 175:
            raise RuntimeError('Gripper opening not confirmed')
        print(json.dumps(dict(event='release_confirmed', actual=actual.tolist(), gripper=grip)),flush=True)
        check(actual,above,grip)
        send(1.05, [(i,int(p)) for i,p in enumerate(above,1)])
        actual, grip = read()
        print(json.dumps(dict(event='cycle_complete', actual=actual.tolist(), gripper=grip, temperature_c=temperature())),flush=True)
    finally:
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
