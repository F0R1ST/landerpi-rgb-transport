"""Read-only synchronized RGB-D acquisition. No motion publishers or commands."""
import argparse
import json
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo, JointState, Imu
from nav_msgs.msg import Odometry
from servo_controller_msgs.msg import ServoStateList
from ros_robot_controller_msgs.srv import GetBusServoState
from ros_robot_controller_msgs.msg import GetBusServoCmd
from rcl_interfaces.srv import GetParameters
from tf2_ros import Buffer, TransformListener

PREFIX = '/ascamera/camera_publisher/'


def stamp(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def array(message):
    if message.encoding in ('bgr8', 'rgb8'):
        pixels = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
        result = pixels[:, :message.width * 3].reshape(message.height, message.width, 3).copy()
        return result if message.encoding == 'bgr8' else cv2.cvtColor(result, cv2.COLOR_RGB2BGR)
    if message.encoding not in ('mono16', '16UC1', '32FC1'):
        raise ValueError('Unsupported depth encoding: ' + message.encoding)
    dtype = np.dtype(('>' if message.is_bigendian else '<') + ('f4' if message.encoding == '32FC1' else 'u2'))
    return np.ndarray((message.height, message.width), dtype=dtype,
                      buffer=message.data, strides=(message.step, dtype.itemsize)).astype(dtype.newbyteorder('='))


def info_dict(message):
    return dict(frame=message.header.frame_id, width=message.width, height=message.height,
                k=list(message.k), d=list(message.d), r=list(message.r), p=list(message.p),
                distortion_model=message.distortion_model)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--timeout', type=float, default=18)
    args = parser.parse_args()
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Node('landerpi_readonly_rgbd_capture')
    streams = {'rgb': deque(maxlen=8), 'depth': deque(maxlen=8)}
    infos, joints, servo_pulses = {}, {}, {}
    base_imu, base_odometry = {}, {}
    subscriptions = []
    for key, topic in [('rgb', 'rgb0/image'), ('depth', 'depth0/image_raw')]:
        subscriptions.append(node.create_subscription(
            Image, PREFIX + topic, lambda m, k=key: streams[k].append(m), qos_profile_sensor_data))
    for key, topic in [('rgb', 'rgb0/camera_info'), ('depth', 'depth0/camera_info')]:
        subscriptions.append(node.create_subscription(
            CameraInfo, PREFIX + topic, lambda m, k=key: infos.update({k: m}), qos_profile_sensor_data))
    subscriptions.append(node.create_subscription(
        JointState, '/joint_states', lambda m: joints.update(names=list(m.name), positions=list(m.position),
                                                           stamp=stamp(m)), qos_profile_sensor_data))
    def servo_callback(message):
        for servo in message.servo_state:
            if 1 <= servo.id <= 5:
                servo_pulses[str(servo.id)] = float(servo.position)
    subscriptions.append(node.create_subscription(ServoStateList, '/controller_manager/servo_states',
                                                  servo_callback, qos_profile_sensor_data))
    def imu_callback(message):
        q, v = message.orientation, message.angular_velocity
        base_imu.update(stamp=stamp(message), quaternion_xyzw=[q.x, q.y, q.z, q.w],
                        angular_velocity_xyz=[v.x, v.y, v.z])
    subscriptions.append(node.create_subscription(Imu, '/imu', imu_callback, qos_profile_sensor_data))
    def odom_callback(message, topic):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        base_odometry[topic] = dict(stamp=stamp(message), xyz=[p.x, p.y, p.z],
                                    quaternion_xyzw=[q.x, q.y, q.z, q.w])
    for topic in ('/odom', '/odom_rf2o'):
        subscriptions.append(node.create_subscription(Odometry, topic,
            lambda m, t=topic: odom_callback(m, t), qos_profile_sensor_data))
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    client = node.create_client(GetParameters, '/aurora/aurora/get_parameters')
    request = GetParameters.Request()
    request.names = ['align_mode', 'depth_correction', 'minimum_filter_depth_value', 'maximum_filter_depth_value']
    parameter_future = None
    start = time.monotonic()
    pair = None
    while time.monotonic() - start < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
        if parameter_future is None and client.service_is_ready():
            parameter_future = client.call_async(request)
        if time.monotonic() - start < 2 or len(infos) < 2:
            continue
        candidates = [(abs(stamp(a) - stamp(b)), a, b) for a in streams['rgb'] for b in streams['depth']]
        if candidates:
            pair = min(candidates, key=lambda item: (item[0], -stamp(item[1])))
            if pair[0] <= 0.05:
                break
    if pair is None or pair[0] > 0.05 or len(infos) < 2:
        raise RuntimeError('No synchronized RGB-D pair and camera info. Run as container user ubuntu. Received: '
                           + str({key: len(value) for key, value in streams.items()}))
    delta, rgb_msg, depth_msg = pair
    rgb, depth = array(rgb_msg), array(depth_msg)
    parameters = {}
    if parameter_future is not None and parameter_future.done() and parameter_future.result():
        for name, value in zip(request.names, parameter_future.result().values):
            parameters[name] = value.bool_value if value.type == 1 else value.integer_value
    if parameter_future is not None and not parameter_future.done():
        rclpy.spin_until_future_complete(node, parameter_future, timeout_sec=1.0)
        if parameter_future.done() and parameter_future.result():
            for name, value in zip(request.names, parameter_future.result().values):
                parameters[name] = value.bool_value if value.type == 1 else value.integer_value
    # Image discovery may finish before the parameter service is discovered.
    # Retry an explicit read; never infer alignment from a previous capture.
    if not parameters and client.wait_for_service(timeout_sec=3):
        parameter_future = client.call_async(request)
        rclpy.spin_until_future_complete(node, parameter_future, timeout_sec=4)
        if parameter_future.done() and parameter_future.result():
            for name, value in zip(request.names, parameter_future.result().values):
                parameters[name] = value.bool_value if value.type == 1 else value.integer_value
    # Dynamic joint transforms may trail the image by one controller update.
    imu_deadline = time.monotonic()+2
    while not base_imu and time.monotonic() < imu_deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    until = time.monotonic() + 0.35
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=0.05)
    transforms, tf_errors = {}, {}
    # TF is retained for diagnostics. Not treated as verified hand-eye calibration.
    for target, source in [('base_link', rgb_msg.header.frame_id),
                           ('base_footprint', rgb_msg.header.frame_id),
                           (depth_msg.header.frame_id, rgb_msg.header.frame_id)]:
        key = target + '<-' + source
        try:
            tf = buffer.lookup_transform(target, source, Time.from_msg(rgb_msg.header.stamp))
            t, q = tf.transform.translation, tf.transform.rotation
            transforms[key] = dict(translation=[t.x, t.y, t.z], quaternion_xyzw=[q.x, q.y, q.z, q.w],
                                   stamp=tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9)
        except Exception as exc:
            tf_errors[key] = str(exc)
    valid = depth[np.isfinite(depth) & (depth > 0)]
    physical_servo_pulses = {}
    joint_bracket = dict(stable=False, reason='Physical feedback unavailable')
    reader = node.create_client(GetBusServoState, '/ros_robot_controller/bus_servo/get_state')
    if reader.wait_for_service(timeout_sec=3):
        physical_request = GetBusServoState.Request()
        for identifier in range(1, 6):
            item = GetBusServoCmd()
            item.id, item.get_position = identifier, 1
            physical_request.cmd.append(item)

        def read_positions():
            begin = time.time()
            samples = []
            for _ in range(3):
                future = reader.call_async(physical_request)
                rclpy.spin_until_future_complete(node, future, timeout_sec=3)
                if not future.done() or future.result() is None or len(future.result().state) != 5 or any(not s.position for s in future.result().state):
                    return {}, begin, time.time()
                samples.append([float(s.position[0]) for s in future.result().state])
            result = {str(i): float(v) for i, v in enumerate(np.median(samples, axis=0), 1)}
            return result, begin, time.time()

        for attempt in range(4):
            before, before_start, before_end = read_positions()
            if len(before) != 5:
                break  # Do not stack hardware queries after a timeout.
            fresh = None
            until = time.monotonic()+2
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.03)
                candidates = [(abs(stamp(a)-stamp(b)), a, b) for a in streams['rgb'] for b in streams['depth']
                              if stamp(a) >= before_end and stamp(b) >= before_end and abs(stamp(a)-stamp(b)) <= .05]
                if candidates:
                    fresh = min(candidates, key=lambda v: (v[0], stamp(v[1])))
                    break
            if fresh is None:
                joint_bracket = dict(stable=False, reason='No new RGB-D frame after first physical read')
                break
            after, after_start, after_end = read_positions()
            if len(after) != 5:
                break
            drift = max(abs(after[k]-before[k]) for k in before)
            joint_bracket = dict(stable=bool(drift <= 2), maximum_drift_pulses=drift,
                                 positions_before=before, positions_after=after,
                                 before_interval_unix=[before_start, before_end],
                                 after_interval_unix=[after_start, after_end], attempt=attempt+1,
                                 samples_per_side=3, estimator='Per-servo median before and after image',
                                 frame_is_between_reads=bool(before_end <= stamp(fresh[1]) <= after_start))
            delta, rgb_msg, depth_msg = fresh
            rgb, depth = array(rgb_msg), array(depth_msg)
            physical_servo_pulses = {k: (before[k]+after[k])/2 for k in before}
            if joint_bracket['stable'] and joint_bracket['frame_is_between_reads']:
                break
        valid = depth[np.isfinite(depth) & (depth > 0)]
        # The bracket selected a new frame. Refresh diagnostics for that frame.
        transforms, tf_errors = {}, {}
        for target, source in [('base_link', rgb_msg.header.frame_id),
                               ('base_footprint', rgb_msg.header.frame_id),
                               (depth_msg.header.frame_id, rgb_msg.header.frame_id)]:
            key = target+'<-'+source
            try:
                tf = buffer.lookup_transform(target, source, Time.from_msg(rgb_msg.header.stamp))
                t, q = tf.transform.translation, tf.transform.rotation
                transforms[key] = dict(translation=[t.x, t.y, t.z], quaternion_xyzw=[q.x, q.y, q.z, q.w],
                                       stamp=tf.header.stamp.sec+tf.header.stamp.nanosec*1e-9)
            except Exception as exc:
                tf_errors[key] = str(exc)
    sdk_fk = None
    if len(physical_servo_pulses) == 5:
        try:
            from kinematics.forward_kinematics import ForwardKinematics
            from kinematics.transform import pulse2angle
            fk = ForwardKinematics(debug=False)
            position, quaternion = fk.get_fk(pulse2angle([physical_servo_pulses[str(i)] for i in range(1, 6)]))
            sdk_fk = dict(xyz=list(position), quaternion_xyzw=[quaternion.x, quaternion.y, quaternion.z, quaternion.w],
                          links=list(fk.get_link()), source='Physical bus servo position readback')
        except Exception as exc:
            sdk_fk = dict(error=str(exc))
    metadata = dict(capture_unix=time.time(), rgb_stamp=stamp(rgb_msg), depth_stamp=stamp(depth_msg),
                    sync_delta_s=delta, rgb_frame=rgb_msg.header.frame_id, depth_frame=depth_msg.header.frame_id,
                    rgb_encoding=rgb_msg.encoding, depth_encoding=depth_msg.encoding,
                    depth_unit_m=1.0 if depth_msg.encoding == '32FC1' else 0.001,
                    rgb_info=info_dict(infos['rgb']), depth_info=info_dict(infos['depth']),
                    driver_parameters=parameters, transforms=transforms, tf_errors=tf_errors,
                    joints=joints, servo_pulses=servo_pulses, controller_state_is_command_cache=True,
                    base_imu=base_imu, base_odometry=base_odometry,
                    physical_servo_pulses=physical_servo_pulses, sdk_fk=sdk_fk, joint_bracket=joint_bracket,
                    depth_valid_fraction=float(len(valid) / depth.size),
                    depth_median_raw=float(np.median(valid)) if len(valid) else None,
                    motion_enabled=False, calibration_verified=False)
    cv2.imwrite(str(output / 'rgb.png'), rgb)
    np.save(output / 'depth.npy', depth, allow_pickle=False)
    np.savez_compressed(output / 'frame.npz', bgr=rgb, depth=depth,
                        metadata=np.array(json.dumps(metadata)))
    (output / 'metadata.json').write_text(json.dumps(metadata, indent=2), encoding='utf-8')
    print(json.dumps(dict(output=str(output), sync_delta_s=delta,
                          shape=list(rgb.shape), depth_valid_fraction=metadata['depth_valid_fraction'],
                          driver_parameters=parameters, tf_errors=tf_errors, joint_bracket=joint_bracket)))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
