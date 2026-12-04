"""Offline SDK-equivalent forward kinematics. No hardware or ROS imports."""
import numpy as np


def forward(pulses, joint_zero_rad=None, links=(.152, .074, .074, .05, .089)):
    p = np.asarray(pulses, dtype=float)
    degrees = np.array([.24*(p[0]-500), -90-.24*(p[1]-500),
                        -.24*(p[2]-500), -90-.24*(p[3]-500), .24*(p[4]-500)])
    a = np.radians(degrees)
    if joint_zero_rad is not None:
        a += np.asarray(joint_zero_rad)
    yaw, shoulder, elbow, wrist, roll = a
    base, l1, l2, l3, tool = links
    total = shoulder+elbow+wrist
    reach = l1*np.cos(shoulder)+l2*np.cos(shoulder+elbow)-(l3+tool)*np.sin(total)
    z = base-l1*np.sin(shoulder)-l2*np.sin(shoulder+elbow)-(l3+tool)*np.cos(total)
    cy, sy = np.cos(yaw), np.sin(yaw)
    cp, sp = np.cos(np.pi/2+total), np.sin(np.pi/2+total)
    cr, sr = np.cos(roll), np.sin(roll)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    result = np.eye(4)
    result[:3, :3] = rz@ry@rx
    result[:3, 3] = [reach*cy, reach*sy, z]
    return result
