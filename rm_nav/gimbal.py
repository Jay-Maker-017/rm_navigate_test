"""Encoder geometry and joint feedback for the CAD yaw platform."""
import math

import numpy as np

from .common import LIDAR_POS, LIDAR_ROT, planar, rigid

PIVOT = np.array([0., 0., .129])
CHASSIS_SPIN_RATE = 4.0
GROUND_SPIN_RATE = -math.pi
FOLDED_ANGLE = math.radians(90)
TUCK_YAW = math.radians(30)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def lidar_to_imu(points, encoder_yaw, imu_offset=LIDAR_POS):
    """Apply the measured platform pose to one firing batch, in base IMU axes."""
    xyz = points @ LIDAR_ROT.T + (LIDAR_POS - PIVOT)
    return xyz @ planar(encoder_yaw).T + PIVOT - imu_offset


def platform_in_base(encoder_yaw):
    return rigid(planar(encoder_yaw), PIVOT)


def ground_heading(base_rotation, joint_angle=0.):
    x, y = base_rotation[:2, :2] @ [math.cos(joint_angle), math.sin(joint_angle)]
    return math.atan2(y, x)


def joint_speed_for_ground_spin(angle, base_rotation, previous_base_rotation, dt, ground_rate):
    # Project the platform heading onto the field plane, including base pitch/roll.
    xy = base_rotation[:2, :2] @ [math.cos(angle), math.sin(angle)]
    base_rate = wrap(math.atan2(xy[1], xy[0])-ground_heading(previous_base_rotation, angle))/dt
    joint_to_ground = base_rotation[2, 2] / (xy @ xy)
    return (ground_rate-base_rate)/joint_to_ground


def yaw_torque(angle, speed, lock, spin_target):
    target = np.clip(4.5 * wrap(-angle), -3.0, 3.0) if lock else spin_target
    return float(np.clip(1.6*(target-speed) + .10*speed, -1.5, 1.5))


def roll_torque(angle, speed, folded):
    target = FOLDED_ANGLE if folded else 0.
    return float(np.clip(5.*(target-angle) - 0.85*speed, -2.0, 2.0))
