"""Encoder geometry and joint feedback for the CAD yaw platform."""
import math

import numpy as np

from .common import LIDAR_POS, LIDAR_ROT, planar, rigid

PIVOT = np.array([0., 0., .129])
SPIN_RATE = 1.0  # rad/s relative to the chassis
FOLDED_ANGLE = math.radians(90)
TUCK_YAW = math.radians(30)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def lidar_to_imu(points, encoder_yaw):
    """Apply the measured platform pose to one firing batch, in base IMU axes."""
    xyz = points @ LIDAR_ROT.T + (LIDAR_POS - PIVOT)
    return xyz @ planar(encoder_yaw).T + PIVOT - LIDAR_POS


def platform_in_base(encoder_yaw):
    return rigid(planar(encoder_yaw), PIVOT)


def yaw_torque(angle, speed, lock):
    target = np.clip(4.5 * wrap(-angle), -2.4, 2.4) if lock else SPIN_RATE
    return float(np.clip(1.6*(target-speed) + .10*speed, -1.5, 1.5))


def roll_torque(angle, speed, folded):
    target = FOLDED_ANGLE if folded else 0.
    return float(np.clip(5.*(target-angle) - 0.85*speed, -2.0, 2.0))
