from pathlib import Path
import json

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "assets"
ROBOT = json.loads((ROOT / "config/robot.json").read_text())
LIDAR = ROBOT["lidars"]["left"]
LIDAR_POS = np.array(LIDAR["position"])
_axis_x, _axis_y = np.array(LIDAR["xyaxes"]).reshape(2, 3)
LIDAR_ROT = Rotation.from_matrix(np.column_stack((_axis_x, _axis_y, np.cross(_axis_x, _axis_y)))).as_matrix()


def rigid(rotation, translation):
    m = np.eye(4)
    m[:3, :3] = rotation
    m[:3, 3] = translation
    return m


def inverse(m):
    return rigid(m[:3, :3].T, -m[:3, :3].T @ m[:3, 3])


def planar(yaw):
    return Rotation.from_rotvec([0, 0, yaw]).as_matrix()
