"""Kinematic omni chassis in MuJoCo with terrain attitude and time-resolved LiDAR."""
from dataclasses import dataclass

from math import cos, sin

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import arena_caster
from .gimbal import (GROUND_SPIN_RATE, TUCK_YAW, ground_heading, joint_speed_for_ground_spin,
                     lidar_to_imu, roll_torque, wrap, yaw_torque)
from .passages import MAX_HEADING_ERROR, MIN_WALL_MARGIN
from .common import ASSETS, LIDAR, ROBOT, planar, rigid

DT = .005
SCAN_TICKS = 20
RAYS_PER_TICK = 96


@dataclass
class Scan:
    stamp_ns: int
    xyz: np.ndarray
    offsets_ns: np.ndarray
    compensated_xyz: np.ndarray


class Sim:
    def __init__(self, terrain, xy, yaw=0.0, gimbal_spin=GROUND_SPIN_RATE):
        self.terrain = terrain
        self.model = mujoco.MjModel.from_xml_path(str(ASSETS / "nav_scene.xml"))
        self.data = mujoco.MjData(self.model)
        self.lidar = self.model.site(LIDAR["frame"]).id
        self.imu = self.model.site("imu").id
        self.yaw_joint = self.model.joint("large_yaw")
        self.roll_joint = self.model.joint("fold_roll")
        self.yaw_dof = self.yaw_joint.dofadr[0]
        self.roll_dof = self.roll_joint.dofadr[0]
        self.tuck_dof = self.model.joint("small_yaw").dofadr[0]
        self.active_passage = None
        self.interlock_holds = 0
        self.lock_gimbal = False
        self.fold_gimbal = False
        self.gimbal_spin = gimbal_spin
        self.gimbal_ground_rate = 0.
        self.external_yaw_torque = 0.
        self.xy = np.asarray(xy, dtype=float).copy()
        self.yaw = yaw
        self.v = np.zeros(3)
        self.tick = 0
        self.stops = 0
        self.scan_start = 0
        self.points, self.offsets, self.compensated = [], [], []
        self.last_accel = np.zeros(3)
        self.update_pose()
        self.data.time = self.ns * 1e-9
        mujoco.mj_forward(self.model, self.data)
        self.rays = arena_caster(self.model, self.data)
        self.imu_pos = self.data.site_xpos[self.imu].copy()
        self.imu_vel = np.zeros(3)
        self.imu_rot = self.rot.copy()

    @property
    def ns(self):
        return 1_000_000_000 + self.tick * 5_000_000

    @property
    def pose(self):
        return rigid(self.rot, self.data.mocap_pos[0].copy())

    @property
    def joints(self):
        return tuple((float(self.data.joint(j).qpos[0]), float(self.data.joint(j).qvel[0]))
                     for j in ("large_yaw", "fold_roll", "small_yaw"))

    def update_pose(self):
        z, gx, gy = self.terrain.ground(self.xy)
        up = np.array([-gx, -gy, 1.])
        up /= np.linalg.norm(up)
        x, y = cos(self.yaw), sin(self.yaw)
        forward = np.array([x, y, gx*x+gy*y])
        forward /= np.linalg.norm(forward)
        self.rot = np.column_stack((forward, np.cross(up, forward), up))
        quat_xyzw = Rotation.from_matrix(self.rot).as_quat()
        self.data.mocap_pos[0] = [*self.xy, z + ROBOT["base_z_above_ground"]]
        self.data.mocap_quat[0] = quat_xyzw[[3, 0, 1, 2]]

    def can_unfold(self, crossing):
        # Independent geometry interlock; localization alone cannot release the fold.
        return crossing.progress(self.xy) >= crossing.release_distance

    def advance(self, body_command):
        self.tick += 1
        v_target = np.r_[planar(self.yaw)[:2, :2] @ body_command[:2], body_command[2]]
        accel_limit = np.array([.95, .95, 8.])*DT
        self.v += np.clip(v_target - self.v, -accel_limit, accel_limit)
        nxt = self.xy + DT*self.v[:2]
        yaw_next = self.yaw + DT*self.v[2]
        gate = self.terrain.covered(nxt)
        if gate is not None:
            # Once a vehicle is under the roof, yaw cannot sweep against the walls.
            if self.terrain.covered(self.xy) is gate:
                yaw_next = self.yaw
                self.v[2] = 0.
            _, lateral = gate.coordinates(nxt)
            aligned = gate.yaw_error(yaw_next)
            side_clear = gate.measure_walls or abs(lateral)+gate.footprint_halfspan(yaw_next) <= gate.width*.5
            may_cross = (gate is self.active_passage and gate.ready(self.joints)
                         and aligned <= MAX_HEADING_ERROR and side_clear)
        else:
            may_cross = True
        walls_clear = self.terrain.road_wall_margin(nxt, yaw_next) >= MIN_WALL_MARGIN
        if not (may_cross and walls_clear):
            if np.linalg.norm(self.v[:2]) > .005:
                self.interlock_holds += 1
            self.v[:2] = 0.
            nxt = self.xy
            if not walls_clear and self.terrain.road_wall_margin(nxt, yaw_next) < MIN_WALL_MARGIN:
                yaw_next = self.yaw
                self.v[2] = 0.
        if self.terrain.passable(nxt):
            self.xy = nxt
        elif np.any(np.abs(self.v[:2]) > .005):
            self.stops += 1
            self.v[:2] = 0.
        self.yaw = yaw_next
        (angle, rate), (roll, roll_rate), (tuck, tuck_rate) = self.joints
        previous_rot = self.rot
        self.update_pose()
        spin_target = joint_speed_for_ground_spin(angle, self.rot, previous_rot, DT, self.gimbal_spin)
        self.data.qfrc_applied[self.yaw_dof] = (yaw_torque(angle, rate, self.lock_gimbal, spin_target)
                                               + self.external_yaw_torque)
        self.data.qfrc_applied[self.roll_dof] = roll_torque(roll, roll_rate, self.fold_gimbal)
        target_tuck = TUCK_YAW if self.fold_gimbal else 0.
        self.data.qfrc_applied[self.tuck_dof] = np.clip(1.8*(target_tuck-tuck)-.28*tuck_rate, -.7, .7)
        mujoco.mj_step(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        self.gimbal_ground_rate = wrap(ground_heading(self.rot, self.data.joint("large_yaw").qpos[0])
                                       - ground_heading(previous_rot, angle))/DT
        p = self.data.site_xpos[self.imu].copy()
        iv = (p - self.imu_pos)/DT
        # Pose is set by the kinematic chassis; derive the IMU signal at its actual lever arm.
        accel = (iv - self.imu_vel)/DT
        self.last_accel = .25 * np.clip(accel, -11, 11) + .75 * self.last_accel
        proper_accel = self.rot.T @ (self.last_accel + np.array([0., 0., 9.81]))
        gyro = Rotation.from_matrix(self.imu_rot.T @ self.rot).as_rotvec() / DT
        self.imu_pos, self.imu_vel, self.imu_rot = p, iv, self.rot.copy()
        return proper_accel, gyro, self.acquire()

    def acquire(self):
        if not self.points:
            self.scan_start = self.ns
        i = (self.tick*RAYS_PER_TICK + np.arange(RAYS_PER_TICK)).astype(float)
        # Low discrepancy 360° sweep across the MID-360 vertical field of view.
        az = 2*np.pi*np.mod(.618033988749895*i, 1.)
        el = np.deg2rad(-7. + 59.*np.mod(.754877666246693*i, 1.))
        dirs = np.column_stack((np.cos(el)*np.cos(az), np.cos(el)*np.sin(az), np.sin(el)))
        rot = self.data.site_xmat[self.lidar].reshape(3, 3)
        origin = self.data.site_xpos[self.lidar]
        locations, indices, _ = self.rays.intersects_location(
            np.repeat(origin[None, :], len(dirs), axis=0), dirs @ rot.T, multiple_hits=False)
        local = (locations - origin) @ rot
        dist = np.linalg.norm(local, axis=1)
        good = (dist >= .22) & (dist <= 18.)
        # Stable point order inside each 5 ms acquisition interval.
        points = local[good][np.argsort(indices[good])]
        self.points.append(points)
        # Measured at this firing time, not extrapolated from the requested spin rate.
        self.compensated.append(lidar_to_imu(points, self.joints[0][0]))
        # Rays fired in one 5 ms integration interval share the MuJoCo sensor pose.
        self.offsets.append(np.full(good.sum(), self.ns - self.scan_start, dtype=np.uint32))
        if len(self.points) != SCAN_TICKS:
            return None
        scan = Scan(self.scan_start, np.vstack(self.points), np.concatenate(self.offsets),
                    np.vstack(self.compensated))
        self.points, self.offsets, self.compensated = [], [], []
        return scan
