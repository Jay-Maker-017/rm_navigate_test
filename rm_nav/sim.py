"""Kinematic omni chassis in MuJoCo with terrain attitude and time-resolved LiDAR."""
from dataclasses import dataclass
from math import cos, sin

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import RobotOcclusion, arena_caster
from .gimbal import (GROUND_SPIN_RATE, TUCK_YAW, ground_heading, joint_speed_for_ground_spin,
                     lidar_to_imu, roll_torque, wrap, yaw_torque)
from .passages import MAX_HEADING_ERROR, MIN_WALL_MARGIN
from .common import LIDAR, LIDAR_POS, ROBOT, planar, rigid
from .obstacle_robots import ObstacleRobots
from .scene import model_for_scene

DT = .005
SCAN_TICKS = 20
LEFT_RAYS_PER_TICK = 192
RIGHT_RAYS_PER_TICK = 160


@dataclass
class Scan:
    stamp_ns: int
    xyz: np.ndarray
    offsets_ns: np.ndarray
    compensated_xyz: np.ndarray
    visibility: np.ndarray
    right_base: np.ndarray
    right_ns: np.ndarray


class Sim:
    def __init__(self, terrain, xy, yaw=0.0, gimbal_spin=GROUND_SPIN_RATE,
                 centered_imu=False, markers=False, obstacle_spawns=(), avoid=True):
        self.terrain = terrain
        self.model = model_for_scene(markers, any(xy is not None for xy in obstacle_spawns))
        self.data = mujoco.MjData(self.model)
        self.lidar = self.model.site(LIDAR["frame"]).id
        self.right_lidar = self.model.site(ROBOT["lidars"]["right"]["frame"]).id
        # A virtual accelerometer at the rotation center observes gravity
        # without the large acceleration of an offset IMU during spin.
        self.imu_offset = np.zeros(3) if centered_imu else LIDAR_POS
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
        self.visibility = []
        self.right_points, self.right_times = [], []
        self.avoid = avoid
        self.actor_stops = 0
        self.show_visibility = False
        self.last_accel = np.zeros(3)
        self.update_pose()
        self.obstacles = ObstacleRobots(self.model, self.data, terrain, obstacle_spawns, self.xy)
        self.data.time = self.ns * 1e-9
        mujoco.mj_forward(self.model, self.data)
        self.rays = arena_caster(self.model, self.data)
        self.occlusion = RobotOcclusion(self.model, self.data)
        self.imu_pos = self.imu_position()
        self.imu_vel = np.zeros(3)
        self.imu_rot = self.rot.copy()

    def teleport(self, xy, yaw, spin):
        self.xy[:] = xy
        self.yaw = yaw
        self.v[:] = (0., 0., spin)
        self.active_passage = None
        self.lock_gimbal = self.fold_gimbal = False
        self.points.clear()
        self.offsets.clear()
        self.compensated.clear()
        self.visibility.clear()
        self.right_points.clear()
        self.right_times.clear()
        self.update_pose()
        mujoco.mj_forward(self.model, self.data)
        self.imu_pos = self.imu_position()
        self.imu_vel = self.rot @ np.cross([0., 0., spin], self.rot.T @
                                                       (self.imu_pos-self.data.mocap_pos[0]))
        self.imu_rot = self.rot.copy()
        self.last_accel.fill(0.)

    @property
    def ns(self):
        return 1_000_000_000 + self.tick * 5_000_000

    @property
    def pose(self):
        return rigid(self.rot, self.data.mocap_pos[0].copy())

    def imu_position(self):
        return self.data.mocap_pos[0] + self.rot @ self.imu_offset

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
        if not self.obstacles.ego_clear(nxt):
            self.actor_stops += 1
            nxt = self.xy
            self.v[:2] = 0.
        if self.terrain.passable(nxt):
            self.xy = nxt
        elif np.any(np.abs(self.v[:2]) > .005):
            self.stops += 1
            self.v[:2] = 0.
        self.yaw = yaw_next
        (angle, rate), (roll, roll_rate), (tuck, tuck_rate) = self.joints
        previous_rot = self.rot
        self.update_pose()
        self.obstacles.advance(self.xy, self.ns*1e-9, DT)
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
        p = self.imu_position()
        iv = (p - self.imu_pos)/DT
        # Pose is set by the kinematic chassis; derive the IMU signal at its actual lever arm.
        accel = (iv - self.imu_vel)/DT
        self.last_accel = .25 * np.clip(accel, -11, 11) + .75 * self.last_accel
        proper_accel = self.rot.T @ (self.last_accel + np.array([0., 0., 9.81]))
        gyro = Rotation.from_matrix(self.imu_rot.T @ self.rot).as_rotvec() / DT
        self.imu_pos, self.imu_vel, self.imu_rot = p, iv, self.rot.copy()
        return proper_accel, gyro, self.acquire()

    def cast(self, site, count, phase, show):
        i = (self.tick*count + np.arange(count) + phase).astype(float)
        az = 2*np.pi*np.mod(.618033988749895*i, 1.)
        el = np.deg2rad(-7. + 59.*np.mod(.754877666246693*i, 1.))
        dirs = np.column_stack((np.cos(el)*np.cos(az), np.cos(el)*np.sin(az), np.sin(el)))
        world_dirs = dirs @ self.data.site_xmat[site].reshape(3, 3).T
        origin = self.data.site_xpos[site]
        self_hit = self.occlusion.ranges(self.data, site, origin, world_dirs)
        clear = np.flatnonzero(~np.isfinite(self_hit))
        points = np.empty((0, 3))
        trace = []
        if len(clear):
            location, ray, _ = self.rays.intersects_location(
                np.broadcast_to(origin, (len(clear), 3)), world_dirs[clear], multiple_hits=False)
            dist = np.full(len(clear), np.inf)
            dist[ray] = np.linalg.norm(location-origin, axis=1)
            self.obstacles.nearest_returns(origin, world_dirs[clear], dist)
            good = (dist >= .22) & (dist <= 18.)
            rays = clear[good]
            points = dirs[rays]*dist[good, None]
            if show:
                hit = origin + world_dirs[rays]*dist[good, None]
                trace.append(np.column_stack((hit, np.full(len(rays), int(phase != 0)))))
        if show:
            blocked = np.flatnonzero(np.isfinite(self_hit))
            hit = origin+world_dirs[blocked]*self_hit[blocked, None]
            trace.append(np.column_stack((hit, np.full(len(hit), 2+int(phase != 0)))))
        return points, trace

    def acquire(self):
        if not self.points:
            self.scan_start = self.ns
        points, trace = self.cast(self.lidar, LEFT_RAYS_PER_TICK, 0, self.show_visibility)
        if self.avoid or self.show_visibility:
            site = self.right_lidar
            right_points, right = self.cast(site, RIGHT_RAYS_PER_TICK, 1039, self.show_visibility)
            if self.avoid:
                # Only sensor-to-base geometry. Estimated motion and localization
                # put these batches in map coordinates in the bridge.
                sensor_in_base = self.rot.T @ self.data.site_xmat[site].reshape(3, 3)
                offset = self.rot.T @ (self.data.site_xpos[site]-self.data.mocap_pos[0])
                self.right_points.append(right_points @ sensor_in_base.T + offset)
                self.right_times.append(np.full(len(right_points), self.ns, dtype=np.int64))
        if self.show_visibility:
            self.visibility.extend(trace+right)
        self.points.append(points)
        # Measured at this firing time, not extrapolated from the requested spin rate.
        self.latest_imu_points = lidar_to_imu(points, self.joints[0][0], self.imu_offset)
        self.compensated.append(self.latest_imu_points)
        # Rays fired in one 5 ms integration interval share the MuJoCo sensor pose.
        self.offsets.append(np.full(len(points), self.ns - self.scan_start, dtype=np.uint32))
        if len(self.points) != SCAN_TICKS:
            return None
        scan = Scan(self.scan_start, np.vstack(self.points), np.concatenate(self.offsets),
                    np.vstack(self.compensated),
                    np.vstack(self.visibility) if self.visibility else np.empty((0, 4)),
                    np.vstack(self.right_points) if self.right_points else np.empty((0, 3)),
                    np.concatenate(self.right_times) if self.right_times else np.empty(0, dtype=np.int64))
        self.points, self.offsets, self.compensated = [], [], []
        self.visibility = []
        self.right_points, self.right_times = [], []
        return scan
