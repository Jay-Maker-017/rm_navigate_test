"""ROS interfaces for the WSL MuJoCo, PolarBear localization and Nav2/MPC loop."""
import argparse
import array
import csv
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import math
from pathlib import Path
import signal
import subprocess

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import (PointStamped, PoseArray, PoseStamped, PoseWithCovarianceStamped,
                               TransformStamped, Twist)
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path as PathMsg
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from rclpy.time import Time
from rosgraph_msgs.msg import Clock as ClockMsg
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import Imu, JointState, PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros import (Buffer, StaticTransformBroadcaster, TransformBroadcaster,
                     TransformException, TransformListener)

from .common import ASSETS, ROOT, LIDAR, LIDAR_POS, LIDAR_ROT, ROBOT, planar, rigid
from .gimbal import CHASSIS_SPIN_RATE, GROUND_SPIN_RATE, PIVOT, platform_in_base, wrap
from .mpc import OPEN_CRUISE, OmniMPC, Route
from .obstacle_robots import NAMES
from .obstacles import Obstacles
from .passages import Crossing, split_route
from .prior_alignment import PriorAlignment, limit_correction
from .recovery import FieldSearch, SpinScan
from .sim import DT, Sim
from .terrain import PlanningGrid, Terrain

STATIC = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
SCAN_FRESH_NS = 450_000_000
ODOM_FRESH_NS = 280_000_000
COAST_NS = 1_500_000_000


def stamp(ns):
    return TimeMsg(sec=int(ns // 1_000_000_000), nanosec=int(ns % 1_000_000_000))


def ns_of(t):
    return t.sec*1_000_000_000 + t.nanosec


def rotation(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()


def fill(q, xyz):
    q.x, q.y, q.z = map(float, xyz)


def fill_q(q, r):
    q.x, q.y, q.z, q.w = Rotation.from_matrix(r).as_quat().tolist()


def pose_msg(xyz, r, t):
    p = PoseStamped()
    p.header.frame_id, p.header.stamp = "map", t
    fill(p.pose.position, xyz)
    fill_q(p.pose.orientation, r)
    return p


def tf_msg(parent, child, matrix, t):
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id, tf.header.stamp = parent, child, t
    fill(tf.transform.translation, matrix[:3, 3])
    fill_q(tf.transform.rotation, matrix[:3, :3])
    return tf


def read_cloud_xyz(msg):
    fields = {p.name: p.offset for p in msg.fields}
    return np.column_stack([np.ndarray(
        shape=(msg.height, msg.width), dtype=">f4" if msg.is_bigendian else "<f4",
        buffer=msg.data, offset=fields[k], strides=(msg.row_step, msg.point_step)).ravel()
        for k in ("x", "y", "z")])


def cloud_msg(xyz, frame, time, extra=()):
    points = np.ascontiguousarray(xyz, dtype="<f4")
    msg = PointCloud2()
    msg.header.frame_id, msg.header.stamp = frame, time
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(("x", "y", "z", *extra))]
    msg.point_step = 4*len(msg.fields)
    msg.row_step = msg.point_step*msg.width
    msg.is_dense = True
    msg.data = points.tobytes()
    return msg

class Bridge(Node):
    def __init__(self, args):
        super().__init__("rm27_bridge")
        self.map = Terrain()
        self.sim = Sim(self.map, np.array(args.spawn), args.yaw, args.gimbal_spin,
                       centered_imu=args.centered_imu or args.relocalize_demo, markers=args.recovery_markers,
                       obstacle_spawns=args.obstacle_spawns, avoid=not args.no_dynamic_avoidance)
        self.mpc = OmniMPC(self.map)
        self.command = np.zeros(3)
        self.drive_yaw = args.yaw
        self.yaw_motion = deque([(self.sim.ns, 0.)], maxlen=121)
        self.attitude_motion = deque([(self.sim.ns, np.eye(3))], maxlen=121)
        self.chassis_spin = args.chassis_spin
        self.bump_on_passage = args.gimbal_bump_at is None
        self.bump_at = math.inf if self.bump_on_passage else args.gimbal_bump_at
        self.legs = deque()
        self.crossing = None
        self.crossing_heading = None
        self.phase = None
        self.pending = None
        self.demo = np.array(args.demo) if args.demo else None
        self.goal = None
        self.route = None
        self.waiting_path = False
        self.generation = 0
        self.retries = 0
        self.mpc_fail = 0
        self.plan_after = self.plan_deadline = 0.
        self.blocked_since = None
        self.blocked_gates = {}
        self.passage_attempts = {}
        self.phase_watch = None
        self.escape = self.escape_route = None
        self.escape_attempts = 0
        self.escape_retry = 0.
        self.trapped_blocked = False
        self.motion_watch = None
        self.right_scan = None
        self.odom = None
        self.xy_track = None
        self.localized = False
        self.qualified_after = 0
        self.scan_xyz = None
        self.scan_ns = 0
        self.scan_msg = None
        self.recent_scans = deque(maxlen=5)
        self.score = (math.inf, 0.)
        self.status = None
        self.estimate = None
        raw = args.prior.read_bytes().split(b"DATA binary\n", 1)[1]
        self.prior = cKDTree(np.frombuffer(raw, dtype="<f4").reshape(-1, 3))
        self.obstacles = Obstacles(self.map, self.prior)
        self.planning_grid = PlanningGrid(self.map, self.map.cost)
        self.alignment = PriorAlignment(self.prior)
        self.world_odom = None
        self.support_ns = self.odom_jump_ns = 0
        self.scan_supported = False
        self.align_ns = 0
        self.fit_job = None
        self.fit_pool = ThreadPoolExecutor(max_workers=1)
        self.localization_mode = "ACQUIRING"
        self.reloc_mode = args.relocalize_demo
        self.recovery_start = args.recovery_start
        self.lio = None
        self.recovery = None
        self.recovery_job = None
        self.recovery_pool = None
        self.recovery_floor_ns = 0
        self.last_recovery_scan = 0
        self.test_epoch = 0
        self.odom_level = np.eye(4)
        self.recovery_pose = None
        self.recovery_anchor = None
        self.spin_scan = None
        self.clock_pub = self.create_publisher(ClockMsg, "/clock", 10)
        self.lidar_pub = self.create_publisher(CustomMsg, "/livox/lidar", 10)
        self.compensated_pub = self.create_publisher(CustomMsg, "/livox/lidar_compensated", 10)
        self.joints_pub = self.create_publisher(JointState, "/joint_states", 5)
        self.imu_pub = self.create_publisher(Imu, "/livox/imu", 50)
        self.scan_pub = self.create_publisher(PointCloud2, "/registered_scan", 10)
        self.visibility_pub = self.create_publisher(PointCloud2, "/sim/lidar_visibility", 2)
        self.aligned_pub = self.create_publisher(PointCloud2, "/localized_scan", 2)
        self.cost_pub = self.create_publisher(OccupancyGrid, "/map", STATIC)
        self.planning_pub = self.create_publisher(OccupancyGrid, "/planning_map", STATIC)
        self.right_pub = self.create_publisher(PointCloud2, "/obstacles/right_scan", 2)
        self.residual_pub = self.create_publisher(PointCloud2, "/obstacles/residuals", 2)
        self.track_pub = self.create_publisher(PointCloud2, "/obstacles/tracks", 2)
        self.actors_pub = self.create_publisher(PoseArray, "/sim/obstacle_robots", STATIC)
        for name in self.sim.obstacles.actors:
            self.create_subscription(Twist, f"/sim/{name}/cmd_vel",
                                     lambda msg, n=name: self.on_actor_command(n, msg), 2)
        self.pose_pub = self.create_publisher(PoseStamped, "/base_pose", 10)
        self.truth_pub = self.create_publisher(PoseStamped, "/sim/ground_truth", 10)
        self.route_pub = self.create_publisher(PathMsg, "/global_path", STATIC)
        self.pred_pub = self.create_publisher(PathMsg, "/mpc_prediction", 10)
        self.twist_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.status_pub = self.create_publisher(String, "/navigation_status", STATIC)
        self.seed_pub = self.create_publisher(PoseWithCovarianceStamped, "/relocalization_seed", 10)
        self.create_subscription(Odometry, "/aft_mapped_to_init", self.on_odom, 15)
        self.create_subscription(PointCloud2, "/cloud_registered", self.on_cloud, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal_pose, 10)
        self.create_subscription(PointStamped, "/clicked_point", self.on_goal_point, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.on_seed, 10)
        if self.reloc_mode:
            self.command[2] = self.chassis_spin
            self.jump_pub = self.create_publisher(PoseStamped, "/sim/last_teleport", STATIC)
            self.create_subscription(PoseStamped, "/sim/teleport", self.on_teleport, 5)
            self.recovery_pool = ThreadPoolExecutor(max_workers=1)
            self.recovery = self.recovery_pool.submit(FieldSearch, self.map, self.prior)
            self.recovery_pose = ()
            self.spin_scan = SpinScan()
            self.start_lio()
        self.client = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.tf_pub = TransformBroadcaster(self)
        self.tf_static = StaticTransformBroadcaster(self)
        self.tf_static.sendTransform([
            tf_msg("large_yaw", LIDAR["frame"], rigid(LIDAR_ROT, LIDAR_POS-PIVOT), stamp(self.sim.ns)),
            tf_msg("base_link", "imu", rigid(np.eye(3), self.sim.imu_offset), stamp(self.sim.ns)),
        ])
        self.publish_grid(self.cost_pub, self.map.cost)
        self.publish_grid(self.planning_pub, self.planning_grid.cost)
        self.say("RELOCALIZING_GLOBAL" if self.reloc_mode else "LOCALIZING")
        self.file = None
        if args.csv:
            args.csv.parent.mkdir(parents=True, exist_ok=True)
            self.file = args.csv.open("w", newline="", buffering=1)
            self.record = csv.writer(self.file)
            self.record.writerow(["time", "truth_x", "truth_y", "truth_z", "est_x", "est_y", "est_z",
                                  "error_xy", "status", "scan_median", "scan_inliers", "guard_stops",
                                  "chassis_yaw", "gimbal_yaw", "gimbal_rate", "roll", "tuck",
                                  "interlock_holds", "passage", "chassis_rate", "gimbal_ground_rate",
                                  "est_yaw", "gimbal_locked", "teleport_epoch",
                                  "obstacle_tracks", "actor_guard_stops", "hero1_x", "hero1_y",
                                  "infantry3_x", "infantry3_y", "localization_mode", "scan_support_age",
                                  "actual_speed", "command_speed"])
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(DT, self.tick, clock=self.steady)

    def say(self, state):
        if state != self.status:
            self.status = state
            self.status_pub.publish(String(data=state))
            self.get_logger().info(state)

    @property
    def now(self):
        return self.sim.ns*1e-9

    def on_actor_command(self, name, msg):
        self.sim.obstacles.set_command(name, msg.linear.x, msg.linear.y, msg.angular.z, self.now)

    def publish_grid(self, publisher, cost):
        msg = OccupancyGrid()
        msg.header.frame_id, msg.header.stamp = "map", stamp(self.sim.ns)
        msg.info.resolution = self.map.res
        msg.info.width, msg.info.height = self.map.nx, self.map.ny
        fill(msg.info.origin.position, [*self.map.origin, 0.])
        msg.info.origin.orientation.w = 1.
        msg.data = array.array("b", cost.ravel().tobytes())
        publisher.publish(msg)

    def update_obstacles(self, scan):
        if not self.sim.avoid:
            return
        now = stamp(self.sim.ns)
        if self.estimate is None:
            self.obstacles.reset()
            xyz = np.empty((0, 3))
        else:
            estimate = self.estimate
            xyz = np.empty((0, 3))
            if len(scan.right_ns):
                times, rotations = zip(*self.attitude_motion)
                odom_ns, odom_pose = self.odom
                # Deskew pitch and roll too: the spinning chassis changes tilt
                # quickly at the ramp transitions and on the wave road.
                query_ns, inverse = np.unique(np.r_[odom_ns, scan.right_ns], return_inverse=True)
                relative = Slerp(times, Rotation.from_matrix(rotations))(
                    np.clip(query_ns, times[0], times[-1])).as_matrix()[inverse]
                anchor = (self.world_odom @ odom_pose)[:3, :3] @ relative[0].T
                xyz = np.einsum("nij,nj->ni", relative[1:], scan.right_base) @ anchor.T
                xyz += estimate[:3, 3]
                if self.xy_track is not None:
                    xyz[:, :2] -= ((self.sim.ns-scan.right_ns)*1e-9)[:, None]*self.xy_track[2]
            self.obstacles.update(xyz, estimate[:2, 3], self.now, min(.065, .6*self.score[0]))
        if self.right_pub.get_subscription_count():
            self.right_pub.publish(cloud_msg(xyz, "map", now))
        if self.residual_pub.get_subscription_count():
            self.residual_pub.publish(cloud_msg(self.obstacles.points, "map", now))
        if self.track_pub.get_subscription_count():
            rows = np.array([[*self.obstacles.centers(t, 0.), self.map.ground(t.xy)[0]+.20,
                              t.radius, *t.velocity] for t in self.obstacles.tracks]).reshape(-1, 6)
            self.track_pub.publish(cloud_msg(rows, "map", now, ("radius", "vx", "vy")))

    def update_planning_grid(self):
        self.blocked_gates = {name: until for name, until in self.blocked_gates.items() if until > self.now}
        cost = self.obstacles.planning_cost(p for p in self.map.passages if p.name in self.blocked_gates)
        if not np.array_equal(cost, self.planning_grid.cost):
            self.planning_grid = PlanningGrid(self.map, cost)
            self.publish_grid(self.planning_pub, cost)

    def publish_path(self, publisher, points):
        p = PathMsg()
        p.header.frame_id, p.header.stamp = "map", stamp(self.sim.ns)
        p.poses = [pose_msg([*xy, .01], np.eye(3), p.header.stamp) for xy in points]
        publisher.publish(p)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        matrix = rigid(rotation(msg.pose.pose.orientation), np.array([p.x, p.y, p.z]))
        matrix = matrix @ rigid(np.eye(3), -self.sim.imu_offset)
        new_stamp = ns_of(msg.header.stamp)
        if new_stamp < self.recovery_floor_ns or (self.odom is not None and new_stamp <= self.odom[0]):
            return
        matrix = self.odom_level @ matrix
        if self.support_ns and self.odom is not None:
            old_ns, old = self.odom
            dt = (new_stamp-old_ns)*1e-9
            times, headings = zip(*self.yaw_motion)
            expected = np.diff(np.interp([old_ns, new_stamp], times, headings))[0]
            yaw = lambda m: math.atan2(m[1, 0], m[0, 0])
            if (dt >= SCAN_FRESH_NS*1e-9 or np.linalg.norm(matrix[:3, 3]-old[:3, 3]) > .075+1.55*dt
                    or abs(wrap(yaw(matrix)-yaw(old)-expected)) > .19):
                # Do not dead reckon across a gap or a discontinuity in Point-LIO.
                self.odom_jump_ns = new_stamp
                self.support_ns = 0
                self.scan_supported = False
                self.recent_scans.clear()
                self.discard_fit()
                self.xy_track = None
        self.odom = (new_stamp, matrix)
        self.tf_pub.sendTransform(tf_msg("odom", "base_link", matrix, msg.header.stamp))

    def on_cloud(self, msg):
        t = ns_of(msg.header.stamp)
        if t < self.recovery_floor_ns or t <= self.scan_ns:
            return
        cloud = read_cloud_xyz(msg) if msg.width and msg.height else np.empty((0, 3))
        cloud = cloud[np.isfinite(cloud).all(axis=1)]
        self.scan_xyz = cloud[::max(1, len(cloud)//800)]
        self.scan_xyz = self.scan_xyz @ self.odom_level[:3, :3].T
        self.scan_ns = t
        self.scan_supported = False
        fit_cloud = self.scan_xyz
        trusted = self.has_recent_support()
        if self.world_odom is not None and t > self.odom_jump_ns and t >= self.qualified_after:
            fit = self.keep_stationary_fit(self.world_odom)
            good, score, static = self.alignment.support(self.scan_xyz, fit)
            if good:
                self.scan_supported = True
                self.support_ns, self.score = t, score
                fit_cloud = static
        if self.scan_supported or (not trusted and len(fit_cloud) >= 35):
            self.recent_scans.append((t, fit_cloud))
        # Point-LIO's camera_init is the project odom origin, before the map correction.
        if self.scan_supported or not trusted:
            self.scan_msg = cloud_msg(fit_cloud, "odom", msg.header.stamp)
        if self.recovery_pose is None and (self.scan_supported or not trusted) and len(fit_cloud) >= 35:
            self.scan_pub.publish(self.scan_msg)

    def has_recent_support(self):
        return bool(self.support_ns and self.sim.ns-self.support_ns <= COAST_NS)

    def discard_fit(self):
        if self.fit_job is not None:
            self.fit_job[1].cancel()
            self.fit_job = None

    def reset_alignment(self):
        self.world_odom = None
        self.support_ns = self.odom_jump_ns = self.align_ns = 0
        self.scan_supported = False
        self.recent_scans.clear()
        self.discard_fit()
        self.score = (math.inf, 0.)

    def start_lio(self):
        from ament_index_python.packages import get_package_prefix
        exe = Path(get_package_prefix("point_lio")) / "lib/point_lio/pointlio_mapping"
        self.lio = subprocess.Popen([str(exe), "--ros-args", "-r", "__node:=point_lio",
                                     "--params-file", str(ROOT / "config/point_lio.yaml")], cwd=ROOT)

    def stop_lio(self):
        if self.lio is not None and self.lio.poll() is None:
            self.lio.send_signal(signal.SIGINT)
            try:
                self.lio.wait(.4)
            except subprocess.TimeoutExpired:
                self.lio.kill()
                self.lio.wait()

    def on_teleport(self, msg):
        if msg.header.frame_id != "map":
            return
        target = np.array([msg.pose.position.x, msg.pose.position.y])
        try:
            yaw = math.atan2(*(rotation(msg.pose.orientation)[:2, 0][::-1]))
        except ValueError:
            return
        if (not np.isfinite(target).all() or not self.map.navigable(target)
                or self.map.in_low_lane(target) or self.map.road_wall_margin(target, yaw) < .06
                or not self.sim.obstacles.ego_clear(target)):
            self.get_logger().warning("Teleport requires an open blue cell outside the passages")
            self.jump_pub.publish(PoseStamped(header=msg.header))
            return
        self.clear_goal()
        self.demo = self.crossing = self.phase = self.crossing_heading = None
        self.sim.teleport(target, yaw, self.chassis_spin)
        self.command[2] = self.chassis_spin
        self.yaw_motion.clear()
        self.yaw_motion.append((self.sim.ns, 0.))
        self.attitude_motion.clear()
        self.attitude_motion.append((self.sim.ns, np.eye(3)))
        self.right_scan = None
        self.drive_yaw = yaw
        self.localized = False
        self.estimate = self.odom = self.xy_track = self.scan_xyz = self.scan_msg = None
        self.scan_ns = self.last_recovery_scan = 0
        self.reset_alignment()
        self.obstacles.reset()
        self.blocked_gates.clear()
        self.update_planning_grid()
        self.odom_level = np.eye(4)
        self.recovery_anchor = None
        self.recovery_floor_ns = self.sim.ns + 5_000_000
        self.qualified_after = self.recovery_floor_ns
        self.test_epoch += 1
        self.recovery_pose = ()  # collecting fresh sensor data
        self.spin_scan = SpinScan()
        self.stop_lio()
        self.start_lio()
        self.jump_pub.publish(pose_msg(self.sim.pose[:3, 3], self.sim.rot, stamp(self.sim.ns)))
        self.aligned_pub.publish(cloud_msg(np.empty((0, 3)), "map", stamp(self.sim.ns)))
        self.visibility_pub.publish(cloud_msg(np.empty((0, 4)), "map", stamp(self.sim.ns), ("kind",)))
        self.publish_pose_and_joints(stamp(self.sim.ns))
        self.say("RELOCALIZING_GLOBAL")

    def recover(self):
        if (not self.recovery.done() or self.odom is None or self.scan_xyz is None or len(self.scan_xyz) < 35
                or self.sim.ns-self.scan_ns > 300_000_000):
            return
        if self.recovery_job is not None:
            epoch, job = self.recovery_job
            if not job.done():
                return
            self.recovery_job = None
            result = job.result()
            if result is not None and epoch == self.test_epoch:
                world_reference, loss = result
                reference_base = self.spin_scan.frame_at(self.odom[0])
                if reference_base is not None:
                    fit = world_reference @ reference_base @ np.linalg.inv(self.odom[1])
                    d, _ = self.prior.query(self.scan_xyz @ fit[:3, :3].T+fit[:3, 3])
                    world_base = fit @ self.odom[1]
                    if (np.median(d) < .105 and np.mean(d < .22) > .73
                            and self.map.navigable(world_base[:2, 3])):
                        r = planar(math.atan2(fit[1, 0], fit[0, 0]))
                        self.odom_level = rigid(r.T @ fit[:3, :3], np.zeros(3))
                        self.world_odom = rigid(r, fit[:3, 3])
                        self.odom = self.odom[0], self.odom_level @ self.odom[1]
                        fresh = self.scan_xyz @ self.odom_level[:3, :3].T
                        self.recent_scans.clear()
                        self.scan_xyz = fresh
                        self.scan_msg = cloud_msg(fresh, "odom", stamp(self.scan_ns))
                        self.scan_pub.publish(self.scan_msg)
                        self.tf_pub.sendTransform(tf_msg("odom", "base_link", self.odom[1], stamp(self.odom[0])))
                        self.score = float(np.median(d)), float(np.mean(d < .22))
                        self.align_ns = self.scan_ns
                        self.recovery_pose = self.sim.ns, loss
                        self.recovery_anchor = world_base[:3, 3].copy()
                        self.spin_scan = None
                        return
        if (len(self.spin_scan.clouds) < 320
                or self.scan_ns-self.last_recovery_scan < 650_000_000):
            return
        self.last_recovery_scan = self.scan_ns
        self.recovery_job = self.test_epoch, self.recovery_pool.submit(
            self.recovery.result().solve, self.spin_scan.cloud(),
            self.recovery_start if self.test_epoch == 0 else None)

    def on_seed(self, msg):
        if self.recovery_pose is not None:
            return
        if self.crossing is not None:
            self.get_logger().warning("Relocalization seed deferred: finish crossing first")
            return
        if msg.header.frame_id != "map" or self.odom is None:
            self.get_logger().warning("2D Pose Estimate requires a map pose and active Point-LIO")
            return
        xy = [msg.pose.pose.position.x, msg.pose.pose.position.y]
        if not self.map.passable(xy):
            self.get_logger().warning("Choose a drivable initial pose")
            return
        self.clear_goal()
        self.localized = False
        self.estimate = None
        self.recovery_anchor = None
        self.qualified_after = self.sim.ns + 750_000_000
        self.reset_alignment()
        self.xy_track = None
        self.obstacles.reset()
        self.update_planning_grid()
        msg.pose.pose.position.z = float(self.map.ground(xy)[0] + ROBOT["base_z_above_ground"])
        self.seed_pub.publish(msg)
        self.say("RELOCALIZING")

    def on_goal_pose(self, msg):
        self.set_goal(msg.header.frame_id, [msg.pose.position.x, msg.pose.position.y])

    def on_goal_point(self, msg):
        self.set_goal(msg.header.frame_id, [msg.point.x, msg.point.y])

    def clear_goal(self):
        self.generation += 1
        self.goal = self.route = None
        self.legs.clear()
        self.pending = None
        self.waiting_path = False
        self.plan_after = self.plan_deadline = 0.
        self.blocked_since = None
        self.motion_watch = None
        self.passage_attempts.clear()
        self.command[:] = 0.
        self.mpc.reset()
        self.publish_path(self.route_pub, [])
        self.publish_path(self.pred_pub, [])

    def set_goal(self, frame, xy):
        xy = np.asarray(xy, dtype=float)
        if frame != "map" or not np.all(np.isfinite(xy)):
            return
        if self.status == "RELOCALIZING_GLOBAL":
            self.get_logger().warning("Wait for global relocalization before sending a navigation goal")
            return
        if not self.map.navigable(xy) or self.map.in_low_lane(xy):
            self.get_logger().warning(f"Blocked goal at {xy.round(2).tolist()}; choose an accessible cell")
            if self.goal is None:
                self.say("GOAL_BLOCKED")
            return
        if self.crossing is not None:
            self.pending = xy
            if self.phase == "trapped":
                self.escape_attempts = 0
                self.escape_retry = self.now
            self.get_logger().info("New goal queued until the vehicle has cleared the passage")
            return
        self.clear_goal()
        self.goal = xy
        self.get_logger().info(f"Goal requested at {xy.round(3).tolist()}")
        self.retries, self.mpc_fail = 0, 0
        self.say("GOAL_QUEUED")
        self.request_plan()

    def request_plan(self):
        if (self.goal is None or not self.localized or self.estimate is None
                or self.waiting_path or self.now < self.plan_after):
            return
        if not self.client.server_is_ready():
            return
        start = self.estimate[:2, 3]
        if not self.map.navigable(start):
            self.get_logger().warning("Estimated position is outside the navigable costmap")
            self.clear_goal()
            self.say("START_BLOCKED")
            return
        if self.map.component(start) != self.map.component(self.goal):
            self.get_logger().warning("Start and goal are in disconnected traversable areas")
            self.clear_goal()
            self.say("GOAL_UNREACHABLE")
            return
        if not self.planning_grid.navigable(self.goal):
            self.defer_plan()
            return
        req = ComputePathToPose.Goal()
        now = stamp(self.sim.ns)
        req.start = pose_msg([*start, 0.], np.eye(3), now)
        req.goal = pose_msg([*self.goal, 0.], np.eye(3), now)
        req.planner_id, req.use_start = "GridBased", True
        self.waiting_path = True
        self.plan_deadline = self.now+4.
        token = self.generation
        self.client.send_goal_async(req).add_done_callback(lambda f: self.on_goal_handle(f, token))
        self.say("PLANNING")

    def on_goal_handle(self, future, token):
        ack = future.result()
        if token != self.generation:
            if ack.accepted:
                ack.cancel_goal_async()
            return
        if not ack.accepted:
            self.plan_failed("Nav2 rejected the request")
            return
        ack.get_result_async().add_done_callback(lambda f: self.on_path(f, token))

    def plan_failed(self, reason):
        self.get_logger().warning(reason)
        if self.blocked_since is not None or self.obstacles.tracks or self.blocked_gates:
            self.defer_plan()
            return
        self.clear_goal()
        self.say("NO_PATH")

    def defer_plan(self):
        self.waiting_path = False
        self.command[:] = 0.
        if self.blocked_since is None:
            self.blocked_since = self.now
        if self.now-self.blocked_since > 32.:
            self.clear_goal()
            self.say("DYNAMIC_NO_PATH")
        else:
            self.plan_after = self.now+.85
            self.say("WAITING_FOR_ROUTE")

    def replan(self, dynamic=False):
        self.generation += 1
        self.waiting_path = False
        self.route = None
        self.legs.clear()
        self.command[:] = 0.
        self.mpc.reset()
        self.mpc_fail = 0
        self.motion_watch = None
        self.publish_path(self.route_pub, [])
        self.publish_path(self.pred_pub, [])
        if dynamic and self.blocked_since is None:
            self.blocked_since = self.now
        # Let Nav2 ingest the full map snapshot before requesting a route.
        self.plan_after = self.now+.25
        self.say("REPLANNING")

    def on_path(self, future, token):
        if token != self.generation:
            return
        self.waiting_path = False
        result = future.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.plan_failed(f"Nav2 planner status {result.status}")
            return
        points = [[p.pose.position.x, p.pose.position.y] for p in result.result.path.poses]
        if not points or np.linalg.norm(np.asarray(points[-1])-self.goal) > .08:
            self.plan_failed("Nav2 did not reach the requested goal")
            return
        try:
            # NavFn can clear its start cell if the vehicle is already in the
            # inflated margin. Keep the static start valid for local escape.
            map_cost = self.planning_grid.cost.copy()
            start_cell = self.map.cell(self.estimate[:2, 3])
            if self.map.inside(*start_cell):
                c, r = start_cell
                map_cost[r, c] = self.map.cost[r, c]
            grid = PlanningGrid(self.map, map_cost)
            legs = split_route(np.vstack((self.estimate[:2, 3], points, self.goal)), grid)
            for item in legs:
                if isinstance(item, Crossing) and not grid.segment(item.entry, item.exit):
                    raise ValueError(f"Passage route obstructed: {item.passage.name}")
            self.legs = deque(item if isinstance(item, Crossing) else Route(item, grid) for item in legs)
            display_path = np.vstack([item.points if isinstance(item, Route) else
                                      [item.entry, item.fold_point, item.exit] for item in self.legs])
            self.route = self.legs.popleft()
        except ValueError as e:
            self.plan_failed(str(e))
            return
        self.publish_path(self.route_pub, display_path)
        self.mpc.reset()
        self.say("TRACKING_MPC")

    def locate(self):
        now = self.sim.ns
        self.localized = False
        self.localization_mode = "ACQUIRING" if self.world_odom is None else "LOST"
        if self.recovery_pose == ():
            self.recover()
            if self.recovery_pose == ():
                return None
        if self.recovery_pose is not None:
            accepted_at, loss = self.recovery_pose
            # Seed the upstream refinement from the recovered sensor fit once
            # TF and the first fresh registered cloud have reached the node.
            if now-accepted_at >= 250_000_000 and self.odom is not None:
                world_base = self.world_odom @ self.odom[1]
                estimate = pose_msg(world_base[:3, 3], world_base[:3, :3], stamp(now))
                seed = PoseWithCovarianceStamped(header=estimate.header)
                seed.pose.pose = estimate.pose
                self.seed_pub.publish(seed)
                self.get_logger().info(f"Blind prior registration accepted, residual {loss:.3f} m")
                self.recovery_pose = None
                self.qualified_after = now + 350_000_000
            elif self.scan_msg is not None:
                self.scan_pub.publish(self.scan_msg)
            return None
        if (self.odom is None or not 0 <= now-self.odom[0] < ODOM_FRESH_NS
                or now < self.qualified_after):
            return None
        fresh_scan = (self.scan_xyz is not None and self.scan_ns >= self.qualified_after
                      and self.scan_ns > self.odom_jump_ns and now-self.scan_ns <= SCAN_FRESH_NS)
        if fresh_scan:
            self.update_fit()
        if not self.has_recent_support():
            return None
        self.localized = True
        self.localization_mode = "TRACKING" if fresh_scan and self.scan_supported else "ODOM_ONLY"
        world_odom = self.world_odom
        if self.localization_mode == "TRACKING":
            world_odom = self.world_odom = self.keep_stationary_fit(world_odom)
        self.tf_pub.sendTransform(tf_msg("map", "odom", world_odom, stamp(now)))
        if self.scan_xyz is not None and self.aligned_pub.get_subscription_count():
            cloud = self.scan_xyz @ world_odom[:3, :3].T + world_odom[:3, 3]
            self.aligned_pub.publish(cloud_msg(cloud, "map", stamp(self.scan_ns)))
        odom_ns, estimate = self.odom
        estimate = world_odom @ estimate
        # Track horizontal motion at the odometry timestamp, then predict to now.
        # Differencing two noisy scans would amplify point match jitter on the waves.
        xy = estimate[:2, 3]
        if self.xy_track is None or odom_ns-self.xy_track[0] > 350_000_000:
            self.xy_track = (odom_ns, xy.copy(), np.zeros(2))
        elif odom_ns > self.xy_track[0]:
            prev_ns, prev_xy, speed = self.xy_track
            dt = (odom_ns-prev_ns)*1e-9
            prediction = prev_xy + speed*dt
            innovation = xy - prediction
            speed = np.clip(speed + .16*innovation/max(.05, dt), -1.15, 1.15)
            self.xy_track = (odom_ns, prediction+.55*innovation, speed)
        _, xy, speed = self.xy_track
        estimate[:2, 3] = xy + speed*min(.11, (now-odom_ns)*1e-9)
        # Integrate the measured chassis yaw rate through scan/transport latency.
        # The map heading still comes from localization.
        times, headings = zip(*self.yaw_motion)
        delta = headings[-1]-np.interp(odom_ns, times, headings)
        estimate[:3, :3] = planar(delta) @ estimate[:3, :3]
        return estimate

    def update_fit(self):
        # While the latest scan is occluded, keep the last trusted transform and
        # reject even completed fits. The worker never mutates the accepted pose.
        trusted = self.has_recent_support()
        if self.fit_job is not None:
            source_ns, job = self.fit_job
            if not job.done():
                return
            self.fit_job = None
            if self.sim.ns-source_ns <= 700_000_000 and (self.scan_supported or not trusted):
                fit = job.result()
                if trusted:
                    fit = limit_correction(self.world_odom, fit, self.odom[1][:3, 3])
                fit = self.keep_stationary_fit(fit)
                good, score, static = self.alignment.support(self.scan_xyz, fit)
                if good:
                    self.world_odom = fit
                    self.support_ns, self.score = self.scan_ns, score
                    self.scan_supported = True
                    if not trusted:
                        self.recent_scans.clear()
                        self.recent_scans.append((self.scan_ns, static))
                        self.xy_track = None

        if (self.scan_ns-self.align_ns < 390_000_000 or len(self.scan_xyz) < 35
                or (trusted and not self.scan_supported)):
            return
        old = self.world_odom if self.has_recent_support() else None
        proposal = None
        try:
            msg = self.tf.lookup_transform("map", "gicp_candidate", Time())
            candidate_ns = ns_of(msg.header.stamp)
            if self.sim.ns-candidate_ns <= SCAN_FRESH_NS and candidate_ns >= self.qualified_after:
                t = msg.transform.translation
                proposal = rigid(rotation(msg.transform.rotation), [t.x, t.y, t.z])
        except TransformException:
            pass
        if old is None and proposal is None:
            return
        # Registered scans share the odom frame. Several static views make the
        # fit less sensitive to geometry that repeats in any one scan.
        window = [xyz for t, xyz in self.recent_scans if 0 <= self.scan_ns-t < 550_000_000]
        fit_cloud = np.vstack(window) if window else self.scan_xyz
        self.align_ns = self.scan_ns
        self.fit_job = self.scan_ns, self.fit_pool.submit(self.alignment.solve, fit_cloud, proposal, old)

    def keep_stationary_fit(self, fit):
        if self.recovery_anchor is None:
            return fit
        # A successful blind match provides position while the test commands
        # zero translation. Correct LIO drift during the subsequent spin
        # without using the teleport coordinates. Yaw still comes from LIO.
        corrected = fit.copy()
        corrected[:3, 3] = self.recovery_anchor - corrected[:3, :3] @ self.odom[1][:3, 3]
        return corrected

    def track(self, xy, cruise=OPEN_CRUISE):
        if self.crossing is None:
            cruise = min(cruise, self.obstacles.cruise_limit(xy))
        if self.localization_mode == "ODOM_ONLY":
            # Ease off only if the interruption persists. Preserve low-speed
            # passage and close-obstacle limits while odometry is usable.
            scan_age = (self.sim.ns-self.support_ns)*1e-9
            cruise = min(cruise, float(np.interp(scan_age, [.20, 1.35], [OPEN_CRUISE, .48])))
        v, prediction = self.mpc.command(self.route, xy, cruise=cruise, obstacles=self.obstacles)
        self.command[:2] = v
        if np.linalg.norm(v) > .005:
            self.recovery_anchor = None
        self.publish_path(self.pred_pub, prediction if prediction is not None else [])
        return prediction is not None

    def yield_in_open_space(self, xy):
        velocity = self.xy_track[2] if self.xy_track is not None else np.zeros(2)
        result = self.obstacles.yield_trajectory(xy, velocity)
        if result is None:
            return False
        v, prediction = result
        self.command[:2], self.command[2] = v, self.chassis_spin
        self.mpc.last = v
        self.publish_path(self.pred_pub, prediction)
        self.say("DYNAMIC_YIELD")
        return True

    def finish_passage(self):
        self.get_logger().info(f"Passage completed: {self.crossing.passage.name}")
        self.crossing = self.phase = self.crossing_heading = None
        self.phase_watch = self.motion_watch = None
        self.route = self.legs.popleft()
        if self.pending is not None:
            xy, self.pending = self.pending, None
            self.set_goal("map", xy)

    def home_gimbal(self):
        self.command[:2] = 0.
        self.sim.lock_gimbal = True
        self.phase = "home"
        self.say("PASSAGE_HOME")

    def update_passage(self, xy, yaw):
        crossing = self.crossing
        if self.phase in ("retreat", "trapped", "abort_unfold"):
            self.update_escape(xy, yaw)
            return
        phase = self.phase
        progress = crossing.progress(xy)
        timed_motion = phase in ("approach", "cross", "unfold", "depart")
        limit = 1.75 if timed_motion else 3.2
        if self.phase_watch is None or self.phase_watch[0] != phase:
            self.phase_watch = (phase, progress, self.now)
        elif timed_motion and progress > self.phase_watch[1]+.065:
            self.phase_watch = (phase, progress, self.now)
        blocked_ahead = (phase in ("align", "approach", "home", "fold")
                         and self.obstacles.blocks_lane(crossing.fold_point, crossing.exit))
        if blocked_ahead:
            self.command[:] = 0.
            self.mpc.reset()
            self.publish_path(self.pred_pub, [])
            self.say("PASSAGE_BLOCKED")
        else:
            self.run_passage(xy, yaw)
        if self.phase == phase and self.now-self.phase_watch[2] >= limit:
            self.begin_escape(xy, forward=progress > crossing.release_distance)

    def begin_escape(self, xy, forward=False):
        crossing = self.crossing
        self.command[:] = 0.
        self.mpc.reset()
        self.publish_path(self.pred_pub, [])
        self.escape_attempts += 1
        self.escape = crossing if forward else Crossing(crossing.passage, -crossing.direction)
        goal = crossing.exit if forward else crossing.entry
        self.escape_route = Route(np.array([xy, goal]), self.map, simplify=False)
        self.phase_watch = ("retreat", self.escape.progress(xy), self.now)
        self.phase = "retreat"
        self.sim.active_passage = crossing.passage
        self.get_logger().info(f"Recovering from {crossing.passage.name}: {'exit' if forward else 'back to entry'}")
        self.say("PASSAGE_RETREAT")

    def update_escape(self, xy, yaw):
        crossing = self.crossing
        gate = crossing.passage
        self.command[:] = 0.
        if self.phase == "abort_unfold":
            if (abs(self.sim.joints[1][0]) < math.radians(3.)
                    and abs(self.sim.joints[2][0]) < math.radians(3.)):
                self.sim.lock_gimbal = False
                self.crossing = self.phase = self.crossing_heading = self.escape = self.escape_route = None
                self.phase_watch = None
                count = self.passage_attempts.get(gate.name, 0)+1
                self.passage_attempts[gate.name] = count
                self.blocked_gates[gate.name] = self.now + min(18., 7.+3.*(count-1))
                pending, self.pending = self.pending, None
                if pending is not None:
                    self.set_goal("map", pending)
                elif count >= 3:
                    self.clear_goal()
                    self.say("PASSAGE_NO_ROUTE")
                else:
                    self.replan(dynamic=True)
            elif self.now-self.escape_retry > 3.:
                self.say("PASSAGE_GIMBAL_FAULT")
            return

        if self.phase == "trapped":
            self.say("PASSAGE_TRAPPED")
            if self.now < self.escape_retry:
                return
            self.escape_retry = self.now+1.
            # A collision-free way out must be visible before retrying. Each
            # try is bounded even if a mechanical interlock is holding the car.
            options = (crossing.entry, crossing.exit)
            blocked = [self.obstacles.blocks_lane(xy, target) for target in options]
            if self.trapped_blocked and not all(blocked):
                self.escape_attempts = 0
            self.trapped_blocked = all(blocked)
            for forward, occupied in enumerate(blocked):
                if self.escape_attempts < 4 and not occupied:
                    self.begin_escape(xy, forward=forward)
                    break
            return

        progress = self.escape.progress(xy)
        if self.phase_watch is None:
            self.phase_watch = ("retreat", progress, self.now)
        heading_error = wrap(self.crossing_heading-yaw)
        self.command[2] = np.clip(4.*heading_error, -1.8, 1.8)
        goal = self.escape_route.points[-1]
        stopped = np.linalg.norm(self.sim.v[:2]) < .08
        if ((np.linalg.norm(goal-xy) < .13 or progress >= self.escape.progress(goal))
                and self.sim.can_unfold(self.escape)):
            if stopped:
                self.command[2] = 0.
                self.sim.active_passage = None
                self.sim.fold_gimbal = False
                self.phase = "abort_unfold"
                self.escape_retry = self.now
                self.say("PASSAGE_CLEARING")
            return
        # Maintain both the latched yaw and the folded geometry until the
        # independent simulator interlock confirms the whole chassis is clear.
        needs_fold = not self.sim.can_unfold(self.escape)
        if needs_fold:
            self.sim.lock_gimbal = self.sim.fold_gimbal = True
        if (not needs_fold or gate.ready(self.sim.joints)) and abs(heading_error) <= math.radians(5.):
            v, prediction = self.mpc.command(self.escape_route, xy, cruise=.28, obstacles=self.obstacles)
            self.command[:2] = v
            self.publish_path(self.pred_pub, prediction if prediction is not None else [])
        if progress > self.phase_watch[1]+.06:
            self.phase_watch = ("retreat", progress, self.now)
        elif self.now-self.phase_watch[2] > 3.1:
            self.phase = "trapped"
            self.escape_retry = self.now+.6
            self.trapped_blocked = False
            self.command[:] = 0.
            self.mpc.reset()
            self.publish_path(self.pred_pub, [])
            self.say("PASSAGE_TRAPPED")

    def run_passage(self, xy, yaw):
        crossing = self.crossing
        gate = crossing.passage
        joints = self.sim.joints
        (gimbal, gimbal_rate), (roll, roll_rate), (tuck, _) = joints
        heading_error = wrap(self.crossing_heading-yaw)
        self.command[:] = 0.
        if self.phase in ("align", "approach", "home", "fold", "depart"):
            self.command[2] = np.clip(4.*heading_error, -2.4, 2.4)
        aligned = abs(heading_error) < math.radians(2.) and abs(self.sim.v[2]) < .12
        if self.phase == "align":
            self.say("PASSAGE_ALIGN")
            if aligned and np.linalg.norm(self.sim.v[:2]) < .045:
                if gate.early_align:
                    self.route = Route(np.array([crossing.entry, crossing.fold_point]), self.map)
                    self.mpc.reset()
                    self.phase = "approach"
                    self.say("PASSAGE_APPROACH")
                else:
                    self.home_gimbal()
        elif self.phase == "approach":
            self.say("PASSAGE_APPROACH")
            if (np.linalg.norm(crossing.fold_point-xy) < .072
                    and np.linalg.norm(self.sim.v[:2]) < .11):
                self.home_gimbal()
            else:
                self.track(xy, cruise=.52)
        elif self.phase == "home":
            self.say("PASSAGE_HOME")
            if aligned and np.linalg.norm(self.sim.v[:2]) < .045 and abs(wrap(gimbal)) < math.radians(2.) and abs(gimbal_rate) < .12:
                self.phase = "fold"
                self.sim.fold_gimbal = True
                self.say("PASSAGE_FOLD")
        elif self.phase == "fold":
            self.say("PASSAGE_FOLD")
            if gate.ready(joints) and abs(heading_error) < math.radians(2.5) and abs(self.sim.v[2]) < .10:
                self.route = Route(np.array([crossing.fold_point, crossing.exit]), self.map)
                self.sim.active_passage = gate
                self.phase = "cross"
                self.mpc.reset()
        elif self.phase == "cross":
            if not gate.ready(joints):
                self.say("PASSAGE_HOLD")
                self.mpc.reset()
                return
            if (crossing.progress(xy) >= crossing.release_distance-.045
                    and self.sim.can_unfold(crossing)):
                self.sim.active_passage = None
                self.sim.fold_gimbal = False
                self.phase = "unfold"
                self.say("PASSAGE_RECOVER")
                self.track(xy, cruise=.30)
            elif self.track(xy, cruise=.30):
                self.say("PASSAGE_CROSS")
            else:
                self.say("PASSAGE_HOLD")
        elif self.phase == "unfold":
            self.say("PASSAGE_RECOVER")
            self.track(xy, cruise=.30)
            if abs(roll) < math.radians(3.) and abs(roll_rate) < .14 and abs(tuck) < math.radians(3.):
                self.sim.lock_gimbal = False
                if gate.early_align:
                    self.phase = "depart"
                    self.say("PASSAGE_DEPART")
                else:
                    self.finish_passage()
        else:  # The gimbal is free; the chassis holds heading through the exit lane.
            self.say("PASSAGE_DEPART")
            exit_progress = crossing.progress(crossing.exit)
            if (crossing.progress(xy) >= exit_progress-.075
                    and crossing.progress(self.sim.xy) >= exit_progress-.12):
                self.finish_passage()
            else:
                self.track(xy, cruise=.52)

    def update_navigation(self, scan):
        was_localized = self.localized
        self.estimate = self.locate()
        if scan is not None:
            self.update_obstacles(scan)
        self.update_planning_grid()
        now = stamp(self.sim.ns)
        if self.estimate is None:
            self.command[:] = 0.
            if self.status == "RELOCALIZING_GLOBAL":
                self.command[2] = self.chassis_spin
            self.mpc.reset()
            self.phase_watch = None
            if was_localized:
                self.say("LOCALIZATION_LOST")
        else:
            e = self.estimate
            xy = e[:2, 3]
            yaw = math.atan2(e[1, 0], e[0, 0])
            self.drive_yaw = yaw
            self.pose_pub.publish(pose_msg(e[:3, 3], e[:3, :3], now))
            if not was_localized and self.goal is None:
                self.say("LOCALIZED")
            if self.crossing is not None:
                self.update_passage(xy, yaw)
            elif self.demo is not None and self.sim.tick > 540:
                demo, self.demo = self.demo, None
                self.set_goal("map", demo)
            elif self.goal is not None and self.route is None:
                self.command[:] = 0.
                if self.waiting_path and self.now > self.plan_deadline:
                    self.generation += 1
                    self.plan_failed("Nav2 planning request timed out")
                if self.goal is not None and not self.waiting_path and self.yield_in_open_space(xy):
                    self.plan_after = max(self.plan_after, self.now+.25)
                else:
                    self.request_plan()
            elif self.route is not None:
                leg_target = self.route.points[-1]
                has_crossing = bool(self.legs)
                stopped = np.linalg.norm(self.sim.v[:2]) < (.12 if has_crossing else .24)
                if np.linalg.norm(leg_target-xy) < (.075 if has_crossing else .12) and stopped:
                    if has_crossing:
                        self.crossing = self.legs.popleft()
                        self.crossing_heading = self.crossing.nearest_heading(yaw)
                        self.phase = "align"
                        self.phase_watch = None
                        self.escape_attempts = 0
                        self.command[:] = 0.
                        self.mpc.reset()
                        self.get_logger().info(f"Preparing passage: {self.crossing.passage.name}")
                        self.say("PASSAGE_ALIGN")
                    else:
                        self.get_logger().info(f"Goal reached at {xy.round(3).tolist()}")
                        self.clear_goal()
                        self.say("ARRIVED")
                else:
                    self.command[2] = self.chassis_spin
                    if self.motion_watch is None or np.linalg.norm(xy-self.motion_watch[0]) > .09:
                        if self.motion_watch is not None:
                            self.blocked_since = None
                        self.motion_watch = (xy.copy(), self.now)
                    stalled = self.now-self.motion_watch[1] > 2.35
                    if self.track(xy):
                        self.mpc_fail = 0
                        self.say("TRACKING_MPC")
                    elif self.yield_in_open_space(xy):
                        self.mpc_fail = 0
                        self.motion_watch = (xy.copy(), self.now)
                        stalled = False
                    else:
                        self.mpc_fail += 1
                        self.say("DYNAMIC_HOLD" if self.obstacles.tracks else "MPC_HOLD")
                    if self.mpc_fail >= 7 or stalled:
                        if self.obstacles.tracks or self.blocked_since is not None:
                            if self.blocked_since is not None and self.now-self.blocked_since > 32.:
                                self.clear_goal()
                                self.say("DYNAMIC_NO_PATH")
                            else:
                                self.replan(dynamic=True)
                        elif self.retries < 2:
                            self.retries += 1
                            self.replan()
                        else:
                            self.clear_goal()
                            self.say("MPC_NO_SAFE_TRAJECTORY")
            elif self.goal is None:
                self.command[:] = (0., 0., self.chassis_spin)
        if self.file:
            p = self.sim.pose[:3, 3]
            e = self.estimate[:3, 3] if self.estimate is not None else np.full(3, np.nan)
            self.record.writerow([self.sim.ns*1e-9, *p, *e, np.linalg.norm(p[:2]-e[:2]), self.status,
                                  *self.score, self.sim.stops, self.sim.yaw, *self.sim.joints[0],
                                  self.sim.joints[1][0], self.sim.joints[2][0], self.sim.interlock_holds,
                                  self.crossing.passage.name if self.crossing is not None else "",
                                  self.sim.v[2], self.sim.gimbal_ground_rate,
                                  self.drive_yaw if self.estimate is not None else math.nan,
                                  int(self.sim.lock_gimbal), self.test_epoch, len(self.obstacles.tracks),
                                  self.sim.actor_stops, *(v for name in NAMES for v in
                                      (self.sim.obstacles.actors[name].xy if name in self.sim.obstacles.actors
                                       else (math.nan, math.nan))), self.localization_mode,
                                  (self.sim.ns-self.support_ns)*1e-9 if self.support_ns else math.nan,
                                  np.linalg.norm(self.sim.v[:2]), np.linalg.norm(self.command[:2])])

    def publish_pose_and_joints(self, now):
        self.truth_pub.publish(pose_msg(self.sim.data.mocap_pos[0], self.sim.rot, now))
        joints = JointState()
        joints.header.stamp = now
        joints.name = ["large_yaw", "fold_roll", "small_yaw"]
        pos, rates = zip(*self.sim.joints)
        joints.position = list(pos)
        joints.velocity = list(rates)
        self.joints_pub.publish(joints)
        if self.sim.obstacles.actors and self.actors_pub.get_subscription_count():
            msg = PoseArray()
            msg.header.frame_id, msg.header.stamp = "map", now
            for name in NAMES:
                actor = self.sim.obstacles.actors.get(name)
                # A disabled actor is below the field. Array order stays fixed.
                xyz = self.sim.data.mocap_pos[actor.mocap] if actor else (0., 0., -10.)
                r = self.sim.data.xmat[actor.body].reshape(3, 3) if actor else np.eye(3)
                msg.poses.append(pose_msg(xyz, r, now).pose)
            self.actors_pub.publish(msg)

    def tick(self):
        elapsed = self.sim.tick*DT
        if self.bump_on_passage and self.phase == "cross":
            gate = self.crossing.passage
            if abs(self.crossing.progress(self.sim.xy)) < gate.roof_half_depth*.65:
                self.bump_at = elapsed
                self.bump_on_passage = False
        self.sim.external_yaw_torque = (-2.0 if self.bump_at <= elapsed < self.bump_at+.12 else 0.)
        body_command = self.command.copy()
        if self.sim.tick % 20 == 0:
            self.sim.show_visibility = bool(self.visibility_pub.get_subscription_count())
        # MPC velocity lives in map axes. Refresh the conversion as the chassis spins.
        body_command[:2] = planar(-self.drive_yaw)[:2, :2] @ body_command[:2]
        accel, gyro, scan = self.sim.advance(body_command)
        if self.sim.avoid:
            prev = self.attitude_motion[-1][1]
            self.attitude_motion.append((self.sim.ns, prev @ Rotation.from_rotvec(gyro*DT).as_matrix()))
        if self.spin_scan is not None:
            self.spin_scan.observe(self.sim.ns, accel, gyro, DT, self.sim.latest_imu_points)
        heading_delta = self.sim.v[2]*DT
        self.yaw_motion.append((self.sim.ns, self.yaw_motion[-1][1]+heading_delta))
        self.drive_yaw = wrap(self.drive_yaw+heading_delta)
        now = stamp(self.sim.ns)
        if self.sim.tick % 4 == 0:
            self.clock_pub.publish(ClockMsg(clock=now))
            msg = Twist()
            fill(msg.linear, [*body_command[:2], 0.])
            msg.angular.z = float(body_command[2])
            self.twist_pub.publish(msg)
        self.tf_pub.sendTransform(tf_msg("base_link", "large_yaw", platform_in_base(self.sim.joints[0][0]), now))
        if self.sim.tick % 8 == 0:
            self.publish_pose_and_joints(now)
        imu = Imu()
        imu.header.frame_id, imu.header.stamp = "imu", now
        imu.orientation_covariance[0] = -1.
        fill(imu.linear_acceleration, accel)
        fill(imu.angular_velocity, gyro)
        self.imu_pub.publish(imu)
        if scan is not None and len(scan.xyz):
            self.publish_lidar(self.compensated_pub, "imu", scan, scan.compensated_xyz)
            if self.lidar_pub.get_subscription_count():
                self.publish_lidar(self.lidar_pub, LIDAR["frame"], scan, scan.xyz)
        if scan is not None and len(scan.visibility):
            self.visibility_pub.publish(cloud_msg(scan.visibility, "map", now, ("kind",)))
        if scan is not None:
            self.right_scan = scan
        if self.sim.tick % 20 == 0:
            right_scan, self.right_scan = self.right_scan, None
            self.update_navigation(right_scan)

    @staticmethod
    def publish_lidar(pub, frame, scan, xyz):
        msg = CustomMsg()
        msg.header.frame_id, msg.header.stamp = frame, stamp(scan.stamp_ns)
        msg.timebase = scan.stamp_ns
        msg.point_num = len(xyz)
        msg.points = [CustomPoint(x=float(x), y=float(y), z=float(z), offset_time=int(t),
                                  reflectivity=120, line=i % 4)
                      for i, ((x, y, z), t) in enumerate(zip(xyz, scan.offsets_ns))]
        pub.publish(msg)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--spawn", nargs=2, type=float, required=True)
    p.add_argument("--yaw", type=float, default=0.)
    p.add_argument("--chassis-spin", type=float, default=CHASSIS_SPIN_RATE)
    p.add_argument("--gimbal-spin", type=float, default=GROUND_SPIN_RATE)
    p.add_argument("--gimbal-bump-at", type=lambda s: None if s == "passage" else float(s), default=math.inf)
    p.add_argument("--demo", nargs=2, type=float)
    p.add_argument("--csv", type=Path)
    p.add_argument("--prior", type=Path, default=ASSETS / "prior.pcd")
    p.add_argument("--centered-imu", action="store_true")
    p.add_argument("--relocalize-demo", action="store_true")
    p.add_argument("--recovery-start", nargs=2, type=float)
    p.add_argument("--recovery-markers", action="store_true")
    p.add_argument("--no-dynamic-avoidance", action="store_true")
    for name in NAMES:
        p.add_argument(f"--{name}-spawn", default="off")
    args, ros_args = p.parse_known_args()
    args.obstacle_spawns = [None if s == "off" else tuple(map(float, s.split(",")))
                            for s in (getattr(args, name+"_spawn") for name in NAMES)]
    rclpy.init(args=ros_args)
    bridge = Bridge(args)
    try:
        rclpy.spin(bridge)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        bridge.stop_lio()
        bridge.fit_pool.shutdown(wait=True, cancel_futures=True)
        if bridge.recovery_pool is not None:
            bridge.recovery_pool.shutdown(wait=True, cancel_futures=True)
        if bridge.file:
            bridge.file.close()
        bridge.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
