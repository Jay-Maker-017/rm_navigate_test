"""A separate WSLg window rendering the live MuJoCo arena and robot."""
import argparse
import math
from pathlib import Path
import signal

import mujoco
import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped
from nav_msgs.msg import Path as PathMsg
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QImage, QPainter
from PyQt5.QtWidgets import QApplication, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from sensor_msgs.msg import JointState

from .gimbal import ground_heading, wrap
from .obstacle_robots import NAMES
from .scene import model_for_scene
from .terrain import Terrain
from .window_layout import place_paired

WIDTH, HEIGHT = 760, 480
LATCH = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class Viewport(QWidget):
    def __init__(self, change_camera):
        super().__init__()
        self.change_camera = change_camera
        self.image = None
        self.grab_point = None
        self.setMinimumSize(330, 265)
        self.setCursor(Qt.OpenHandCursor)

    def paintEvent(self, event):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#141e2b"))
        if self.image is None:
            p.setPen(QColor("#91a9be"))
            p.drawText(self.rect(), Qt.AlignCenter, "Waiting for MuJoCo state…")
        else:
            p.setRenderHint(QPainter.SmoothPixmapTransform)
            scale = min(self.width()/WIDTH, self.height()/HEIGHT)
            w, h = WIDTH*scale, HEIGHT*scale
            p.drawImage(QRectF((self.width()-w)*.5, (self.height()-h)*.5, w, h), self.image)

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.grab_point = QPointF(event.localPos())
            self.setCursor(Qt.ClosedHandCursor)

    def mouseMoveEvent(self, event):
        if self.grab_point is not None:
            new = event.localPos()
            delta = new - self.grab_point
            self.grab_point = QPointF(new)
            self.change_camera(-.45*delta.x(), .45*delta.y(), 1.)

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.grab_point = None
            self.setCursor(Qt.OpenHandCursor)

    def wheelEvent(self, event):
        self.change_camera(0., 0., .88**(event.angleDelta().y()/120))
        event.accept()


class Scene:
    def __init__(self, markers=False, obstacles=False):
        self.model = model_for_scene(markers, obstacles)
        self.data = mujoco.MjData(self.model)
        self.robot = self.model.body("guibu").mocapid[0]
        self.actors = [self.model.body(name).mocapid[0] for name in NAMES] if obstacles else []
        self.model.vis.global_.offwidth = WIDTH
        self.model.vis.global_.offheight = HEIGHT
        self.model.vis.quality.shadowsize = 512
        self.renderer = mujoco.Renderer(self.model, height=HEIGHT, width=WIDTH, max_geom=1200)
        self.terrain = Terrain()
        self.camera = mujoco.MjvCamera()
        mujoco.mjv_defaultCamera(self.camera)
        self.route = np.empty((0, 3))
        self.follow = True
        self.set_view(True)

    def set_view(self, follow):
        self.follow = follow
        self.camera.azimuth = 135. if follow else 105.
        self.camera.elevation = -27. if follow else -68.
        self.camera.distance = 2.9 if follow else 24.5

    def set_pose(self, pose):
        p, q = pose.pose.position, pose.pose.orientation
        self.data.mocap_pos[self.robot] = (p.x, p.y, p.z)
        self.data.mocap_quat[self.robot] = (q.w, q.x, q.y, q.z)
        mujoco.mj_forward(self.model, self.data)

    def set_actors(self, msg):
        for mocap, pose in zip(self.actors, msg.poses):
            p, q = pose.position, pose.orientation
            self.data.mocap_pos[mocap] = (p.x, p.y, p.z)
            self.data.mocap_quat[mocap] = (q.w, q.x, q.y, q.z)

    def set_route(self, msg):
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if len(points) > 200:
            indices = np.linspace(0, len(points)-1, 200, dtype=int)
            points = [points[i] for i in indices]
        self.route = np.array([[x, y, self.terrain.ground((x, y))[0]+.085] for x, y in points])

    @staticmethod
    def link(scene, a, b, color, radius):
        if scene.ngeom >= scene.maxgeom or np.linalg.norm(b-a) < 1e-5:
            return
        g = scene.geoms[scene.ngeom]
        typ = mujoco.mjtGeom.mjGEOM_CAPSULE
        mujoco.mjv_initGeom(g, typ, np.zeros(3), np.zeros(3), np.eye(3).ravel(), color)
        mujoco.mjv_connector(g, typ, radius, a, b)
        scene.ngeom += 1

    def render(self):
        mujoco.mj_forward(self.model, self.data)
        self.camera.lookat[:] = (self.data.mocap_pos[self.robot] + [0., 0., .03]
                                 if self.follow else [0., 0., .25])
        self.renderer.update_scene(self.data, camera=self.camera)
        scene = self.renderer.scene
        scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
        for a, b in zip(self.route[:-1], self.route[1:]):
            self.link(scene, a, b, [.10, .82, .93, 1.], .024)
        if len(self.route):
            at = self.route[-1]
            self.link(scene, at, at+[0., 0., .34], [1., .53, .2, 1.], .045)
        rgb = self.renderer.render()
        return QImage(rgb.data, WIDTH, HEIGHT, rgb.strides[0], QImage.Format_RGB888).copy()


class Window(QWidget):
    def __init__(self, capture, paired, capture_state, markers=False, stacked=False, obstacles=False):
        super().__init__()
        self.setWindowTitle("RM27 MuJoCo · 3D")
        self.resize(930, 655)
        if paired or stacked:
            place_paired(self, right=True, stacked=stacked)
        self.setStyleSheet("QWidget {background:#172332;color:#edf4fa;font-size:14px;}"
                           "QPushButton {background:#27445a;border:1px solid #476781;"
                           "border-radius:4px;padding:5px 12px;}"
                           "QPushButton:checked {background:#2d666f;border-color:#77afae;}")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 12, 16, 12)
        layout.setSpacing(8)
        bar = QHBoxLayout()
        title = QLabel("RM27  /  MuJoCo")
        title.setStyleSheet("font-size:22px;font-weight:650")
        bar.addWidget(title)
        bar.addStretch()
        self.follow_btn = QPushButton("Follow")
        self.overview_btn = QPushButton("Arena")
        for btn, follow in ((self.follow_btn, True), (self.overview_btn, False)):
            btn.setCheckable(True)
            btn.clicked.connect(lambda _, follow=follow: self.choose_view(follow))
            bar.addWidget(btn)
        self.follow_btn.setChecked(True)
        layout.addLayout(bar)
        self.view = Viewport(self.change_camera)
        layout.addWidget(self.view, 1)
        foot = QHBoxLayout()
        self.telemetry = QLabel("SIM POSE  —")
        self.telemetry.setWordWrap(True)
        foot.addWidget(self.telemetry)
        foot.addStretch()
        self.status = QLabel("STARTING")
        self.status.setStyleSheet("color:#a5e4ea")
        foot.addWidget(self.status)
        layout.addLayout(foot)
        hint = QLabel("Drag to orbit   ·   Scroll to zoom   ·   Cyan: planned route")
        hint.setStyleSheet("color:#a4b9cd")
        layout.addWidget(hint)

        self.scene = Scene(markers, obstacles)
        self.node = Node("rm27_mujoco_viewer")
        self.node.create_subscription(PoseStamped, "/sim/ground_truth", self.on_pose, 3)
        if obstacles:
            self.node.create_subscription(PoseArray, "/sim/obstacle_robots", self.on_actors, LATCH)
        self.node.create_subscription(PathMsg, "/global_path", self.on_route, LATCH)
        self.node.create_subscription(JointState, "/joint_states", self.on_joints, 3)
        self.node.create_subscription(String, "/navigation_status", self.on_status, LATCH)
        self.capture = capture
        self.capture_state = capture_state
        self.joint_stamp = None
        self.spin_sample = None
        self.spin_rates = None
        self.tracking_from = None
        self.last_pose = None
        self.joints = {}
        self.pose = None
        self.dirty = True
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_frame)
        self.timer.start(55)

    def choose_view(self, follow):
        self.follow_btn.setChecked(follow)
        self.overview_btn.setChecked(not follow)
        self.scene.set_view(follow)
        self.dirty = True

    def change_camera(self, azimuth, elevation, zoom):
        cam = self.scene.camera
        cam.azimuth = (cam.azimuth+azimuth) % 360.
        cam.elevation = np.clip(cam.elevation+elevation, -88., -5.)
        cam.distance = np.clip(cam.distance*zoom, 1.4, 46.)
        self.dirty = True

    def on_route(self, msg):
        self.scene.set_route(msg)
        self.dirty = True

    def on_status(self, msg):
        self.status.setText(msg.data.replace("_", " "))
        if msg.data == self.capture_state:
            if self.tracking_from is None:
                self.tracking_from = self.scene.data.time
        else:
            self.tracking_from = None

    def on_pose(self, msg):
        self.pose = msg

    def on_actors(self, msg):
        self.scene.set_actors(msg)
        self.dirty = True

    def on_joints(self, msg):
        self.joints = dict(zip(msg.name, msg.position))
        self.joint_stamp = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec

    def update_frame(self):
        try:
            if not rclpy.ok():
                QApplication.quit()
                return
            for _ in range(7):
                rclpy.spin_once(self.node, timeout_sec=0.)
        except (ExternalShutdownException, KeyboardInterrupt):
            QApplication.quit()
            return
        if self.pose is None:
            return
        pose = self.pose
        stamp = pose.header.stamp
        self.scene.data.time = stamp.sec + 1.e-9*stamp.nanosec
        p, q = pose.pose.position, pose.pose.orientation
        xyz_q = (p.x, p.y, p.z, q.w, q.x, q.y, q.z, *self.joints.values())
        if xyz_q != self.last_pose:
            self.last_pose = xyz_q
            for name, value in self.joints.items():
                self.scene.data.joint(name).qpos[0] = value
            self.scene.set_pose(pose)
            pitch = math.degrees(math.asin(np.clip(2.*(q.w*q.y-q.z*q.x), -1., 1.)))
            gimbal = math.degrees(self.joints.get("large_yaw", 0))%360
            roll = math.degrees(self.joints.get("fold_roll", 0))
            sample_time = stamp.sec*1_000_000_000 + stamp.nanosec
            if sample_time == self.joint_stamp and "large_yaw" in self.joints:
                rot = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
                base = ground_heading(rot)
                gun = ground_heading(rot, self.joints["large_yaw"])
                if self.spin_sample is not None:
                    t, previous_base, previous_gun = self.spin_sample
                    dt = (sample_time-t)*1e-9
                    if 0. < dt < .25:
                        self.spin_rates = (wrap(base-previous_base)/dt, wrap(gun-previous_gun)/dt)
                self.spin_sample = (sample_time, base, gun)
            spin = (" " if self.spin_rates is None else
                    f"   ·   Ground spin  base {self.spin_rates[0]:+.2f}  gimbal {self.spin_rates[1]:+.2f} rad/s")
            self.telemetry.setText(f"z {p.z:.2f} m   pitch {pitch:+.0f}°   ·   "
                                   f"yaw {round(gimbal)%360}°   roll {roll:.0f}°{spin}")
            self.dirty = True
        if self.dirty and not self.isMinimized():
            self.view.image = self.scene.render()
            self.view.update()
            self.dirty = False
        if self.capture and self.tracking_from is not None and self.scene.data.time-self.tracking_from > (2.7 if self.capture_state == "TRACKING_MPC" else .35):
            target, self.capture = self.capture, None
            target.parent.mkdir(parents=True, exist_ok=True)
            self.grab().save(str(target))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--capture", type=Path)
    parser.add_argument("--capture-state", default="TRACKING_MPC")
    parser.add_argument("--recovery-markers", action="store_true")
    parser.add_argument("--obstacle-robots", action="store_true")
    parser.add_argument("--paired", action="store_true")
    parser.add_argument("--stacked", action="store_true")
    a, args = parser.parse_known_args()
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    app = QApplication([])
    for operation in (signal.SIGINT, signal.SIGTERM):
        signal.signal(operation, lambda *_: app.quit())
    window = Window(a.capture, a.paired, a.capture_state, a.recovery_markers, a.stacked, a.obstacle_robots)
    window.show()
    try:
        app.exec_()
    except KeyboardInterrupt:
        pass
    finally:
        window.timer.stop()
        window.node.destroy_node()
        window.scene.renderer.close()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
