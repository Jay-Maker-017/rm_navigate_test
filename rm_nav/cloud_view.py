"""Interactive WSLg view of optical obstruction and scan-to-prior alignment."""
import argparse
import math
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from PyQt5.QtCore import QPointF, Qt, QTimer
from PyQt5.QtGui import QColor, QImage, QPainter
from PyQt5.QtWidgets import (QApplication, QCheckBox, QHBoxLayout, QLabel, QPushButton,
                             QVBoxLayout, QWidget)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from .bridge import STATIC, ns_of, read_cloud_xyz, rotation
from .common import ASSETS, ROBOT
from .recovery import voxel_sample
from .window_layout import place_paired

WAITING_FOR_POSE = {"LOCALIZING", "LOCALIZATION_LOST", "RELOCALIZING", "RELOCALIZING_GLOBAL"}


class CloudCanvas(QWidget):
    def __init__(self, prior):
        super().__init__()
        self.prior = prior
        self.view = "field"
        self.yaw, self.pitch, self.zoom = -.35, .90, 1.
        self.drag = None
        self.truth = None
        self.chassis_rotation = None
        self.pose = None
        self.returns = np.empty((0, 4))
        self.stamp_floor = 0
        self.registered = np.empty((0, 3))
        self.visible = dict.fromkeys(("prior", "left", "right", "blocked", "aligned"), True)
        self.setMinimumSize(460, 290)

    def set_view(self, view):
        self.view = view
        self.zoom = 1.
        self.update()

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.drag = event.localPos()

    def mouseMoveEvent(self, event):
        if self.drag is not None:
            diff, self.drag = event.localPos()-self.drag, event.localPos()
            self.yaw -= diff.x()*.008
            self.pitch = float(np.clip(self.pitch+diff.y()*.007, .07, 1.56))
            self.update()

    def mouseReleaseEvent(self, _):
        self.drag = None

    def wheelEvent(self, event):
        self.zoom = float(np.clip(self.zoom*1.16**(event.angleDelta().y()/120.), .25, 4.5))
        self.update()

    def paintEvent(self, _):
        w, h = self.width(), self.height()
        frame = np.empty((h, w, 3), dtype=np.uint8)
        frame[:] = [19, 29, 42]
        local = self.view != "field" and self.truth is not None
        center = self.truth if local else np.array([0., 0., .25])
        span = {"field": (28., 17.), "robot": (7., 4.25), "body": (1.25, .90)}
        sx, sy = span[self.view]
        scale = min(w/sx, h/sy)*.92*self.zoom
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        axes = np.array([[c, -s], [s*sp, c*sp], [0., -cp]])

        def paint(points, color, bold=False):
            if not len(points):
                return
            xy = np.rint((points - center) @ axes * scale + [w/2, h/2]).astype(int)
            x, y = xy.T
            inside = (x > 1) & (x < w-2) & (y > 1) & (y < h-2)
            x, y = x[inside], y[inside]
            frame[y, x] = color
            if bold:
                frame[y+1, x] = frame[y, x+1] = color

        if self.visible["prior"]:
            paint(self.prior, [91, 111, 133])
        for kind, name, color in ((0, "left", [82, 215, 255]), (1, "right", [255, 191, 78]),
                                  (4, "aligned", [145, 247, 155]), (2, "blocked", [252, 113, 153]),
                                  (3, "blocked", [211, 96, 244])):
            if self.visible[name]:
                points = self.registered if kind == 4 else self.returns[self.returns[:, 3] == kind, :3]
                paint(points, color, True)

        p = QPainter(self)
        p.drawImage(0, 0, QImage(frame.data, w, h, frame.strides[0], QImage.Format_RGB888))
        if self.view == "body" and self.chassis_rotation is not None:
            hx, hy = np.asarray(ROBOT["footprint"])*.5
            corners = np.array([[hx, -hy, 0.], [hx, hy, 0.], [-hx, hy, 0.],
                                [-hx, -hy, 0.], [hx, -hy, 0.]])
            outline = corners @ self.chassis_rotation.T @ axes*scale + [w/2, h/2]
            p.setPen(QColor("#7e99ae"))
            for a, b in zip(outline, outline[1:]):
                p.drawLine(QPointF(*a), QPointF(*b))
        for point, brush in ((self.truth, "#f1d4e3"), (self.pose, "#91f79b")):
            if point is not None:
                at = (point-center) @ axes*scale + [w/2, h/2]
                p.setPen(QColor(brush))
                p.drawEllipse(QPointF(*at), 4., 4.)


class CloudWindow(QWidget):
    def __init__(self, prior_file, stacked=False):
        super().__init__()
        self.setWindowTitle("RM27 LiDAR · 3D clouds")
        self.resize(900, 600)
        if stacked:
            place_paired(self, right=True, stacked=True, lower=True)
        self.setStyleSheet("QWidget {background:#172332;color:#edf4fa;font-size:14px;} "
                           "QPushButton {background:#285372;padding:5px 14px;}")
        layout = QVBoxLayout(self)
        toolbar = QHBoxLayout()
        header = QLabel("LiDAR  /  Prior map")
        header.setStyleSheet("font-size:20px;font-weight:650")
        toolbar.addWidget(header)
        toolbar.addStretch()
        for label, view in (("Field", "field"), ("Follow robot", "robot"), ("Body detail", "body")):
            button = QPushButton(label)
            button.clicked.connect(lambda _, mode=view: self.canvas.set_view(mode))
            toolbar.addWidget(button)
        layout.addLayout(toolbar)
        prior = prior_file.read_bytes().split(b"DATA binary\n", 1)[1]
        self.canvas = CloudCanvas(voxel_sample(np.frombuffer(prior, dtype="<f4").reshape(-1, 3), .10, 57000))
        layout.addWidget(self.canvas, 1)
        toggles = QHBoxLayout()
        for name, label, color in (("prior", "CAD prior", "#a5bbd1"), ("left", "Left LiDAR", "#52d7ff"),
                                   ("right", "Right LiDAR", "#ffbf4e"), ("blocked", "Body hits", "#fc71b1"),
                                   ("aligned", "Estimated overlay", "#91f79b")):
            box = QCheckBox(label)
            box.setStyleSheet(f"color:{color}")
            box.setChecked(True)
            box.toggled.connect(lambda on, key=name: self.toggle(key, on))
            toggles.addWidget(box)
        layout.addLayout(toggles)
        self.summary = QLabel("Waiting for LiDAR …")
        layout.addWidget(self.summary)
        layout.addWidget(QLabel("Drag to orbit   •   Wheel to zoom   •   Pink: left blocked   •   Violet: right blocked"))
        self.status = "STARTING"
        self.node = Node("rm27_cloud_window")
        self.node.create_subscription(PointCloud2, "/sim/lidar_visibility", self.on_returns, 2)
        self.node.create_subscription(PointCloud2, "/localized_scan", self.on_aligned, 2)
        self.node.create_subscription(PoseStamped, "/sim/ground_truth", self.on_truth, 2)
        self.node.create_subscription(PoseStamped, "/base_pose", self.on_pose, 2)
        self.node.create_subscription(PoseStamped, "/sim/last_teleport", self.on_jump, STATIC)
        self.node.create_subscription(String, "/navigation_status", self.on_status, STATIC)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_frame)
        self.timer.start(90)

    def toggle(self, key, on):
        self.canvas.visible[key] = on
        self.canvas.update()

    @staticmethod
    def position(msg):
        p = msg.pose.position
        return np.array([p.x, p.y, p.z])

    def on_returns(self, msg):
        if ns_of(msg.header.stamp) < self.canvas.stamp_floor:
            return
        self.canvas.returns = np.frombuffer(msg.data, dtype="<f4").reshape(-1, 4)

    def on_aligned(self, msg):
        if self.status not in WAITING_FOR_POSE and ns_of(msg.header.stamp) >= self.canvas.stamp_floor:
            self.canvas.registered = read_cloud_xyz(msg) if msg.width else np.empty((0, 3))

    def on_pose(self, msg):
        if self.status not in WAITING_FOR_POSE and ns_of(msg.header.stamp) >= self.canvas.stamp_floor:
            self.canvas.pose = self.position(msg)

    def on_truth(self, msg):
        self.canvas.truth = self.position(msg)
        self.canvas.chassis_rotation = rotation(msg.pose.orientation)

    def on_jump(self, msg):
        if msg.pose.orientation.w or msg.pose.orientation.x or msg.pose.orientation.y or msg.pose.orientation.z:
            self.canvas.stamp_floor = ns_of(msg.header.stamp)
            self.canvas.returns = np.empty((0, 4))
            self.canvas.registered = np.empty((0, 3))
            self.canvas.pose = None

    def on_status(self, msg):
        self.status = msg.data
        if self.status in WAITING_FOR_POSE:
            self.canvas.registered = np.empty((0, 3))
            self.canvas.pose = None

    def update_frame(self):
        try:
            if not rclpy.ok():
                self.timer.stop()
                QApplication.quit()
                return
            for _ in range(14):
                rclpy.spin_once(self.node, timeout_sec=0.)
        except (ExternalShutdownException, KeyboardInterrupt):
            self.timer.stop()
            QApplication.quit()
        counts = np.bincount(self.canvas.returns[:, 3].astype(int), minlength=4)
        self.summary.setText(f"{self.status.replace('_', ' ')}    |    "
                             f"Left: {counts[0]} returns / {counts[2]} blocked    "
                             f"Right: {counts[1]} returns / {counts[3]} blocked    "
                             f"Aligned: {len(self.canvas.registered)}")
        self.canvas.update()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--prior", type=Path, default=ASSETS / "prior.pcd")
    parser.add_argument("--stacked", action="store_true")
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    app = QApplication([])
    window = CloudWindow(args.prior, args.stacked)
    window.show()
    try:
        app.exec_()
    finally:
        window.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
