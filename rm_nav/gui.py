"""Native WSLg raster map; shows ROS outputs and publishes map-frame clicks."""
import argparse
import math
from pathlib import Path
import signal

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseArray, PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path as PathMsg
from PyQt5.QtCore import QEvent, QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QApplication, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from sensor_msgs.msg import PointCloud2

from .obstacle_robots import NAMES, SPECS
from .passages import PASSAGES
from .window_layout import place_paired

LATCH = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
ACTOR_KEYS = ((Qt.Key_W, Qt.Key_S, Qt.Key_A, Qt.Key_D, Qt.Key_Q, Qt.Key_E),
              (Qt.Key_Up, Qt.Key_Down, Qt.Key_Left, Qt.Key_Right, Qt.Key_U, Qt.Key_O))
DRIVE_KEYS = {key for group in ACTOR_KEYS for key in group}


class MapView(QWidget):
    def __init__(self, send_xy, send_jump):
        super().__init__()
        self.send_xy = send_xy
        self.send_jump = send_jump
        self.teleport_mode = False
        self.drag = None
        self.jump = None
        self.image = None
        self.grid = None
        self.chart = QRectF()
        self.scale = 1.
        self.goal = None
        self.robot = None
        self.actors, self.tracks = [], []
        self.plan, self.prediction = [], []
        self.setMinimumHeight(380)
        self.setCursor(Qt.CrossCursor)

    def receive_map(self, msg):
        self.grid = msg.info
        cells = np.asarray(msg.data, dtype=np.int16).reshape(self.grid.height, self.grid.width)
        t = np.clip(cells, 0, 90) / 90.
        low = np.array([31, 76, 90])
        high = np.array([82, 135, 133])
        rgb = (low + t[..., None]*(high-low)).astype(np.uint8)
        rgb[cells >= 100] = [49, 52, 64]
        rgb[cells < 0] = [21, 29, 40]
        rgb = np.ascontiguousarray(rgb[::-1])
        self.image = QImage(rgb.data, self.grid.width, self.grid.height,
                            rgb.strides[0], QImage.Format_RGB888).copy()
        self.update()

    def to_canvas(self, x, y):
        origin = self.grid.origin.position
        return QPointF(self.chart.left() + (x-origin.x)*self.scale,
                       self.chart.bottom() - (y-origin.y)*self.scale)

    def from_canvas(self, point):
        origin = self.grid.origin.position
        return (origin.x + (point.x()-self.chart.left())/self.scale,
                origin.y + (self.chart.bottom()-point.y())/self.scale)

    def mousePressEvent(self, event):
        if self.grid is None or not self.chart.contains(QPointF(event.pos())):
            return
        if event.button() == Qt.LeftButton:
            if self.teleport_mode:
                self.drag = (event.localPos(), event.localPos())
                self.update()
                return
            x, y = self.from_canvas(event.localPos())
            self.goal = (x, y)
            self.send_xy(x, y, bool(event.modifiers() & Qt.ShiftModifier))
            self.update()

    def mouseMoveEvent(self, event):
        if self.drag is not None:
            self.drag = (self.drag[0], event.localPos())
            self.update()

    def mouseReleaseEvent(self, event):
        if self.drag is None or event.button() != Qt.LeftButton:
            return
        start = self.drag[0]
        delta = event.localPos()-start
        self.drag = None
        if math.hypot(delta.x(), delta.y()) >= 6:
            self.send_jump(*self.from_canvas(start), math.atan2(-delta.y(), delta.x()))
        self.update()

    @staticmethod
    def arrow(p, start, end, color):
        ray = end-start
        norm = math.hypot(ray.x(), ray.y())
        if norm < 3.:
            return
        axis = ray/norm
        perp = QPointF(-axis.y(), axis.x())
        p.setPen(QPen(QColor(color), 2.2))
        p.drawLine(start, end)
        p.drawLine(end, end-axis*8+perp*4)
        p.drawLine(end, end-axis*8-perp*4)

    def draw_polyline(self, qp, sequence, color, width):
        if len(sequence) >= 2:
            qp.setPen(QPen(QColor(color), width, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            qp.drawPolyline(QPolygonF([self.to_canvas(x, y) for x, y in sequence]))

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#121c28"))
        if self.grid is None:
            p.setPen(QColor("#8ba6bd"))
            p.drawText(self.rect(), Qt.AlignCenter, "Waiting for the RM27 costmap…")
            return
        g = self.grid
        width, height = g.width*g.resolution, g.height*g.resolution
        self.scale = min((self.width()-72)/width, (self.height()-54)/height)
        w, h = width*self.scale, height*self.scale
        self.chart = QRectF((self.width()-w)*.5, (self.height()-h)*.5, w, h)
        p.drawImage(self.chart, self.image)
        p.setPen(QPen(QColor(222, 235, 243, 37), 1.))
        origin = g.origin.position
        for x in range(math.ceil(origin.x/2)*2, math.floor((origin.x+width)/2)*2+1, 2):
            c = self.to_canvas(x, origin.y)
            p.drawLine(QPointF(c.x(), self.chart.top()), c)
        for y in range(math.ceil(origin.y/2)*2, math.floor((origin.y+height)/2)*2+1, 2):
            c = self.to_canvas(origin.x, y)
            p.drawLine(c, QPointF(self.chart.right(), c.y()))
        p.setPen(QPen(QColor("#60798e"), 1))
        p.drawRect(self.chart)
        for gate in PASSAGES:
            self.draw_polyline(p, gate.point([-gate.roof_half_depth, gate.roof_half_depth]), "#d4a9ff", 4.)
        self.draw_polyline(p, self.plan, "#59defb", 3.0)
        self.draw_polyline(p, self.prediction, "#9aff8f", 4.0)
        for x, y, _, radius, vx, vy in self.tracks:
            p.setPen(QPen(QColor("#ff786f"), 1.5, Qt.DotLine))
            p.setBrush(QColor(255, 111, 100, 48))
            p.drawEllipse(self.to_canvas(x, y), radius*self.scale, radius*self.scale)
            if math.hypot(vx, vy) > .13:
                self.arrow(p, self.to_canvas(x, y), self.to_canvas(x+.7*vx, y+.7*vy), "#ff786f")
        for cfg, pose in zip(SPECS, self.actors):
            x, y, z = pose.position.x, pose.position.y, pose.position.z
            if z < -5.:
                continue
            q = pose.orientation
            yaw = math.atan2(2.*(q.w*q.z+q.x*q.y), 1.-2.*(q.y*q.y+q.z*q.z))
            center = self.to_canvas(x, y)
            p.setPen(QPen(QColor("#192734"), 1.5))
            color = QColor("#ff9a62" if cfg["name"] == "hero1" else "#73c6ff")
            p.setBrush(color)
            size = max(7., cfg["radius"]*self.scale)
            p.drawEllipse(center, size, size)
            self.arrow(p, center, self.to_canvas(x+.58*math.cos(yaw), y+.58*math.sin(yaw)), color)
            p.setPen(color)
            p.drawText(center+QPointF(size+4, 5), "1 Hero" if cfg["name"] == "hero1" else "3 Infantry")
        if self.drag is not None:
            self.arrow(p, *self.drag, "#ff90b0")
        if self.jump is not None:
            x, y, yaw = self.jump
            self.arrow(p, self.to_canvas(x, y), self.to_canvas(x+.6*math.cos(yaw), y+.6*math.sin(yaw)), "#ff90b0")
        if self.goal is not None:
            c = self.to_canvas(*self.goal)
            p.setPen(QPen(QColor("#ffb984"), 2.2))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(c, 8., 8.)
            p.drawEllipse(c, 2., 2.)
        if self.robot is not None:
            x, y, yaw = self.robot
            c = self.to_canvas(x, y)
            p.setPen(QPen(QColor("#1b2431"), 1.6))
            p.setBrush(QColor("#ffe079"))
            base = max(9., self.scale*.34)
            p.drawPolygon(QPolygonF([
                QPointF(c.x()+base*math.cos(yaw+a), c.y()-base*math.sin(yaw+a))
                for a in (0., 2.45, -2.45)]))


class MapNode(Node):
    def __init__(self, window):
        super().__init__("rm27_map_window")
        self.window = window
        self.jump_ns = 0
        self.create_subscription(OccupancyGrid, "/map", window.map.receive_map, LATCH)
        self.create_subscription(PathMsg, "/global_path", lambda m: self.path(m, False), LATCH)
        self.create_subscription(PathMsg, "/mpc_prediction", lambda m: self.path(m, True), 5)
        self.create_subscription(PoseStamped, "/base_pose", self.pose, 5)
        self.create_subscription(String, "/navigation_status", window.status, LATCH)
        self.create_subscription(PointCloud2, "/obstacles/tracks", self.tracks, 2)
        self.actor_commands = []
        if window.obstacle_robots:
            self.create_subscription(PoseArray, "/sim/obstacle_robots", self.actors, LATCH)
            self.actor_commands = [self.create_publisher(Twist, f"/sim/{name}/cmd_vel", 2) for name in NAMES]
        self.goals = self.create_publisher(PointStamped, "/clicked_point", 5)
        self.seeds = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 5)
        self.last_pose = None
        if window.demo:
            self.jump = self.create_publisher(PoseStamped, "/sim/teleport", 5)
            self.create_subscription(PoseStamped, "/sim/last_teleport", self.on_jump, LATCH)

    def tracks(self, msg):
        self.window.map.tracks = np.frombuffer(msg.data, dtype="<f4").reshape(-1, 6)
        self.window.map.update()

    def actors(self, msg):
        self.window.map.actors = msg.poses
        self.window.map.update()

    def path(self, msg, local):
        xy = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if local:
            self.window.map.prediction = xy
        else:
            self.window.map.plan = xy
        self.window.map.update()

    def pose(self, msg):
        if msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec < self.jump_ns:
            return
        self.last_pose = msg
        t, q = msg.pose.position, msg.pose.orientation
        angle = math.atan2(2.*(q.w*q.z+q.x*q.y), 1.-2.*(q.y*q.y+q.z*q.z))
        self.window.map.robot = (t.x, t.y, angle)
        self.window.pose_label.setText(f"MAP POSE  {t.x:+.2f} m, {t.y:+.2f} m   {math.degrees(angle):+.0f}°")
        self.window.map.update()

    def teleport(self, x, y, yaw):
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw/2.), math.cos(yaw/2.)
        self.jump.publish(msg)

    def on_jump(self, msg):
        t, q = msg.pose.position, msg.pose.orientation
        if q.x == q.y == q.z == q.w == 0.:
            self.window.hint.setText("Choose a blue cell outside the low passages, then drag an arrow")
            return
        angle = math.atan2(2.*(q.w*q.z+q.x*q.y), 1.-2.*(q.y*q.y+q.z*q.z))
        self.jump_ns = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        self.window.map.jump = t.x, t.y, angle
        self.window.map.goal = None
        self.window.map.robot = None
        self.window.pose_label.setText("MAP POSE  —")
        self.window.map.update()

    def click(self, x, y, seed):
        if seed:
            msg = PoseWithCovarianceStamped()
            msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
            angle = self.window.map.robot[2] if self.window.map.robot else 0.
            msg.pose.pose.orientation.z = math.sin(angle/2.)
            msg.pose.pose.orientation.w = math.cos(angle/2.)
            pub = self.seeds
        else:
            msg = PointStamped()
            msg.point.x, msg.point.y = x, y
            pub = self.goals
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        pub.publish(msg)


class Window(QWidget):
    def __init__(self, capture=None, paired=False, demo=False, stacked=False, obstacle_robots=False):
        super().__init__()
        self.capture = capture
        self.demo = demo
        self.obstacle_robots = obstacle_robots
        self.pressed = set()
        self.last_drive = [(0., 0., 0.) for _ in NAMES]
        self.setWindowTitle("RM27 Navigation")
        self.resize(1200, 770)
        if paired or stacked:
            place_paired(self, stacked=stacked)
        self.setStyleSheet("QWidget {background:#172332;color:#edf4fa;font-size:14px;} ")
        root = QVBoxLayout(self)
        root.setContentsMargins(19, 15, 19, 14)
        root.setSpacing(10)
        top = QHBoxLayout()
        title = QLabel("RM27  /  Navigation")
        title.setStyleSheet("font-size:23px;font-weight:650")
        top.addWidget(title)
        top.addStretch()
        self.pose_label = QLabel("MAP POSE  —")
        top.addWidget(self.pose_label)
        root.addLayout(top)
        self.map = MapView(self.click, self.teleport)
        if demo:
            button = QPushButton("Teleport test")
            button.setCheckable(True)
            top.addWidget(button)
            button.toggled.connect(self.toggle_teleport)
        root.addWidget(self.map, 1)
        middle = QHBoxLayout()
        legend = QLabel('<span style="color:#ffe079">▲ Estimate</span> &nbsp; '
                        '<span style="color:#59defb">● Nav2 route</span> &nbsp; '
                        '<span style="color:#9aff8f">● MPC horizon</span> &nbsp; '
                        '<span style="color:#ffb984">◎ Goal</span> &nbsp; '
                        '<span style="color:#96a9bd">■ Gray: blocked</span>')
        middle.addWidget(legend)
        middle.addStretch()
        self.state = QLabel("STARTING")
        middle.addWidget(self.state)
        root.addLayout(middle)
        self.hint = QLabel()
        self.hint.setStyleSheet("color:#a4b9cd")
        root.addWidget(self.hint)
        if obstacle_robots:
            keys = QLabel("1 Hero: WASD + Q/E   ·   3 Infantry: arrows + U/O   ·   Dotted red: LiDAR tracks")
            keys.setStyleSheet("color:#a4b9cd")
            root.addWidget(keys)
        self.toggle_teleport(demo)
        if demo:
            button.setChecked(True)
        self.node = MapNode(self)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.spin_ros)
        self.timer.start(16)
        if obstacle_robots:
            self.drive_timer = QTimer(self)
            self.drive_timer.timeout.connect(self.drive_actors)
            self.drive_timer.start(60)
            QApplication.instance().installEventFilter(self)

    def eventFilter(self, watched, event):
        if event.type() == QEvent.WindowDeactivate and watched is self:
            self.pressed.clear()
            self.drive_actors()
        if (event.type() in (QEvent.KeyPress, QEvent.KeyRelease)
                and self.isActiveWindow() and event.key() in DRIVE_KEYS):
            if not event.isAutoRepeat():
                if event.type() == QEvent.KeyPress:
                    self.pressed.add(event.key())
                else:
                    self.pressed.discard(event.key())
                self.drive_actors()
            return True
        return super().eventFilter(watched, event)

    def drive_actors(self):
        if not rclpy.ok():
            return
        down = self.pressed.__contains__
        for i, (up, back, left, right, ccw, cw) in enumerate(ACTOR_KEYS):
            cmd = (1.*(down(right)-down(left)), 1.*(down(up)-down(back)), 1.65*(down(ccw)-down(cw)))
            if any(cmd) or any(self.last_drive[i]):
                msg = Twist()
                msg.linear.x, msg.linear.y, msg.angular.z = cmd
                self.node.actor_commands[i].publish(msg)
            self.last_drive[i] = cmd

    def click(self, x, y, seed):
        if seed:
            self.map.goal = None
        self.node.click(x, y, seed)

    def teleport(self, x, y, yaw):
        self.node.teleport(x, y, yaw)

    def toggle_teleport(self, enabled):
        self.map.teleport_mode = enabled
        self.map.drag = None
        self.map.update()
        self.hint.setText("Drag from a blue cell to set simulated pose   •   Pink: last test pose"
                          if enabled else "Click blue to navigate   •   Shift + click to reseed   •   Purple: low passage")

    def spin_ros(self):
        try:
            if rclpy.ok():
                for _ in range(5):
                    rclpy.spin_once(self.node, timeout_sec=0.)
                return
        except (ExternalShutdownException, KeyboardInterrupt):
            pass
        self.timer.stop()
        QApplication.quit()

    def status(self, msg):
        self.state.setText(msg.data.replace("_", " "))
        ok = msg.data in ("LOCALIZED", "TRACKING_MPC", "PASSAGE_APPROACH", "PASSAGE_CROSS",
                          "PASSAGE_DEPART", "ARRIVED")
        self.state.setStyleSheet(f"color:{'#9aff8f' if ok else '#ffb984'};font-weight:650;")
        if msg.data in ("LOCALIZATION_LOST", "RELOCALIZING", "RELOCALIZING_GLOBAL"):
            self.map.robot = None
            self.pose_label.setText("MAP POSE  —")
            self.map.update()
        if msg.data in ("GOAL_BLOCKED", "GOAL_UNREACHABLE", "START_BLOCKED", "NO_PATH",
                        "MPC_NO_SAFE_TRAJECTORY", "DYNAMIC_NO_PATH", "PASSAGE_NO_ROUTE"):
            self.map.goal = None
            self.map.update()
        if self.capture and msg.data == "TRACKING_MPC":
            out, self.capture = self.capture, None
            def save():
                out.parent.mkdir(parents=True, exist_ok=True)
                self.grab().save(str(out))
            QTimer.singleShot(650, save)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--capture", type=Path)
    p.add_argument("--paired", action="store_true")
    p.add_argument("--stacked", action="store_true")
    p.add_argument("--relocalize-demo", action="store_true")
    p.add_argument("--obstacle-robots", action="store_true")
    a, args = p.parse_known_args()
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    app = QApplication([])
    for operation in (signal.SIGINT, signal.SIGTERM):
        signal.signal(operation, lambda *_: app.quit())
    window = Window(a.capture, a.paired, a.relocalize_demo, a.stacked, a.obstacle_robots)
    window.show()
    try:
        app.exec_()
    except KeyboardInterrupt:
        pass
    finally:
        if a.obstacle_robots:
            app.removeEventFilter(window)
        window.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
