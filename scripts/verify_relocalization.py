#!/usr/bin/env python3
"""Exercise fresh-scan relocalization and both simulated LiDAR streams over ROS."""
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2

from verify import ROOT, RUNS
sys.path.insert(0, str(ROOT))
from rm_nav.gimbal import GROUND_SPIN_RATE

JUMPS = ((8., 2., 1.3), (4.85, 6.42, -2.4), (-9.5, -6.5, 2.2))


def verify(node):
    RUNS.mkdir(parents=True, exist_ok=True)
    trace = RUNS / "relocalization.csv"
    trace.unlink(missing_ok=True)
    log_path = RUNS / "relocalization.log"
    jump = node.create_publisher(PoseStamped, "/sim/teleport", 5)
    maxima = np.zeros(4, dtype=int)
    aligned = []

    def visible(msg):
        kinds = np.frombuffer(msg.data, dtype="<f4").reshape(-1, 4)[:, 3].astype(int)
        np.maximum(maxima, np.bincount(kinds, minlength=4), out=maxima)

    node.create_subscription(PointCloud2, "/sim/lidar_visibility", visible, 2)
    node.create_subscription(PointCloud2, "/localized_scan", lambda m: aligned.append(m.width), 2)

    def wait(pred, seconds=40):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline and proc.poll() is None:
            rclpy.spin_once(node, timeout_sec=.15)
            if trace.exists():
                with trace.open() as f:
                    rows = [row for row in csv.DictReader(f) if row.get("teleport_epoch")]
                value = pred(rows)
                if value is not None:
                    return value
        raise AssertionError(f"Recovery timed out or exited; see {log_path}")

    with log_path.open("w") as log:
        proc = subprocess.Popen(["./scripts/run.sh", "gui:=false", "relocalize_demo:=true",
                                 f"csv:={trace}"], cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        try:
            wait(lambda rows: True if rows and rows[-1]["status"] == "LOCALIZED"
                 and jump.get_subscription_count() else None)
            results = []
            for epoch, (x, y, yaw) in enumerate(JUMPS, 1):
                msg = PoseStamped()
                msg.header.frame_id = "map"
                msg.pose.position.x, msg.pose.position.y = x, y
                msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
                jump.publish(msg)

                def settled(rows):
                    run = [r for r in rows if int(r["teleport_epoch"]) == epoch]
                    for i in range(len(run)-6):
                        window = run[i:i+7]
                        if all(r["status"] == "LOCALIZED" for r in window):
                            return run[:i], window
                    return None

                cold, warm = wait(settled)
                assert cold and all(r["status"] == "RELOCALIZING_GLOBAL" for r in cold), log_path
                assert all(math.isnan(float(r["est_x"])) for r in cold), log_path
                assert all(math.hypot(float(r["truth_x"])-x, float(r["truth_y"])-y) < .005
                           for r in cold + warm), log_path
                error = max(float(r["error_xy"]) for r in warm)
                angle = max(abs(math.remainder(float(r["est_yaw"])-float(r["chassis_yaw"]), math.tau))
                            for r in warm)
                spin = float(np.median([float(r["gimbal_ground_rate"]) for r in cold]))
                assert all(abs(float(r["chassis_rate"])-4.) < .05 for r in cold), log_path
                assert abs(spin-GROUND_SPIN_RATE) < .13 and error < .16 and angle < .11, (log_path, error, angle, spin)
                row = dict(jump=[x, y, yaw], sim_seconds=float(warm[0]["time"])-float(cold[0]["time"]),
                           max_xy_error_m=error, max_heading_error_deg=math.degrees(angle), gimbal_rad_s=spin)
                results.append(row)
                print(row, flush=True)
            assert np.min(maxima) > 0 and max(aligned, default=0) > 0, (log_path, maxima)
            report = dict(jumps=results, max_visible_points=dict(zip(
                ("left_returns", "right_returns", "left_blocked", "right_blocked"), map(int, maxima))),
                max_aligned_points=max(aligned))
            (RUNS / "relocalization_report.json").write_text(json.dumps(report, indent=2)+"\n")
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(8)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()


if __name__ == "__main__":
    os.environ["ROS_DOMAIN_ID"] = os.environ.get("RM_NAV_VERIFY_DOMAIN", "207")
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    rclpy.init()
    node = rclpy.create_node("verify_relocalization")
    try:
        verify(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
