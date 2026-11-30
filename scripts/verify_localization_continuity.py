#!/usr/bin/env python3
"""Degrade left map returns while feeding the bridge live Point-LIO odometry."""
import math
import os
import sys
from threading import Thread

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import PointCloud2

from verify import ROOT, drive_case

sys.path.insert(0, str(ROOT))
from rm_nav.gimbal import GROUND_SPIN_RATE


def verify(domain, duration, stop_expected):
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node("occlusion_relay", context=context)
    pub = node.create_publisher(PointCloud2, "/verify/registered_scan", 10)
    start = math.inf
    degraded = []

    def relay(msg):
        stamp = msg.header.stamp.sec + 1e-9*msg.header.stamp.nanosec
        if start <= stamp < start+duration and msg.width > 0:
            # A dense clump without the map features needed for an alignment.
            msg.height, msg.width = 1, 128
            msg.row_step = msg.width*msg.point_step
            msg.data = msg.data[:msg.point_step]*msg.width
            degraded.append(stamp)
        pub.publish(msg)

    def sample(row):
        nonlocal start
        if (not math.isfinite(start) and row["status"] == "TRACKING_MPC"
                and float(row["actual_speed"]) > .60):
            start = float(row["time"])+.10

    node.create_subscription(PointCloud2, "/cloud_registered", relay, 10)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    worker = Thread(target=executor.spin)
    worker.start()
    try:
        rows, arrived, log = drive_case("occlusion_long" if stop_expected else "occlusion_short",
                                       [-8., 4.7], domain=domain, on_sample=sample,
                                       extra_args=("registered_cloud_input:=/verify/registered_scan",))
        assert len(degraded) >= duration*7, log
        coasting = [r for r in rows if start+.10 <= float(r["time"]) <= start+duration
                    and r["localization_mode"] == "ODOM_ONLY"]
        assert len(coasting) >= min(duration, 1.4)*6, log
        error = max(float(r["error_xy"]) for r in coasting)
        assert error < .15, (log, error)
        lost = [r for r in rows if float(r["time"]) > start and r["status"] == "LOCALIZATION_LOST"]
        if stop_expected:
            assert lost and all(float(r["command_speed"]) == 0. for r in lost), log
            assert min(float(r["actual_speed"]) for r in lost) < .06, log
        else:
            assert not lost, log
            window = [r for r in rows if start <= float(r["time"]) <= start+duration+.20]
            assert all(r["status"] == "TRACKING_MPC" and math.isfinite(float(r["est_x"])) for r in window), log
            assert min(float(r["actual_speed"]) for r in window) > .42, log
        assert max(float(r["actual_speed"]) for r in rows) > .80, log
        assert int(arrived[0]["guard_stops"]) == int(arrived[0]["actor_guard_stops"]) == 0, log
        gimbal = float(np.median([float(r["gimbal_ground_rate"]) for r in coasting]))
        assert abs(gimbal-GROUND_SPIN_RATE) < .13, (log, gimbal)
        return dict(degraded_scans=len(degraded), coasting_samples=len(coasting),
                    minimum_coasting_speed_m_s=round(min(float(r["actual_speed"]) for r in coasting), 3),
                    max_coasting_error_m=round(error, 3), peak_speed_m_s=round(max(
                        float(r["actual_speed"]) for r in rows), 3), safety_stop=bool(lost),
                    gimbal_rad_s=round(gimbal, 3))
    finally:
        executor.shutdown()
        worker.join()
        node.destroy_node()
        rclpy.try_shutdown(context=context)


if __name__ == "__main__":
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    domain = int(os.environ.get("RM_NAV_VERIFY_DOMAIN", "193"))
    for i, (duration, stop) in enumerate(((.8, False), (2.2, True))):
        print(verify(domain+i, duration, stop), flush=True)
