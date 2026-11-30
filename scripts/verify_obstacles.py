#!/usr/bin/env python3
"""Exercise the two teleop topics, LiDAR avoidance and a blocked RM27 passage."""
import argparse
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import PointCloud2

from verify import ROOT, drive_case

sys.path.insert(0, str(ROOT))
from rm_nav.obstacle_robots import NAMES
from rm_nav.passages import PASSAGES


class Driver:
    def __init__(self, domain):
        self.context = Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node("obstacle_verification", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.pubs = [self.node.create_publisher(Twist, f"/sim/{name}/cmd_vel", 2) for name in NAMES]
        self.top_speed = 0.
        self.node.create_subscription(PointCloud2, "/obstacles/tracks", self.tracks, 4)

    def tracks(self, msg):
        tracks = np.frombuffer(msg.data, dtype="<f4").reshape(-1, 6)
        self.top_speed = max(self.top_speed, np.linalg.norm(tracks[:, -2:], axis=1).max(initial=0.))

    def move(self, actor, x=0., y=0.):
        for _ in range(4):
            self.executor.spin_once(timeout_sec=0.)
        msg = Twist()
        msg.linear.x, msg.linear.y = x, y
        self.pubs[actor].publish(msg)

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


def summary(rows, arrived, target):
    last = arrived[0]
    err = np.linalg.norm(np.array([float(last[k]) for k in ("truth_x", "truth_y")])-target)
    guards = int(last["actor_guard_stops"])
    assert err < .17, err
    assert guards == 0, guards
    assert max(int(r["obstacle_tracks"]) for r in rows) > 0
    return dict(error_m=round(err, 3), contact_guard_stops=guards)


def parked(domain):
    target = [-8., .3]
    rows, arrived, log = drive_case("obstacle_parked_detour", target, [-8., -2.8], domain=domain,
                                   extra_args=("obstacle_robots:=true", "hero1_spawn:=-8,-1.2",
                                               "infantry3_spawn:=off"))
    mid = [abs(float(r["truth_x"])+8.) for r in rows if abs(float(r["truth_y"])+1.2) < .25]
    assert mid and min(mid) > .52, log
    return summary(rows, arrived, target) | {"minimum_lateral_detour_m": round(min(mid), 3)}


def moving(domain):
    target = [-8., .3]
    driver = Driver(domain)
    moving_actor = False

    def sample(row):
        nonlocal moving_actor
        moving_actor |= row["status"] == "TRACKING_MPC" and float(row["truth_y"]) > -2.5
        active = moving_actor and float(row["infantry3_x"]) < -6.7
        driver.move(1, x=1.1 if active else 0.)

    try:
        rows, arrived, log = drive_case("obstacle_moving_crossing", target, [-8., -2.8], domain=domain,
                                       extra_args=("obstacle_robots:=true", "hero1_spawn:=off",
                                                   "infantry3_spawn:=-9.35,-1.28"), on_sample=sample)
        assert float(arrived[0]["infantry3_x"]) > -7.7 and driver.top_speed > .25, log
        assert {r["status"] for r in rows} & {"DYNAMIC_HOLD", "DYNAMIC_YIELD", "REPLANNING"}, log
        closest = min(np.hypot(float(r["truth_x"])-float(r["infantry3_x"]),
                               float(r["truth_y"])-float(r["infantry3_y"])) for r in rows)
        return summary(rows, arrived, target) | {"max_tracked_speed_m_s": round(driver.top_speed, 3),
                                                "minimum_center_distance_m": round(closest, 3)}
    finally:
        driver.close()


def passage(domain):
    target = [2.35, 6.92]
    driver = Driver(domain)
    approach = retreat = False

    def sample(row):
        nonlocal approach, retreat
        approach |= row["status"] == "PASSAGE_CROSS"
        retreat |= row["status"] == "PASSAGE_CLEARING"
        x = float(row["hero1_x"])
        v = (1.1 if x < 3.8 else 0.) if retreat else (-1.1 if approach and x > .89 else 0.)
        driver.move(0, x=v)

    try:
        rows, arrived, log = drive_case("obstacle_passage_retreat", target, [-2.45, 6.92], yaw=.15,
                                       domain=domain, extra_args=("obstacle_robots:=true",
                                       "hero1_spawn:=3.85,6.92", "infantry3_spawn:=off"),
                                       on_sample=sample, timeout=145.)
        crossing, hold, reverse, cleared, replan = [next(i for i, r in enumerate(rows) if r["status"] == s)
            for s in ("PASSAGE_CROSS", "PASSAGE_HOLD", "PASSAGE_RETREAT", "PASSAGE_CLEARING", "REPLANNING")]
        assert crossing < hold < reverse < cleared < replan, log
        assert float(rows[reverse]["truth_x"]) > -PASSAGES[0].protected_depth, log
        assert float(rows[cleared]["truth_x"]) < -PASSAGES[0].protected_depth, log
        inside = [r for r in rows[reverse:cleared] if abs(float(r["truth_x"])) < PASSAGES[0].protected_depth]
        assert inside and all(float(r["roll"]) > 1.53 and r["gimbal_locked"] == "1" for r in inside), log
        result = summary(rows, arrived, target)
        result["retreat_m"] = round(float(rows[reverse]["truth_x"])-float(rows[cleared]["truth_x"]), 3)
        return result
    finally:
        driver.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cases", nargs="*", default=["parked", "moving", "passage"])
    args = parser.parse_args()
    checks = {"parked": parked, "moving": moving, "passage": passage}
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    first = int(os.environ.get("RM_NAV_VERIFY_DOMAIN", "157"))
    for i, case in enumerate(args.cases):
        print(case, checks[case](first+i), flush=True)
