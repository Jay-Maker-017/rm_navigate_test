#!/usr/bin/env python3
"""Verify the real ROS/MuJoCo navigation stack in all six low RM27 tunnels."""
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
import sys

import numpy as np

from verify import drive_case, ROOT
sys.path.insert(0, str(ROOT))
from rm_nav.gimbal import CHASSIS_SPIN_RATE, GROUND_SPIN_RATE
from rm_nav.passages import Crossing, MIN_WALL_MARGIN, PASSAGES, PROFILE


def verify(case, gate, spawn, target, domain, bump=False, direction=1):
    opts = ("gimbal_bump_at:=passage",) if bump else ()
    rows, arrived, log = drive_case(case, target, spawn, yaw=.15 if bump else 0.,
                                    extra_args=opts, domain=domain, arrival_samples=14)
    phases = [r for r in rows if r["passage"] == gate.name]
    cross = [r for r in phases if r["status"] == "PASSAGE_CROSS"]
    statuses = {r["status"] for r in phases}
    assert cross and {"PASSAGE_ALIGN", "PASSAGE_HOME", "PASSAGE_FOLD", "PASSAGE_CROSS", "PASSAGE_RECOVER"} <= statuses, log

    def values(rs, *keys):
        return np.array([[float(r[k]) for k in keys] for r in rs])

    result = values(arrived[-1:], "truth_x", "truth_y")[0]
    final_error = float(np.linalg.norm(result-target))
    truth_xy = values(cross, "truth_x", "truth_y")
    u, v = gate.coordinates(truth_xy)
    under = np.abs(u) < gate.roof_half_depth
    chassis, gimbal, relative = values(arrived[-4:], "chassis_rate", "gimbal_ground_rate", "gimbal_rate").T
    guards = int(arrived[-1]["guard_stops"])
    holds = int(arrived[-1]["interlock_holds"])
    assert u.min() < -gate.roof_half_depth and u.max() > gate.roof_half_depth and under.sum() >= 5, log
    crossing = Crossing(gate, direction)
    transitions = {}
    for state in ("PASSAGE_ALIGN", "PASSAGE_HOME", "PASSAGE_FOLD", "PASSAGE_RECOVER"):
        row = next(r for r in phases if r["status"] == state)
        transitions[state] = float(crossing.progress(values([row], "truth_x", "truth_y")[0]))
    assert abs(transitions["PASSAGE_ALIGN"]+crossing.entry_distance) < .15, (log, transitions)
    for state in ("PASSAGE_HOME", "PASSAGE_FOLD"):
        assert -crossing.fold_distance-.16 < transitions[state] < -gate.protected_depth, (log, transitions)
    assert crossing.release_distance-1e-6 <= transitions["PASSAGE_RECOVER"] < crossing.release_distance+.13, (log, transitions)
    assert all(r["gimbal_locked"] == "0" for r in phases if r["status"] == "PASSAGE_ALIGN"), log
    assert all(r["gimbal_locked"] == "1" for r in phases if r["status"] in ("PASSAGE_HOME", "PASSAGE_FOLD")), log
    approach_stats = {}
    if gate.early_align:
        assert {"PASSAGE_APPROACH", "PASSAGE_DEPART"} <= statuses, log
        approach = [r for r in phases if r["status"] == "PASSAGE_APPROACH"]
        assert all(r["gimbal_locked"] == "0" for r in approach + [r for r in phases if r["status"] == "PASSAGE_DEPART"]), log
        approaching_heading = values(approach, "chassis_yaw")[:, 0]
        assert max(map(gate.yaw_error, approaching_heading)) < math.radians(7), log
        approach_spin = float(np.median(values(approach, "gimbal_ground_rate")))
        assert abs(approach_spin-GROUND_SPIN_RATE) < .4, (log, approach_spin)
        approach_stats["gimbal_ground_spin_while_approaching_rad_s"] = approach_spin
    errors = values(cross, "error_xy")[:, 0]
    body_angles = values(cross, "chassis_yaw")[:, 0]
    body_quarter = round((np.median(body_angles[under])-gate.heading(direction))/(math.pi/2)) % 4
    gimbal_angles = values(cross, "gimbal_yaw")[:, 0]
    roll = values(cross, "roll")[:, 0]
    body_delta = np.array([gate.yaw_error(angle) for angle in body_angles[under]])
    gimbal_delta = np.angle(np.exp(1j*gimbal_angles[under]))
    assert np.max(np.abs(body_delta)) < math.radians(7), log
    assert np.max(np.abs(gimbal_delta)) < math.radians(2.6) and np.min(roll[under]) > math.radians(88), log
    assert np.max(np.abs(v[under])) < .105 and np.max(errors) < .22, log
    assert np.max(np.abs(values(cross, "chassis_rate")[under])) < .12, log
    assert np.all(np.abs(chassis-CHASSIS_SPIN_RATE) < .04), (log, chassis)
    assert np.all(np.abs(gimbal-GROUND_SPIN_RATE) < .13), (log, gimbal)
    assert final_error < .15 and guards == 0, (log, final_error, guards)
    if bump:
        paused = [r for r in phases if r["status"] == "PASSAGE_HOLD"]
        assert paused and holds > 0, log
        paused_xy = values(paused, "truth_x", "truth_y")
        assert np.max(np.linalg.norm(paused_xy - paused_xy[0], axis=1)) < .02, log
    else:
        assert holds == 0, log
    with np.load(PROFILE) as profile:
        headroom = float(profile[gate.name+"_headroom"])
        if gate.measure_walls:
            bounds = profile[gate.name+"_walls"]
            samples = values(phases, "truth_x", "truth_y", "chassis_yaw")
            margin = min(gate.wall_margin(r[:2], r[2], bounds) for r in samples)
            assert np.isfinite(margin) and margin >= MIN_WALL_MARGIN, (log, margin)
            approach_stats.update(mesh_side_wall_margin_m=margin, centerline_x_m=float(gate.center[0]))
    return dict(gate=gate.name, direction=direction, spawn_xy=spawn, goal_xy=target, measured_clearance_m=headroom,
                chassis_orientation=("forward", "sideways", "reverse", "sideways")[body_quarter],
                align_distance_from_roof_center_m=-transitions["PASSAGE_ALIGN"],
                gimbal_home_distance_from_roof_center_m=-transitions["PASSAGE_HOME"],
                fold_distance_from_roof_center_m=-transitions["PASSAGE_FOLD"],
                unfold_distance_from_roof_center_m=transitions["PASSAGE_RECOVER"],
                final_goal_error_m=final_error, max_cross_track_under_roof_m=float(np.max(np.abs(v[under]))),
                max_localization_error_m=float(np.max(errors)), footprint_guard_stops=guards,
                interlock_ticks=holds, chassis_ground_spin_rad_s=float(chassis.mean()),
                gimbal_ground_spin_rad_s=float(gimbal.mean()), gimbal_joint_spin_rad_s=float(relative.mean()),
                **approach_stats)


if __name__ == "__main__":
    positions = {
        "north_far": ([-2.35, 6.92], [2.35, 6.92]),
        "north_near": ([-2.65, 5.84], [2., 5.88]),
        "north_road": ([4.85, 4.17], [4.85, 6.42]),
        "south_far": ([2.35, -6.92], [-2.35, -6.92]),
        "south_near": ([2.65, -5.88], [-2., -5.88]),
        "south_road": ([-4.85, -4.17], [-4.85, -6.42]),
    }
    first_domain = int(os.environ.get("RM_NAV_VERIFY_DOMAIN", "173"))
    runs = [(p.name, p, *positions[p.name], first_domain+i) for i, p in enumerate(PASSAGES)]
    runs.extend((p.name+"_reverse", p, *positions[p.name][::-1], first_domain+len(PASSAGES)+i,
                 False, -1) for i, p in enumerate(PASSAGES))
    runs.append(("disturbed_north_far", PASSAGES[0], [-2.45, 6.92], [2.35, 6.92],
                 first_domain+2*len(PASSAGES), True))
    with ThreadPoolExecutor(max_workers=3) as pool:
        results = {}
        for args, job in zip(runs, [pool.submit(verify, *args) for args in runs]):
            results[args[0]] = job.result()
            print(args[0], results[args[0]], flush=True)
    assert {report["chassis_orientation"] for report in results.values()} == {"forward", "reverse", "sideways"}
    (ROOT / "artifacts/passage_verification.json").write_text(json.dumps(results, indent=2)+"\n")
