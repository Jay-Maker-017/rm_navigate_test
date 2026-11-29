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
from rm_nav.passages import PASSAGES, PROFILE


def verify(case, gate, spawn, target, domain, bump=False):
    opts = ("chassis_spin:=0.20", "gimbal_bump_at:=13.3") if bump else ()
    rows, arrived, log = drive_case(case, target, spawn, yaw=.15 if bump else 0.,
                                    extra_args=opts, domain=domain)
    cross = [r for r in rows if r["status"] == "PASSAGE_CROSS" and r["passage"] == gate.name]
    statuses = {r["status"] for r in rows if r["passage"] == gate.name}
    assert cross and {"PASSAGE_ALIGN", "PASSAGE_FOLD", "PASSAGE_CROSS", "PASSAGE_RECOVER"} <= statuses, log

    def values(rs, *keys):
        return np.array([[float(r[k]) for k in keys] for r in rs])

    result = values(arrived[-1:], "truth_x", "truth_y")[0]
    final_error = float(np.linalg.norm(result-target))
    truth_xy = values(cross, "truth_x", "truth_y")
    u, v = gate.coordinates(truth_xy)
    under = np.abs(u) < gate.roof_half_depth
    spin = values(arrived[-4:], "gimbal_rate")
    guards = int(arrived[-1]["guard_stops"])
    holds = int(arrived[-1]["interlock_holds"])
    assert u.min() < -gate.roof_half_depth and u.max() > gate.roof_half_depth and under.sum() >= 5, log
    errors = values(cross, "error_xy")[:, 0]
    body_angles = values(cross, "chassis_yaw")[:, 0]
    gimbal_angles = values(cross, "gimbal_yaw")[:, 0]
    roll = values(cross, "roll")[:, 0]
    body_delta = np.angle(np.exp(1j*(body_angles[under]-gate.heading(1))))
    gimbal_delta = np.angle(np.exp(1j*gimbal_angles[under]))
    assert np.max(np.abs(body_delta)) < math.radians(7), log
    assert np.max(np.abs(gimbal_delta)) < math.radians(2.6) and np.min(roll[under]) > math.radians(88), log
    assert np.max(np.abs(v[under])) < .105 and np.max(errors) < .22, log
    assert np.all(np.abs(spin-1.) < .03) and final_error < .15 and guards == 0, log
    if bump:
        paused = [r for r in rows if r["status"] == "PASSAGE_HOLD" and r["passage"] == gate.name]
        assert paused and holds > 0, log
        paused_xy = values(paused, "truth_x", "truth_y")
        assert np.max(np.linalg.norm(paused_xy - paused_xy[0], axis=1)) < .02, log
        assert abs(np.diff(np.unwrap(values(arrived[-4:], "chassis_yaw")[:, 0])).mean()/.1-.20) < .03, log
    else:
        assert holds == 0, log
    with np.load(PROFILE) as profile:
        headroom = float(profile[gate.name+"_headroom"])
    return dict(gate=gate.name, spawn_xy=spawn, goal_xy=target, measured_clearance_m=headroom,
                final_goal_error_m=final_error, max_cross_track_under_roof_m=float(np.max(np.abs(v[under]))),
                max_localization_error_m=float(np.max(errors)), footprint_guard_stops=guards,
                interlock_ticks=holds, spin_after_exit_rad_s=float(spin.mean()))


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
    runs.append(("disturbed_north_far", PASSAGES[0], [-2.45, 6.92], [2.35, 6.92],
                 first_domain+len(PASSAGES), True))
    with ThreadPoolExecutor(max_workers=3) as pool:
        results = {}
        for args, job in zip(runs, [pool.submit(verify, *args) for args in runs]):
            results[args[0]] = job.result()
            print(args[0], results[args[0]], flush=True)
    (ROOT / "artifacts/passage_verification.json").write_text(json.dumps(results, indent=2)+"\n")
