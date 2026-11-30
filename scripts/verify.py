#!/usr/bin/env python3
"""Run the full Point-LIO -> GICP -> NavFn -> MPC stack through the RM27 slope, detour and wave crossings."""
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
from scipy.signal import find_peaks

ROOT = Path(__file__).resolve().parents[1]
RUNS = Path(os.environ.get("RM_NAV_RUNS", str(ROOT / "artifacts" / "runs"))).resolve()


def drive_case(name, target, spawn=None, yaw=None, extra_args=(), domain=None, arrival_samples=8,
               on_sample=None, timeout=90.):
    RUNS.mkdir(parents=True, exist_ok=True)
    csv_path = RUNS / (name+".csv")
    log_path = RUNS / (name+".log")
    csv_path.unlink(missing_ok=True)
    demo = ",".join(map(str, target))
    args = ["./scripts/run.sh", "gui:=false", "rviz:=false",
            f"demo:={demo}", f"csv:={csv_path}"]
    if spawn is not None:
        args.append("spawn:="+",".join(map(str, spawn)))
    if yaw is not None:
        args.append(f"yaw:={yaw}")
    args.extend(extra_args)
    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = str(domain) if domain is not None else env.get("RM_NAV_VERIFY_DOMAIN", "127")
    with log_path.open("w") as log:
        p = subprocess.Popen(args, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT,
                             start_new_session=True)
        try:
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and p.poll() is None:
                if csv_path.exists():
                    with csv_path.open() as f:
                        rows = [r for r in csv.DictReader(f) if r.get("guard_stops") is not None]
                    if on_sample is not None and rows:
                        on_sample(rows[-1])
                    reached = [r for r in rows if r["status"] == "ARRIVED"]
                    if len(reached) >= arrival_samples:
                        break
                    bad = next((r["status"] for r in rows if r["status"] in
                                ("GOAL_UNREACHABLE", "START_BLOCKED", "NO_PATH",
                                 "MPC_NO_SAFE_TRAJECTORY", "DYNAMIC_NO_PATH", "PASSAGE_NO_ROUTE",
                                 "PASSAGE_GIMBAL_FAULT")), None)
                    if bad:
                        raise RuntimeError(f"{name}: {bad}. See {log_path}")
                time.sleep(.3)
            else:
                raise RuntimeError(f"{name}: did not reach goal. See {log_path}")
        finally:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
                try:
                    p.wait(8)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait()
    return rows, reached, log_path


def run(name, target, min_climb, min_length, spawn=None, wave_bounds=None, yaw=None):
    rows, reached, log_path = drive_case(name, target, spawn, yaw)
    tracking = [r for r in rows if r["status"] in ("TRACKING_MPC", "PASSAGE_CROSS")]
    drive = np.array([[float(r[f"truth_{axis}"]) for axis in "xyz"] for r in tracking + reached])
    final = drive[-1]
    err = np.array([float(r["error_xy"]) for r in tracking])
    summary = {
        "target_xy": target,
        "distance_travelled_m": np.linalg.norm(np.diff(drive[:, :2], axis=0), axis=1).sum(),
        "final_goal_error_m": np.linalg.norm(final[:2]-target),
        "peak_climb_m": np.max(drive[:, 2]) - drive[0, 2],
        "localized_xy_rmse_in_motion_m": np.sqrt(np.mean(err**2)),
        "localized_xy_max_in_motion_m": np.max(err),
        "footprint_guard_stops": int(reached[-1]["guard_stops"]),
    }
    if (not np.isfinite(err).all() or summary["final_goal_error_m"] > .16
            or summary["localized_xy_max_in_motion_m"] > .20
            or summary["footprint_guard_stops"] or summary["peak_climb_m"] < min_climb
            or summary["distance_travelled_m"] < min_length):
        raise RuntimeError(f"{name}: outside acceptance thresholds: {summary}. See {log_path}")
    if wave_bounds is not None:
        xmin, ymin, xmax, ymax = wave_bounds
        x, y, z = drive.T
        in_wave = (xmin <= x) & (x <= xmax) & (ymin <= y) & (y <= ymax)
        heights = z[in_wave]
        peaks, _ = find_peaks(heights, prominence=.018)
        summary["wave_peaks_crossed"] = len(peaks)
        if in_wave.any():
            summary["wave_height_range_m"] = np.ptp(heights)
            summary["distance_inside_wave_m"] = np.ptp(x[in_wave])
        if len(peaks) < 7 or summary["distance_inside_wave_m"] < 2.3:
            raise RuntimeError(f"{name}: did not follow the waves: {summary}. See {log_path}")
    return summary


if __name__ == "__main__":
    RUNS.mkdir(parents=True, exist_ok=True)
    try:
        report = {}
        robot = json.loads((ROOT / "config/robot.json").read_text())
        waves = {s["name"]: s["bounds_xy"] for s in robot["wave_sections"]}
        for name, point, rise, length, spawn, yaw in (
                ("ramp", [-8., 0.], .16, 1.7, None, None),
                ("detour", [-8., 4.7], .14, 9.0, None, None),
                ("southwest", [-5.65, -6.5], .044, 3.5, [-9.5, -6.5], 0.),
                ("northeast", [5.65, 6.5], .044, 3.5, [9.5, 6.5], np.pi)):
            report[name] = run(name, np.array(point), rise, length, spawn, waves.get(name), yaw)
            report[name]["target_xy"] = point
            if spawn is not None:
                report[name].update(spawn_xy=spawn, yaw_rad=yaw)
            print(name, report[name], flush=True)
        (ROOT / "artifacts" / "verification.json").write_text(json.dumps(report, indent=2)+"\n")
    except RuntimeError as e:
        sys.exit(str(e))
