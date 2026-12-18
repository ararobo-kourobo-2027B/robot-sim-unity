"""Scores an evaluation run of the ROS 2 node against simulator ground truth.

    uv run python tools/analyze_eval.py events.csv gt.csv [--team tag1_left] [--json summary.json]

events.csv: kourobo2027_rl_nav goal_sequence output; gt.csv: tools/unity/RLNavSimTools.cs RecordGroundTruth.
Arrival (true): position error < tol_xy, yaw error < tol_yaw, speed < 0.05 m/s, yaw rate < 0.1 rad/s for hold_s.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "ros2", "kourobo2027_rl_nav"))
from kourobo2027_rl_nav.nav_features import NavGeometry, NavSpec  # noqa: E402

SPEC = os.path.join(ROOT, "Assets", "StreamingAssets", "rl_nav", "kourobo2027_nav_spec.json")


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("events")
    ap.add_argument("gt")
    ap.add_argument("--team", default="tag1_left")
    ap.add_argument("--tol-xy", type=float, default=None)
    ap.add_argument("--tol-yaw", type=float, default=None)
    ap.add_argument("--json")
    args = ap.parse_args()
    spec = NavSpec.load(SPEC)
    geom = NavGeometry(spec, args.team)
    tol_xy = args.tol_xy or spec.arrival_tolerance_xy
    tol_yaw = args.tol_yaw or spec.arrival_tolerance_yaw
    ev = np.genfromtxt(args.events, delimiter=",", names=True, encoding="utf-8-sig", dtype=None)
    gt = np.genfromtxt(args.gt, delimiter=",", names=True, encoding="utf-8-sig")
    t = gt["sim_time"]
    speed = np.hypot(gt["vx"], gt["vy"])
    pen = np.array([geom.footprint_penetration(x, y, yaw, spec.footprint_half_x, spec.footprint_half_y)
                    for x, y, yaw in zip(gt["x"], gt["y"], gt["yaw"])])

    rows = []
    sent = np.atleast_1d(ev["sent_time"]).astype(float)
    for i, e in enumerate(np.atleast_1d(ev)):
        start = sent[i]
        end = sent[i + 1] if i + 1 < len(sent) else t[-1]
        m = (t >= start) & (t < end)
        if not m.any():
            continue
        tt = t[m]
        err = np.hypot(gt["x"][m] - e["goal_x"], gt["y"][m] - e["goal_y"])
        yerr = np.abs(wrap(gt["yaw"][m] - e["goal_yaw"]))
        ok = (err < tol_xy) & (yerr < tol_yaw) & (speed[m] < 0.05) & (np.abs(gt["wz"][m]) < 0.1)
        arrive = None
        run_start = None
        for k in range(len(tt)):
            if ok[k]:
                run_start = tt[k] if run_start is None else run_start
                if tt[k] - run_start >= spec.arrival_hold_s:
                    arrive = run_start
                    break
            else:
                run_start = None
        d0 = float(err[0])
        # Error once the node had stopped the robot (last 0.3 s before the next goal).
        tail = tt >= tt[-1] - 0.3
        rows.append({
            "index": int(e["index"]),
            "distance_m": d0,
            "yaw_change_deg": float(np.degrees(yerr[0])),
            "node_result": str(e["result"]),
            "true_arrival_s": None if arrive is None else float(arrive - start),
            "final_error_mm": float(1000 * err[tail].mean()),
            "final_yaw_error_deg": float(np.degrees(yerr[tail].mean())),
            "max_speed_mps": float(speed[m].max()),
            "max_penetration_mm": float(1000 * max(0.0, pen[m].max())),
            "min_clearance_mm": float(-1000 * pen[m].max()),
        })

    arrived = [r for r in rows if r["true_arrival_s"] is not None]
    long_moves = [r for r in arrived if r["distance_m"] >= 1.0]
    summary = {
        "goals": len(rows),
        "node_reported_arrived": sum(r["node_result"] == "arrived" for r in rows),
        "true_arrived": len(arrived),
        "tolerance": {"xy_m": tol_xy, "yaw_deg": math.degrees(tol_yaw), "hold_s": spec.arrival_hold_s},
        "final_error_mm_mean": float(np.mean([r["final_error_mm"] for r in rows])),
        "final_error_mm_max": float(np.max([r["final_error_mm"] for r in rows])),
        "final_yaw_error_deg_mean": float(np.mean([r["final_yaw_error_deg"] for r in rows])),
        "arrival_time_s_mean": float(np.mean([r["true_arrival_s"] for r in arrived])) if arrived else None,
        "seconds_per_meter_long_moves": float(np.mean([r["true_arrival_s"] / r["distance_m"] for r in long_moves]))
        if long_moves else None,
        "max_speed_mps": float(max(r["max_speed_mps"] for r in rows)),
        "violations_over_10mm": sum(r["max_penetration_mm"] > 10.0 for r in rows),
        "min_clearance_mm": float(min(r["min_clearance_mm"] for r in rows)),
        "per_goal": rows,
    }
    print(json.dumps({k: v for k, v in summary.items() if k != "per_goal"}, indent=2))
    for r in rows:
        print(f"#{r['index']:2d} d={r['distance_m']:.2f}m dyaw={r['yaw_change_deg']:5.1f}deg node={r['node_result']:7s} "
              f"true_arrival={'%.2fs' % r['true_arrival_s'] if r['true_arrival_s'] is not None else '  -  '} "
              f"final={r['final_error_mm']:5.1f}mm/{r['final_yaw_error_deg']:.2f}deg vmax={r['max_speed_mps']:.2f} "
              f"clearance={r['min_clearance_mm']:.0f}mm")
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2)


if __name__ == "__main__":
    main()
