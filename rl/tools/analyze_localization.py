"""Compares recorded gn10 output with simulator ground truth (calibration of the training error model).

    uv run python tools/analyze_localization.py ../Temp/rl_nav/calib_gt.csv ../Temp/rl_nav/calib_pose.csv

calib_gt.csv:   sim_time,x,y,yaw,vx,vy,wz          (tools/unity/RLNavSimTools.cs)
calib_pose.csv: receive_time,stamp,x,y,yaw,cov_xx  (kourobo2027_rl_nav record_localization)
"""
import argparse
import json

import numpy as np


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def load(path):
    return np.genfromtxt(path, delimiter=",", names=True, encoding="utf-8-sig")


def interp_gt(gt, t):
    yaw = np.unwrap(gt["yaw"])
    return (np.interp(t, gt["sim_time"], gt["x"]), np.interp(t, gt["sim_time"], gt["y"]),
            wrap(np.interp(t, gt["sim_time"], yaw)),
            np.hypot(np.interp(t, gt["sim_time"], gt["vx"]), np.interp(t, gt["sim_time"], gt["vy"])),
            np.interp(t, gt["sim_time"], gt["wz"]))


def correlation_time(e, dt):
    e = e - e.mean()
    if e.std() < 1e-9:
        return 0.0
    ac = np.correlate(e, e, "full")[len(e) - 1:]
    ac /= ac[0]
    below = np.nonzero(ac < np.exp(-1))[0]
    return float(below[0] * dt) if below.size else float(len(e) * dt)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("gt")
    ap.add_argument("pose")
    ap.add_argument("--json", help="write the summary here")
    args = ap.parse_args()
    gt = load(args.gt)
    pose = load(args.pose)
    t0, t1 = gt["sim_time"][0], gt["sim_time"][-1]
    pose = pose[(pose["stamp"] >= t0 + 0.2) & (pose["stamp"] <= t1)]
    predicted = pose["cov_xx"] >= 0.01
    measured = pose[~predicted]

    stamps = measured["stamp"]
    periods = np.diff(stamps)
    latency = measured["receive_time"] - measured["stamp"]

    # Lag that best explains the error while moving.
    lags = np.arange(-0.05, 0.1001, 0.0025)
    rms = []
    for lag in lags:
        x, y, _, _, _ = interp_gt(gt, stamps - lag)
        rms.append(np.sqrt(np.mean((measured["x"] - x) ** 2 + (measured["y"] - y) ** 2)))
    best_lag = float(lags[int(np.argmin(rms))])

    x, y, yaw, speed, wz = interp_gt(gt, stamps)
    ex, ey, eyaw = measured["x"] - x, measured["y"] - y, wrap(measured["yaw"] - yaw)
    exy = np.hypot(ex, ey)
    static = (speed < 0.01) & (np.abs(wz) < 0.02)
    moving = speed > 0.3
    dt = float(np.median(periods)) if periods.size else 0.02

    def stats(mask):
        if not mask.any():
            return None
        return {
            "n": int(mask.sum()),
            "xy_mean_m": float(exy[mask].mean()), "xy_p95_m": float(np.percentile(exy[mask], 95)),
            "xy_max_m": float(exy[mask].max()),
            "bias_x_m": float(ex[mask].mean()), "bias_y_m": float(ey[mask].mean()),
            "std_x_m": float(ex[mask].std()), "std_y_m": float(ey[mask].std()),
            "yaw_mean_abs_deg": float(np.degrees(np.abs(eyaw[mask]).mean())),
            "yaw_bias_deg": float(np.degrees(eyaw[mask].mean())), "yaw_std_deg": float(np.degrees(eyaw[mask].std())),
        }

    # White vs correlated parts while standing still: the first difference of white noise has twice its variance.
    white_xy = float(np.sqrt(0.5 * np.var(np.diff(ex[static])))) if static.sum() > 3 else None
    white_yaw = float(np.sqrt(0.5 * np.var(np.diff(eyaw[static])))) if static.sum() > 3 else None

    summary = {
        "duration_s": float(t1 - t0),
        "poses": int(len(pose)), "predicted_poses": int(predicted.sum()),
        "rate_hz": float(1.0 / np.median(periods)) if periods.size else None,
        "period_p95_s": float(np.percentile(periods, 95)) if periods.size else None,
        "gaps_over_0_1s": int((periods > 0.1).sum()), "longest_gap_s": float(periods.max()) if periods.size else None,
        "latency_mean_s": float(latency.mean()), "latency_p95_s": float(np.percentile(latency, 95)),
        "latency_max_s": float(latency.max()),
        "best_motion_lag_s": best_lag,
        "rms_at_lag0_m": float(rms[int(np.argmin(np.abs(lags)))]), "rms_at_best_lag_m": float(min(rms)),
        "all": stats(np.ones_like(exy, dtype=bool)), "static": stats(static), "moving_over_0_3mps": stats(moving),
        "static_white_xy_m": white_xy, "static_white_yaw_deg": float(np.degrees(white_yaw)) if white_yaw else None,
        "corr_time_x_s": correlation_time(ex, dt), "corr_time_yaw_s": correlation_time(eyaw, dt),
        "max_speed_mps": float(speed.max()),
    }
    print(json.dumps(summary, indent=2))
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2)


if __name__ == "__main__":
    main()
