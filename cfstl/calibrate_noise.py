#!/usr/bin/env python3
"""calibrate_noise.py — fit the planner's hardware constants from real flight logs.

The pdSTL planner is only honest if the Gaussian process noise Q it propagates
matches the drone's real behaviour. Re-fit, from the deterministic fan=0 baseline
flights under data/hardware_logs/:

    dt      mean inter-waypoint time            (from commanded CSVs)
    u_max   fastest commanded leg [m/s]         (from commanded CSVs)
    q_std   open-loop per-step process std [m]  (see below)
    x0_cov  initial position variance [m^2]     (from the static hold)

Closed-loop vs open-loop subtlety: the real drone is position-controlled, so its
tracking error is BOUNDED (steady-state ~cm). The planner model is open-loop and
grows covariance by Q every step, so feeding the measured steady-state error as
per-step Q double-counts it (blows up sqrt(T)x over the horizon). So we measure
the steady-state jitter sigma_ss, then set q_std = sigma_ss / sqrt(T) so the
planner's *accumulated* covariance over T steps matches reality.

sigma_ss = jitter of the actual path around its own smooth trend (timescale-robust:
deliberate maneuvers live in the smooth trend, only unmodelled wobble in the residual).

Usage:
    python -m cfstl.calibrate_noise --write
    python -m cfstl.calibrate_noise --horizon 10 --logs-dir data/hardware_logs
"""
from __future__ import annotations

import argparse
import csv
import glob
import os
import re
from collections import defaultdict

import numpy as np
import yaml

_HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(_HERE)
DEFAULT_LOGS = os.path.join(REPO_ROOT, "data", "hardware_logs")
DEFAULT_OUT = os.path.join(REPO_ROOT, "configs", "crazyflie_calibration.yaml")

_STEM_RE = re.compile(r"^(?P<stem>.+)_(?P<kind>commanded|actual)\.csv$")


def _read_csv(path):
    t, x, y = [], [], []
    for row in csv.DictReader(open(path, newline="")):
        t.append(float(row["t"]))
        x.append(float(row["x"]))
        y.append(float(row["y"]))
    return np.asarray(t), np.asarray(x), np.asarray(y)


def _pair_trials(logs_dir, condition="deterministic", fan=0):
    prefix = f"{condition}_fan{fan:02d}_run"
    trials = defaultdict(dict)
    for path in glob.glob(os.path.join(logs_dir, f"{prefix}*.csv")):
        m = _STEM_RE.match(os.path.basename(path))
        if m:
            trials[m.group("stem")][m.group("kind")] = path
    return {k: v for k, v in trials.items() if "commanded" in v and "actual" in v}


def calibrate(logs_dir, condition="deterministic", fan=0, dt=None, horizon=10,
              static_hold_s=1.0):
    trials = _pair_trials(logs_dir, condition, fan)
    if not trials:
        raise FileNotFoundError(f"No paired {condition} fan{fan:02d} CSVs in {logs_dir!r}")

    dts, speeds, innovations, static_pts = [], [], [], []

    for _stem, paths in sorted(trials.items()):
        ct, cx, cy = _read_csv(paths["commanded"])
        at, ax, ay = _read_csv(paths["actual"])
        if len(ct) < 3 or len(at) < 3:
            continue
        d_t = np.diff(ct)
        good = d_t > 1e-3
        dts.extend(d_t[good].tolist())
        seg = np.hypot(np.diff(cx), np.diff(cy))
        speeds.extend((seg[good] / d_t[good]).tolist())
        hold = at <= (at[0] + static_hold_s)
        if hold.sum() >= 3:
            static_pts.append(np.column_stack([ax[hold], ay[hold]]))

    step_dt = dt if dt is not None else float(np.mean(dts))

    def _smooth(a, w=9):
        return np.convolve(a, np.ones(w) / w, mode="same")

    for _stem, paths in sorted(trials.items()):
        at, ax, ay = _read_csv(paths["actual"])
        if len(ax) < 15:
            continue
        rx = (ax - _smooth(ax))[6:-6]
        ry = (ay - _smooth(ay))[6:-6]
        innovations.append(np.column_stack([rx, ry]))

    r = np.vstack(innovations)
    Q_ss = np.cov(r, rowvar=False)
    sigma_ss = float(np.sqrt(np.mean(np.diag(Q_ss))))
    q_std = float(sigma_ss / np.sqrt(max(horizon, 1)))

    static = np.vstack(static_pts)
    x0_cov = np.var(static - static.mean(axis=0), axis=0)

    return {
        "dt": round(step_dt, 4),
        "u_max": round(float(np.max(speeds)), 4),
        "q_std": round(q_std, 5),
        "x0_cov": [float(f"{x0_cov[0]:.3e}"), float(f"{x0_cov[1]:.3e}")],
        "_meta": {
            "n_trials": len(trials), "condition": condition, "fan": fan,
            "horizon": horizon, "sigma_ss": round(sigma_ss, 5),
            "Q_ss_matrix": [[float(Q_ss[i, j]) for j in range(2)] for i in range(2)],
        },
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--logs-dir", default=DEFAULT_LOGS)
    ap.add_argument("--condition", default="deterministic", choices=["deterministic", "pdstl"])
    ap.add_argument("--fan", type=int, default=0)
    ap.add_argument("--horizon", type=int, default=10,
                    help="planner horizon T used to scale q_std")
    ap.add_argument("--write", action="store_true", help=f"write to {DEFAULT_OUT}")
    args = ap.parse_args()

    cal = calibrate(args.logs_dir, args.condition, args.fan, horizon=args.horizon)
    meta = cal.pop("_meta")

    print(f"Calibrated from {meta['n_trials']} {meta['condition']} fan{meta['fan']:02d} trials")
    print(f"  dt       = {cal['dt']} s")
    print(f"  u_max    = {cal['u_max']} m/s")
    print(f"  sigma_ss = {meta['sigma_ss']} m   (measured steady-state tracking jitter)")
    print(f"  q_std    = {cal['q_std']} m/step  (= sigma_ss / sqrt(T={meta['horizon']}))")
    print(f"  x0_cov   = {cal['x0_cov']} m^2")

    if args.write:
        with open(DEFAULT_OUT, "w") as fh:
            yaml.safe_dump({"hardware": cal}, fh, sort_keys=False)
        print(f"\nWrote {DEFAULT_OUT}")


if __name__ == "__main__":
    main()
