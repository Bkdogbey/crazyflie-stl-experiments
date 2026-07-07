#!/usr/bin/env python3
"""generate_waypoints.py — emit Crazyflie waypoints for the reach-avoid experiment.

Runs the pinned pdSTL planner offline from the mission scenario and writes a JSON
file that the flight rig (cfstl.flight.waypoint_flight) reads and flies.

Conditions:
    deterministic  the raw sine path, unoptimised
    pdstl          the sine path warm-starting a pdSTL uncertainty optimisation

Usage:
    python -m cfstl.generate_waypoints --condition pdstl --fan 12
    python -m cfstl.generate_waypoints --condition deterministic --plot
"""
from __future__ import annotations

import argparse
import datetime
import json
import os

import cfstl._bootstrap  # noqa: F401  (puts planning/pdstl/utils on the path)

import numpy as np
import torch

from utils import get_device, load_config
from planning.dynamics import SingleIntegrator
from planning.environment import Environment

from cfstl.planner_ext import WaypointPlanner

_HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(_HERE)
SCENARIO = os.path.join(REPO_ROOT, "configs", "crazyflie_reach_avoid.yaml")
CALIBRATION = os.path.join(REPO_ROOT, "configs", "crazyflie_calibration.yaml")
OUT_DIR = os.path.join(REPO_ROOT, "waypoints")


def _load_scenario():
    cfg = load_config(SCENARIO)
    hw = dict(cfg["hardware"])
    x0_cov = list(cfg["x0_cov"])
    if os.path.exists(CALIBRATION):
        cal_hw = load_config(CALIBRATION).get("hardware", {})
        hw.update({k: cal_hw[k] for k in ("dt", "u_max", "q_std") if k in cal_hw})
        x0_cov = cal_hw.get("x0_cov", x0_cov)
        print(f"[calibration] overlaid {CALIBRATION}")
    return cfg, hw, x0_cov


def _sine_waypoints(cfg, z):
    s = cfg["sine_path"]
    y = np.linspace(-s["start_0"], s["y_end"], s["n_points"])
    x = s["amp"] * np.sin(np.pi * y / s["start_0"])
    return np.column_stack([x, y, np.full_like(x, z)])


def _sine_init_guess(sine_xyz, dt):
    vels = np.diff(sine_xyz[:, :2], axis=0) / dt
    vels = np.vstack([vels, [[0.0, 0.0]]])
    return torch.tensor(vels, dtype=torch.float32)


def _build_environment(cfg, device):
    env = Environment(device=device)
    for obs in cfg["obstacles"]:
        env.add_obstacle(x_range=obs["x_range"], y_range=obs["y_range"])
    env.set_goal(x_range=cfg["goal"]["x_range"], y_range=cfg["goal"]["y_range"])
    return env


def _write_json(path, *, condition, fan, waypoints, cfg, hw, rho_before, rho_after):
    payload = {
        "metadata": {
            "condition": condition, "fan": fan,
            "generated": datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "rho_before": round(rho_before, 4), "rho_after": round(rho_after, 4),
            "alpha": cfg["planner"]["alpha"], "dt": hw["dt"], "u_max": hw["u_max"],
            "q_std": hw["q_std"], "z_height": hw["z_height"], "T": hw["T"],
        },
        "obstacles": [
            [o["x_range"][0], o["x_range"][1], o["y_range"][0], o["y_range"][1]]
            for o in cfg["obstacles"]
        ],
        "goal": [cfg["goal"]["x_range"][0], cfg["goal"]["x_range"][1],
                 cfg["goal"]["y_range"][0], cfg["goal"]["y_range"][1]],
        "waypoints": [[round(x, 6), round(y, 6), round(z, 3)] for x, y, z in waypoints],
    }
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as fh:
        json.dump(payload, fh, indent=2)
    return payload


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--condition", default="pdstl", choices=["pdstl", "deterministic"])
    ap.add_argument("--fan", type=int, default=0, choices=[0, 6, 12, 18])
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()

    device = get_device()
    cfg, hw, x0_cov = _load_scenario()
    T, dt, z = hw["T"], hw["dt"], hw["z_height"]

    dynamics = SingleIntegrator(dt=dt, u_max=hw["u_max"], q_std=hw["q_std"], device=device)
    env = _build_environment(cfg, device)
    planner = WaypointPlanner(dynamics, env, T, config=cfg["planner"])

    x0_mean = torch.tensor(cfg["x0_mean"], dtype=torch.float32, device=device)
    x0_cov_t = torch.diag(torch.tensor(x0_cov, dtype=torch.float32, device=device))

    sine_xyz = _sine_waypoints(cfg, z)
    init_u = _sine_init_guess(sine_xyz, dt).to(device)

    rho_before = planner.evaluate_spec(x0_mean, x0_cov_t, init_u)
    print(f"rho_before (sine path): {rho_before:.4f}")

    if args.condition == "deterministic":
        waypoints = sine_xyz.tolist()
        rho_after = rho_before
    else:
        result = planner.plan_waypoints(x0_mean, x0_cov_t, init_guess=init_u, verbose=True)
        rho_after = result["best_p"]
        positions = result["mean_trace"].squeeze(0).detach().cpu().numpy()
        waypoints = [(float(px), float(py), z) for px, py in positions]
        print(f"rho_after  (optimised): {rho_after:.4f}")

    out_path = os.path.join(OUT_DIR, f"waypoints_{args.condition}.json")
    _write_json(out_path, condition=args.condition, fan=args.fan, waypoints=waypoints,
                cfg=cfg, hw=hw, rho_before=rho_before, rho_after=rho_after)
    print(f"Wrote {len(waypoints)} waypoints -> {out_path}")


if __name__ == "__main__":
    main()
