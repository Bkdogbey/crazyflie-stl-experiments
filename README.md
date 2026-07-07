# crazyflie-stl-experiments

Reach-avoid **fan-disturbance study**: fly `deterministic` vs `pdstl`-optimised
paths on a real Crazyflie under a fan at levels `0 / 6 / 12 / 18`, and compare how
well each stays safe under wind.

This repo is the **experiment layer only**. The two libraries it builds on are
pinned as git submodules and never modified:

| Submodule | Role | Pinned at |
|-----------|------|-----------|
| `libs/irobot` | Crazyflie driver (`CrazyflieController`) | `e47130f` |
| `libs/probabilistic-dstl` | pdSTL planner (Gaussian-belief STL optimisation) | `0c42ee0` |

Nothing here edits either library — the one library extension we need
(`plan_waypoints` / `evaluate_spec`) lives in `cfstl/planner_ext.py` as a
`WaypointPlanner(Planner)` subclass. Upstream changes reach this repo only when you
deliberately bump a submodule pointer, so the experiment never breaks by surprise.

```
probabilistic-dstl  ──plans──►  waypoints/*.json  ──flown by──►  irobot
   (pinned submodule)             (the seam)                      (pinned submodule)
                    both driven by the cfstl/ experiment layer
```

## Setup

```bash
git clone --recurse-submodules <this-repo>
cd crazyflie-stl-experiments
# or, if already cloned:
git submodule update --init --recursive

pip install numpy pyyaml torch    # + cflib for real flights
```

The submodules are pinned to exact commits; `submodule update` checks out those
commits, not the latest upstream.

## Layout

```
cfstl/
├── _bootstrap.py        puts the two submodule source roots on sys.path
├── planner_ext.py       WaypointPlanner subclass (keeps pdSTL pristine)
├── calibrate_noise.py   re-fit dt/u_max/q_std/x0_cov from real flight logs
├── generate_waypoints.py run the planner offline -> waypoints/*.json
└── flight/
    ├── waypoint_flight.py  load JSON, fly via go_to, log (has --dry-run)
    ├── flight_logger.py    commanded + actual CSV, safety flags, auto run numbers
    ├── mpc_executor.py     experimental online closed-loop MPC
    └── recipes/            hardware bring-up: connect -> lighthouse -> hover -> waypoints
configs/     scenario + fitted calibration YAML
data/hardware_logs/   fan00 baseline CSVs used by calibrate_noise
logs/        commanded/actual CSV dataset
waypoints/   pdSTL JSON handoff files
```

## Workflow

```bash
# 1. Re-fit hardware noise from the baseline flights
python -m cfstl.calibrate_noise --write

# 2. Generate plans (deterministic sine + pdSTL-optimised)
python -m cfstl.generate_waypoints --condition deterministic
python -m cfstl.generate_waypoints --condition pdstl --fan 12

# 3. Dry-run (no hardware) to validate a plan and the logger
python -m cfstl.flight.waypoint_flight --condition pdstl --fan 12 --dry-run

# 4. Bring up hardware, then fly
python -m cfstl.flight.recipes.test1_connect
python -m cfstl.flight.recipes.test2_lighthouse_lock
python -m cfstl.flight.recipes.test3_hover
python -m cfstl.flight.recipes.test4_waypoint_flight
python -m cfstl.flight.waypoint_flight --condition pdstl --fan 12 \
    --uri radio://0/80/2M/E7E7E7E781
```

Each trial writes `logs/<condition>_fan<XX>_run<NN>_<ts>_{commanded,actual}.csv`,
run numbers auto-incrementing per `(condition, fan)`.

## Why 2D is correct

The drone flies at a constant altitude (`z_height`, default 0.2 m), so planning
`(x, y)` and holding `z` is the real physics, not a simplification.

## Calibration note (closed-loop vs open-loop)

The planner grows belief covariance open-loop (`P += Q` each step); a real
position-controlled drone has *bounded* ~cm tracking error. So `calibrate_noise.py`
measures the steady-state jitter `σ_ss` and sets `q_std = σ_ss/√T`, making the
planner's accumulated covariance match reality instead of blowing up over the
horizon. See the module docstring for details.

## Updating a pinned library

```bash
cd libs/probabilistic-dstl && git fetch && git checkout <new-sha> && cd ../..
git add libs/probabilistic-dstl && git commit -m "Bump pdstl to <new-sha>"
```
