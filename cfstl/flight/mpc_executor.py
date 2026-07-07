"""mpc_executor.py — online (closed-loop) pdSTL execution.  EXPERIMENTAL STUB.

The offline path (waypoint_flight.py) produced the fan-study dataset and is the
recommended one. This sketches the online alternative: re-plan every step against
the live Lighthouse position, send the first control, repeat (receding-horizon MPC).

Needs on-hardware tuning before it is trustworthy in flight. Uses the pinned pdSTL
planner (already on the path via cfstl bootstrap) and the WaypointPlanner subclass.
"""
from __future__ import annotations

import time

import cfstl._bootstrap  # noqa: F401  (planning/ and pdstl/ on the path)


class CrazyflieMPCExecutor:
    """Receding-horizon pdSTL executor bridging live Lighthouse state to the drone.

    EXPERIMENTAL — loop structure only; gains/horizon/timing need hardware tuning.
    Prefer cfstl.flight.waypoint_flight for data collection.
    """

    def __init__(self, drone, *, dt=0.693, z_hold=0.2, q_std=0.0159, u_max=0.44,
                 horizon=10, planner_cfg=None):
        from planning.dynamics import SingleIntegrator

        self.drone = drone          # an irobot CrazyflieController (live current_x/y/z)
        self.dt = dt
        self.z_hold = z_hold
        self.horizon = horizon
        self.planner_cfg = planner_cfg or {'w_phi': 20.0, 'w_dist': 5.0, 'w_obs': 5.0,
                                           'alpha': 0.90, 'max_iters': 60, 'lr': 0.02}
        self.dynamics = SingleIntegrator(dt=dt, u_max=u_max, q_std=q_std)

    def _belief(self, inflate_cov=0.02):
        import torch
        if not self.drone.state_ready:
            raise RuntimeError('_belief called before Lighthouse state is ready')
        mean = torch.tensor([self.drone.current_x, self.drone.current_y], dtype=torch.float32)
        cov = torch.eye(2, dtype=torch.float32) * inflate_cov
        return mean, cov

    def execute_mpc(self, env, spec=None, *, max_steps=200, goal_tol=0.25):
        """Closed-loop receding-horizon flight. Requires the drone already hovering."""
        import torch

        from cfstl.planner_ext import WaypointPlanner

        planner = WaypointPlanner(self.dynamics, env, self.horizon, config=self.planner_cfg)
        goal_center = torch.tensor([sum(env.goal['x']) / 2.0, sum(env.goal['y']) / 2.0])
        prev_u = None

        for step in range(max_steps):
            mean, cov = self._belief()
            dist = torch.norm(mean - goal_center).item()
            print(f'MPC {step:03d} | pos=[{mean[0]:.2f}, {mean[1]:.2f}] | dist={dist:.3f}')
            if dist < goal_tol:
                print(f'Goal reached at step {step}')
                break

            init_guess = None
            if prev_u is not None:
                init_guess = torch.cat([prev_u[1:], prev_u[-1:]], dim=0)

            result = planner.plan_waypoints(mean, cov, init_guess=init_guess, spec=spec,
                                            verbose=False)
            u = result['u_trace'][0]
            self.drone.send_velocity_setpoint(float(u[0]), float(u[1]), 0.0, self.z_hold)
            time.sleep(self.dt)
            prev_u = result['u_trace'].detach().squeeze(0)

        self._stop()

    def _stop(self, duration=1.0):
        for _ in range(int(duration / 0.05)):
            self.drone.send_velocity_setpoint(0.0, 0.0, 0.0, self.z_hold)
            time.sleep(0.05)
