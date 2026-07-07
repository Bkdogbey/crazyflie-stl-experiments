"""WaypointPlanner — thin extension of the pdSTL Planner, kept out of the library.

The upstream probabilistic-dstl Planner already supports warm-starting and a custom
spec internally (via _optimize_window), but does not expose them on its public
solve(). Rather than patch the pinned library, we subclass it here and surface the
two entry points this experiment needs. probabilistic-dstl stays pristine.
"""
from __future__ import annotations

import cfstl._bootstrap  # noqa: F401  (ensures planning/ and pdstl/ are importable)

import torch

from planning.planner import Planner, TorchGaussianBelief
from pdstl.base import BeliefTrajectory


class WaypointPlanner(Planner):
    """Planner with offline waypoint-generation entry points."""

    def plan_waypoints(self, x0_mean, x0_cov, *, init_guess=None, spec=None, verbose=True):
        """Single-shot open-loop plan exposing warm-start (init_guess) and a custom spec.

        Returns the same result dict as Planner.solve (mean_trace [1, T+1, dim],
        cov_trace, u_trace, best_p, history).
        """
        best_mean, best_cov, best_u, best_p, history = self._optimize_window(
            x0_mean, x0_cov, verbose=verbose, spec=spec, init_guess=init_guess
        )
        return self._pack_result(
            mean_trace=best_mean,
            cov_trace=best_cov,
            u_trace=best_u,
            p_sat_trace=[best_p],
            loss_trace=history,
            best_p=best_p,
            mode="waypoints",
            stopped_reason="optimized",
        )

    def evaluate_spec(self, x0_mean, x0_cov, control_seq, spec=None):
        """P(sat) for a fixed physical control sequence (no optimisation) — rho_before."""
        u_norm = torch.clamp(control_seq / (self.dyn.u_max + 1e-6), -0.99, 0.99)
        v = 0.5 * torch.log((1 + u_norm) / (1 - u_norm))
        phi = spec if spec is not None else self.env.get_specification(self.T)
        with torch.no_grad():
            mean_trace, cov_trace = self.dyn(v.to(self.device), x0_mean, x0_cov)
            beliefs = [
                TorchGaussianBelief(mean_trace[:, t, :], cov_trace[:, t])
                for t in range(self.T + 1)
            ]
            traj = BeliefTrajectory(beliefs)
            return phi(traj)[0, 0, 0].item()
