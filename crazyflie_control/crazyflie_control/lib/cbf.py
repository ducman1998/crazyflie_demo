"""Reusable planar velocity CBF filter for swarm obstacle avoidance."""

import math

import cvxpy as cp
import numpy as np
from numpy.typing import ArrayLike


D_OBS = 0.5
ALPHA = 0.25
MAX_SPEED = 0.25


class VelocityCBFFilter:
    """Project a nominal XY velocity through the existing distance CBF.

    One instance can serve a swarm sequentially. The parameterized QP is reused
    while the obstacle count stays the same; every supplied obstacle is included.
    """

    def __init__(
        self, d_obs: float = D_OBS, alpha: float = ALPHA, max_speed: float = MAX_SPEED,
    ) -> None:
        if not all(math.isfinite(v) and v > 0 for v in (d_obs, alpha, max_speed)):
            raise ValueError('CBF distance, alpha, and max_speed must be finite and positive')
        self.d_obs, self.alpha, self.max_speed = d_obs, alpha, max_speed
        self.obstacle_count = 0  # QP dimensions; rebuild only when this changes
        self.problem: cp.Problem | None = None

    def compute(
        self, current_pos: ArrayLike, desired_velocity: ArrayLike, obstacles: ArrayLike,
    ) -> np.ndarray:
        position = np.asarray(current_pos, dtype=float).reshape(-1)[:2]
        desired = np.asarray(desired_velocity, dtype=float).reshape(2)
        points = np.asarray(obstacles, dtype=float).reshape(-1, 2)
        if not all(np.isfinite(v).all() for v in (position, desired, points)):
            raise ValueError('Non-finite CBF input')
        if not len(points):
            return self._limit_speed(desired)
        relative = position - points
        distance = np.linalg.norm(relative, axis=1)
        if np.any(distance < 1e-6):
            return np.zeros(2)  # Coincident points have no defined outward normal.
        if len(points) != self.obstacle_count:
            self.obstacle_count = len(points)
            self.velocity = cp.Variable(2)
            self.desired = cp.Parameter(2)
            self.gradients = cp.Parameter((len(points), 2))
            self.bounds = cp.Parameter(len(points))
            self.problem = cp.Problem(
                cp.Minimize(cp.sum_squares(self.velocity - self.desired)),
                [cp.norm(self.velocity, 2) <= self.max_speed,
                 self.gradients @ self.velocity >= self.bounds])
        self.desired.value = desired
        self.gradients.value = relative / distance[:, None]
        self.bounds.value = -self.alpha * (distance - self.d_obs)
        for solver in (cp.CLARABEL, cp.ECOS, cp.SCS):
            try:
                self.problem.solve(solver=solver, warm_start=True, verbose=False)
            except (cp.error.SolverError, AttributeError):
                continue
            if self.problem.status in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE):
                result = np.asarray(self.velocity.value, dtype=float).reshape(2)
                if np.isfinite(result).all():
                    return self._limit_speed(result)
            break
        return np.zeros(2)  # Never reuse the previous drone's solution on failure.

    def _limit_speed(self, velocity: np.ndarray) -> np.ndarray:
        return velocity * min(1.0, self.max_speed / max(np.linalg.norm(velocity), 1e-12))
