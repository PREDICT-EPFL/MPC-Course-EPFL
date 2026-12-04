"""Closed loop: driver -> safety filter -> exact kinematics, in a straight corridor |y| <= width / 2.

The driver commands a steering angle and a speed. The speed follows with bounded
acceleration and stops before changing direction. The filter only touches the steering.

The filters plan on a grid of ds metres of travel, so the loop re-plans exactly when the
truck reaches the next grid point, splitting a time step if needed. The previous plan,
shifted by one step, is then still a candidate, which keeps recursive feasibility exact.
If a solve fails, the loop applies the rest of the previous plan (the backup). If there
is no backup, it brakes, and while stopped it starts again only once the filter finds a
safe plan in the direction the driver asks for.
"""

from typing import cast

import numpy as np

from tsf.filters import Plan, SafetyFilter
from tsf.model import Truck, advance, corners


class ClosedLoop:
    def __init__(
        self, p: Truck, width: float, ds: float = 0.25, a_max: float = 1.5, v_rev: float = 2.0, v_fwd: float = 4.0
    ) -> None:
        self.p, self.width, self.ds = p, width, ds
        self.a_max, self.v_rev, self.v_fwd = a_max, v_rev, v_fwd
        self.filters: dict[int, SafetyFilter] | None = None
        self.reset()

    def reset(self, xfull0: np.ndarray | None = None) -> None:
        """Default: at rest on the corridor axis, all bodies aligned with +x."""
        self.xfull = np.zeros(3 + len(self.p.trailers)) if xfull0 is None else np.array(xfull0, float)
        self.v, self.odometer = 0.0, 0.0
        self.u = self.u_D = 0.0  # applied and driver curvature
        self.crash: str | None = None
        self._clear_plan()

    def set_filters(self, filters: dict[int, SafetyFilter] | None) -> None:
        self.filters = filters
        self._clear_plan()

    def _clear_plan(self) -> None:
        self.dir = 0
        self.to_grid = 0.0  # distance to the next grid point
        self.plan: Plan | None = None  # last successful plan
        self.backup: list[float] = []  # rest of that plan
        self.hold = False  # braking because no safe plan exists
        self.status = "off" if self.filters is None else "idle"
        self.solve_time = 0.0
        self._retry_at = 0.0
        for flt in (self.filters or {}).values():
            flt.reset()

    def step(self, t: float, dt: float, delta_driver: float, v_driver: float) -> None:
        if self.crash:
            self.v = 0.0
            return
        p = self.p
        self.u_D = float(np.tan(np.clip(delta_driver, -p.delta_max, p.delta_max)) / p.L0)
        target = 0.0 if self.hold else float(np.clip(v_driver, -self.v_rev, self.v_fwd))
        if self.v * target < 0:
            target = 0.0
        v_new = self.v + float(np.clip(target - self.v, -self.a_max * dt, self.a_max * dt))
        d = int(np.sign(v_new or self.v))
        dist = 0.5 * (abs(self.v) + abs(v_new)) * dt
        self.v = v_new
        if self.hold and self.v == 0.0 and v_driver != 0.0 and t >= self._retry_at:
            self._retry_at = t + 0.25
            self._replan(int(np.sign(v_driver)))
        if dist <= 0.0:
            return
        if self.filters is None:
            self.u = self.u_D
            self._advance(dist, d)
            return
        if d != self.dir:
            self.dir, self.to_grid, self.backup = d, 0.0, []
            self.filters[d].reset()
        while dist > 1e-12 and not self.crash:
            if self.to_grid <= 1e-12:
                self._replan(d)
            seg = min(dist, self.to_grid)
            self._advance(seg, d)
            dist -= seg
            self.to_grid -= seg

    def _replan(self, d: int) -> bool:
        filters = cast(dict[int, SafetyFilter], self.filters)
        plan = filters[d].solve(self.xfull, self.u_D)
        self.solve_time = plan.solve_time
        self.to_grid = self.ds
        if plan.ok:
            u = cast(np.ndarray, plan.u)
            self.dir, self.plan, self.backup, self.u = d, plan, list(u[1:]), float(u[0])
            self.hold, self.status = False, "ok"
            return True
        # TODO: failed solve: apply the next input of self.backup with status "backup (<solver status>)", or with no backup left, brake (self.hold) with status "no safe plan (<solver status>)"
        raise NotImplementedError('TODO: failed solve: apply the next input of self.backup with status "backup (<solver status>)", or with no backup left, brake (self.hold) with status "no safe plan (<solver status>)"')
        return False

    def _advance(self, dist: float, d: int) -> None:
        self.xfull = advance(self.xfull, self.u, d, dist, self.p)
        self.odometer += dist
        if np.abs(self.xfull[3:]).max() > self.p.phi_max:
            self.crash = "jackknife"
        elif self.wall_margin() < 0:
            self.crash = "wall"

    def wall_margin(self, xfull: np.ndarray | None = None) -> float:
        """Distance from the body corner closest to a wall to that wall (< 0: collision)."""
        return self.width / 2 - np.abs(corners(self.xfull if xfull is None else xfull, self.p)[:, 1]).max()
