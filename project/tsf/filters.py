"""Predictive safety filters on the steering, one per driving direction.

Every ds metres travelled, the filters solve

    min  (u_0 - u_D)^2 + EPS * sum_k u_k^2
    s.t. model over N steps of ds metres, body corners inside the corridor,
         hitch limit, |u_k| <= u_max, x_N in Xf

and apply u_0. The linear filter uses the model linearized around straight driving and
its maximal invariant terminal set under an LQR law. The tube filter is the linear filter made
robust to the linearization error, tube MPC: see `tube_setup`. The nonlinear
filter uses the exact kinematics and corner positions, with a robust terminal set that accounts
for the linearization error under the terminal law, checked numerically by
`invariance_violation`.

The corridor is symmetric under a half turn, so a truck heading roughly along -x is
handled in coordinates rotated by pi: x = (s py, theta - theta_a, phi_1, ..., phi_n),
s = cos(theta_a).
"""

import time
from dataclasses import dataclass
from typing import Protocol, cast

import cvxpy as cp
import numpy as np
import scaly as sc
from mpt4py import Polyhedron
from scipy.linalg import solve_discrete_are
from scipy.optimize import linprog

from tsf.model import Truck, advance, corners, discrete_linear_model, linear_corners, linearization_error, rk4
from tsf.sets import lp_max, max_invariant_set, max_robust_invariant_set, robust_error_set, tighten

EPS = 1e-3  # small weight on the rest of the plan, so that the displayed plan is unique
LIN_LIM = np.deg2rad(30.0)  # |theta|, |phi| bounds that keep the linear model meaningful
PHI_LIM = np.deg2rad(55.0)  # hitch bound of the nonlinear filter (the hitch's limit is 60 deg)


@dataclass
class Tuning:
    N: int  # horizon, in grid steps of ds
    Q: np.ndarray  # (nx, nx) state weight of this filter's LQR: the terminal law, or the tube's error feedback
    R: np.ndarray  # (1, 1) input weight of the same LQR
    angle_lim: float | None = None  # |theta|, |phi_i| bound (rad) over which W is sampled (tube and nonlinear)


def default_tuning(kind: str, p: Truck) -> Tuning:
    """The tuning of the filter `kind` ("linear", "tube" or "nonlinear") for the truck p, in
    x = (y, theta, phi_1, ..., phi_n). The filters, the scripts and the tests use it unless they
    are given another."""
    # TODO: horizon N, LQR weights Q (3 x 3) and R (1 x 1), and angle_lim (tube and nonlinear filters) of each filter
    raise NotImplementedError('TODO: horizon N, LQR weights Q (3 x 3) and R (1 x 1), and angle_lim (tube and nonlinear filters) of each filter')


@dataclass
class Plan:
    ok: bool
    u: np.ndarray | None  # (N,) curvature plan, u[0] is applied; None when a QP fails
    status: str
    solve_time: float  # s
    nominal: np.ndarray | None = None  # tube filter: (N + 1, 1 + nx) nominal states z_k as xfull, p_x of the plan
    spread: np.ndarray | None = None  # tube filter: (nx,) largest |e_i| over E, how far x can be from z


class SafetyFilter(Protocol):
    def reset(self) -> None: ...

    def solve(self, xfull: np.ndarray, u_D: float) -> Plan: ...


@dataclass
class LinearSetup:
    A: np.ndarray
    B: np.ndarray
    K: np.ndarray  # LQR gain, u = K x
    X: Polyhedron  # state constraints of the linear model
    Xf: Polyhedron  # terminal set


def linear_setup(
    p: Truck, width: float, d: int, ds: float, margin: float = 0.1, tuning: Tuning | None = None
) -> LinearSetup:
    """Linear model, constraints and terminal set in aligned coordinates x = (y, theta, phi_1, ..., phi_n)."""
    tuning = default_tuning("linear", p) if tuning is None else tuning
    (A, B), (C, c0) = discrete_linear_model(p, d, ds), linear_corners(p)
    # TODO: X: linear corner rows within width / 2 - margin, and |theta|, |phi_i| <= LIN_LIM
    raise NotImplementedError('TODO: X: linear corner rows within width / 2 - margin, and |theta|, |phi_i| <= LIN_LIM')
    K = lqr(A, B, tuning.Q, tuning.R)
    # TODO: Xf: maximal invariant set of A + B K in X and |K x| <= u_max
    raise NotImplementedError('TODO: Xf: maximal invariant set of A + B K in X and |K x| <= u_max')


def lqr(A: np.ndarray, B: np.ndarray, Q: np.ndarray, R: np.ndarray) -> np.ndarray:
    """LQR gain, u = K x."""
    P = solve_discrete_are(A, B, Q, R)
    return -np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A)


@dataclass
class TubeSetup:
    A: np.ndarray
    B: np.ndarray
    K: np.ndarray  # LQR gain of the terminal law, the one of the linear filter
    K_e: np.ndarray  # LQR gain of the ancillary law u = v + K_e (x - z)
    W: Polyhedron  # per-step linearization error
    E: Polyhedron  # robust invariant set of the error e = x - z
    X_tilde: Polyhedron  # tightened state constraints
    u_tilde: float  # tightened input bound
    Xf_tilde: Polyhedron  # terminal set of the nominal system


def robust_constraints(
    p: Truck, width: float, d: int, ds: float, margin: float, angle_lim: float
) -> tuple[np.ndarray, np.ndarray, Polyhedron, Polyhedron]:
    """Linear model, state constraints X and disturbance W for the exact kinematics.

    The exact kinematics are x+ = A x + B u + w, where w is what the linear model neglects.
    Over |theta|, |phi_i| <= angle_lim and |u| <= u_max, w lies in a box, and on the plane
    where the truck heading theta + sum(phi_i) has no error (it is exactly linear in u).
    The corner rows of X are tightened by the corner errors, so that the linear corner
    positions of any state in X keep the true ones inside the corridor.
    """
    (A, B), (C, c0) = discrete_linear_model(p, d, ds), linear_corners(p)
    nx = len(A)
    w_max, r_lo, r_hi = linearization_error(p, d, ds, angle_lim)
    heading = np.r_[0.0, np.ones(nx - 1)]
    W = Polyhedron.from_Hrep(np.vstack([np.eye(nx), -np.eye(nx), heading, -heading]), np.r_[w_max, w_max, 0.0, 0.0])
    half, angles = width / 2 - margin, np.eye(nx)[1:]
    H = np.vstack([C, -C, angles, -angles])
    X = Polyhedron.from_Hrep(H, np.concatenate([half - c0 - r_hi, half + c0 + r_lo, np.full(2 * (nx - 1), angle_lim)]))
    X.minHrep()
    return A, B, X, W


def nonlinear_setup(
    p: Truck, width: float, d: int, ds: float, margin: float = 0.1, tuning: Tuning | None = None
) -> LinearSetup:
    """Robust terminal set under u = K x, using the sampled error bound W.

    X bounds the angles and true corners; intersecting with |K x| <= u_max keeps the
    terminal law inside the domain of W. Robust invariance then covers the exact successor
    whenever the error is in W. Unlike a scaled linear invariant set, it reserves room for W.
    """
    tuning = default_tuning("nonlinear", p) if tuning is None else tuning
    A, B, X, W = robust_constraints(p, width, d, ds, margin, cast(float, tuning.angle_lim))
    K = lqr(A, B, tuning.Q, tuning.R)
    # TODO: Xf: maximal robust invariant set of A + B K in X and |K x| <= u_max, errors in W
    raise NotImplementedError('TODO: Xf: maximal robust invariant set of A + B K in X and |K x| <= u_max, errors in W')


def invariance_violation(
    Xf: Polyhedron, K: np.ndarray, p: Truck, d: int, ds: float, width: float, margin: float = 0.1
) -> float:
    """Largest exact successor-facet or true-corner violation over Xf, in aligned coordinates.

    Maximize each constraint with IPOPT from its linearized objective's LP maximizer and two
    random convex combinations of these maximizers. The terminal law is u = K x, without
    clipping: Xf must enforce its input bound. This non-convex, multi-start check is numerical
    evidence of invariance, not a certified global upper bound.
    """
    half = width / 2 - margin

    @sc.function(sc.arg("x", Xf.dim))
    def violations(x: sc.Expr) -> sc.Expr:
        xfull = sc.concat([np.zeros(1), x])
        successor = rk4(xfull, K[0] @ x, sc.const(float(d)), sc.const(ds), p)[1:]
        ys = corners(xfull, p)[:, 1]
        return sc.concat([Xf.A @ successor - Xf.b, ys - half, -ys - half])

    rows = sc.jacobian(violations, wrt="x")(np.zeros(Xf.dim))
    starts = []
    for row in rows:
        res = linprog(-row, A_ub=Xf.A, b_ub=Xf.b, bounds=(None, None), method="highs")
        if not res.success:
            raise ValueError(f"terminal-set LP failed: {res.message}")
        starts.append(res.x)
    random_starts = np.random.default_rng(0).dirichlet(np.ones(len(starts)), size=2) @ np.array(starts)

    @sc.problem(vars=sc.arg("x", Xf.dim), params=sc.arg("weights", len(rows)))
    def invariance(x: sc.Expr, weights: sc.Expr) -> sc.ProblemSpec[sc.Expr]:
        return sc.ProblemSpec(minimize=-sc.dot(weights, violations(x)), ineq=(sc.bounded(Xf.A @ x, hi=Xf.b),))

    opts = {"print_level": 0, "sb": "yes", "tol": 1e-9, "bound_relax_factor": 0.0}
    solver = sc.solver(invariance, "ipopt", options=opts)
    worst = -np.inf
    for i, start in enumerate(starts):
        weight = np.zeros(len(starts))
        weight[i] = 1.0
        for x0 in (start, *random_starts):
            x, *_ = solver(weight, x0=x0)
            stats = solver.stats()
            if not stats.to_solver_status().ok:
                raise RuntimeError(f"terminal-set check failed: {stats.status.name}")
            worst = max(worst, float(violations(x)[i]))
    return worst


def tube_setup(
    p: Truck, width: float, d: int, ds: float, margin: float = 0.1, tuning: Tuning | None = None
) -> TubeSetup:
    """Tube MPC ingredients with the linearization error as the disturbance. The
    tuning's weights are those of the ancillary law; the terminal law is the linear filter's."""
    tuning = default_tuning("tube", p) if tuning is None else tuning
    angle_lim = cast(float, tuning.angle_lim)
    A, B, X, W = robust_constraints(p, width, d, ds, margin, angle_lim)
    terminal = default_tuning("linear", p)
    K, K_e = lqr(A, B, terminal.Q, terminal.R), lqr(A, B, tuning.Q, tuning.R)
    # TODO: E (robust_error_set of A + B K_e in the directions of X and of +-K_e), X_tilde = X - E, u_tilde = u_max - max over e in E of |K_e e|, and Xf_tilde: maximal invariant set of A + B K in X_tilde and |K z| <= u_tilde
    raise NotImplementedError('TODO: E (robust_error_set of A + B K_e in the directions of X and of +-K_e), X_tilde = X - E, u_tilde = u_max - max over e in E of |K_e e|, and Xf_tilde: maximal invariant set of A + B K in X_tilde and |K z| <= u_tilde')


def align(theta: float) -> tuple[float, float]:
    """Heading theta_a in {..., -pi, 0, pi, ...} closest to theta, and s = cos(theta_a)."""
    k = np.round(theta / np.pi)
    return k * np.pi, 1.0 - 2.0 * (k % 2)


def aligned(xfull: np.ndarray, theta_a: float, s: float) -> np.ndarray:
    """State xfull in the coordinates of the linear model, x = (s py, theta - theta_a, phi_1, ..., phi_n)."""
    return np.r_[s * xfull[1], xfull[2] - theta_a, xfull[3:]]


class LinearFilter:
    def __init__(
        self, p: Truck, width: float, d: int, ds: float = 0.25, margin: float = 0.1, tuning: Tuning | None = None
    ) -> None:
        tuning = default_tuning("linear", p) if tuning is None else tuning
        N = tuning.N
        self.p, self.d, self.ds, self.N = p, d, ds, N
        self.lin = lin = linear_setup(p, width, d, ds, margin, tuning)
        nx, km = len(lin.A), p.u_max
        X, U = cp.Variable((N + 1, nx), name="x"), cp.Variable((N, 1), name="u")
        x0, u_D = cp.Parameter(nx, name="x0"), cp.Parameter(name="u_D")
        # TODO: constraints: x_0, the linear dynamics, x_k in X (k >= 1), x_N in Xf, |u_k| <= u_max
        raise NotImplementedError('TODO: constraints: x_0, the linear dynamics, x_k in X (k >= 1), x_N in Xf, |u_k| <= u_max')
        # TODO: cost: (u_0 - u_D)^2 + EPS * sum_k u_k^2
        raise NotImplementedError('TODO: cost: (u_0 - u_D)^2 + EPS * sum_k u_k^2')
        self.U, self.x0, self.u_D = U, x0, u_D
        self.problem = cp.Problem(cp.Minimize(cost), constraints)

    def reset(self) -> None:
        pass

    def solve(self, xfull: np.ndarray, u_D: float) -> Plan:
        t0 = time.perf_counter()
        self.x0.value, self.u_D.value = aligned(xfull, *align(xfull[2])), u_D
        self.problem.solve(solver=cp.PIQP)
        ok = self.problem.status == cp.OPTIMAL
        u = cast(np.ndarray, self.U.value)[:, 0] if ok else None
        return Plan(ok, u, self.problem.status, time.perf_counter() - t0)


class TubeFilter:
    """Mayne's tube MPC: the nominal z_0 is a decision variable with
    x_0 - z_0 in E, and the applied input is u_0 = v_0 + K_e (x_0 - z_0)."""

    def __init__(
        self,
        p: Truck,
        width: float,
        d: int,
        ds: float = 0.25,
        margin: float = 0.1,
        tuning: Tuning | None = None,
    ) -> None:
        tuning = default_tuning("tube", p) if tuning is None else tuning
        N = tuning.N
        self.p, self.d, self.ds, self.N = p, d, ds, N
        self.tube = tube = tube_setup(p, width, d, ds, margin, tuning)
        nx = len(tube.A)
        Z, V = cp.Variable((N + 1, nx), name="z"), cp.Variable((N, 1), name="v")
        x0, u_D = cp.Parameter(nx, name="x0"), cp.Parameter(name="u_D")
        # TODO: tube MPC: x_0 - z_0 in E, z_k in X_tilde, z_N in Xf_tilde, |v_k| <= u_tilde, applied input u_0 = v_0 + K_e (x_0 - z_0)
        raise NotImplementedError('TODO: tube MPC: x_0 - z_0 in E, z_k in X_tilde, z_N in Xf_tilde, |v_k| <= u_tilde, applied input u_0 = v_0 + K_e (x_0 - z_0)')
        self.Z, self.V, self.x0, self.u_D = Z, V, x0, u_D
        self.problem = cp.Problem(cp.Minimize(cost), constraints)
        self.spread = np.array([lp_max(e, tube.E.A, tube.E.b) for e in np.eye(nx)])  # E is symmetric

    def reset(self) -> None:
        pass

    def solve(self, xfull: np.ndarray, u_D: float) -> Plan:
        """The plan is the ancillary law run on the exact kinematics, so that applying it
        open loop (as the backup does) reproduces the closed loop."""
        t0 = time.perf_counter()
        theta_a, s = align(xfull[2])
        self.x0.value, self.u_D.value = aligned(xfull, theta_a, s), u_D
        self.problem.solve(solver=cp.PIQP)
        if self.problem.status != cp.OPTIMAL:
            return Plan(False, None, self.problem.status, time.perf_counter() - t0)
        Z, V = cast(np.ndarray, self.Z.value), cast(np.ndarray, self.V.value)[:, 0]
        xs, u = [np.asarray(xfull, float)], np.zeros(self.N)
        for k in range(self.N):
            u[k] = V[k] + self.tube.K_e[0] @ (aligned(xs[-1], theta_a, s) - Z[k])
            xs.append(advance(xs[-1], u[k], self.d, self.ds, self.p))
        nominal = np.column_stack([np.array(xs)[:, 0], s * Z[:, 0], Z[:, 1] + theta_a, Z[:, 2:]])
        return Plan(True, u, self.problem.status, time.perf_counter() - t0, nominal, self.spread)


class NonlinearFilter:
    def __init__(
        self, p: Truck, width: float, d: int, ds: float = 0.25, margin: float = 0.1, tuning: Tuning | None = None
    ) -> None:
        tuning = default_tuning("nonlinear", p) if tuning is None else tuning
        N = tuning.N
        self.p, self.d, self.ds, self.N = p, d, ds, N
        self.terminal = terminal = nonlinear_setup(p, width, d, ds, margin, tuning)
        Xf, self.K = terminal.Xf, terminal.K
        half, nx, km = width / 2 - margin, len(terminal.A), p.u_max
        phi_bounds = np.tile([np.inf, np.inf] + [PHI_LIM] * len(p.trailers), (N + 1, 1))
        phi_bounds[0] = np.inf  # x_0 is fixed by the equality constraint

        @sc.function(sc.arg("x", nx), sc.arg("u", ()))
        def step(x: sc.Expr, u: sc.Expr) -> sc.Expr:
            """One RK4 step of the exact kinematics in aligned coordinates."""
            return rk4(sc.concat([np.zeros(1), x]), u, sc.const(float(d)), sc.const(ds), p)[1:]

        @sc.function(sc.arg("x", nx))
        def walls(x: sc.Expr) -> sc.Expr:
            """Lateral positions of the body corners."""
            return corners(sc.concat([np.zeros(1), x]), p)[:, 1]

        @sc.problem(
            vars=sc.group(sc.arg("X", (N + 1, nx)), sc.arg("U", N)),
            params=sc.group(sc.arg("x0", nx), sc.arg("u_D", ()), sc.arg("theta_a", ()), sc.arg("s", ())),
        )
        def psf(
            variables: tuple[sc.Expr, sc.Expr], params: tuple[sc.Expr, sc.Expr, sc.Expr, sc.Expr]
        ) -> sc.ProblemSpec[tuple[sc.Expr, sc.Expr]]:
            (X, U), (x0, u_D, theta_a, s) = variables, params
            xN = sc.concat([s * X[N, :1], X[N, 1:2] - theta_a, X[N, 2:]])  # x_N in the coordinates of Xf
            # TODO: eq: x_0 and the exact dynamics (step); ineq: corners within the walls (walls), xN in Xf
            raise NotImplementedError('TODO: eq: x_0 and the exact dynamics (step); ineq: corners within the walls (walls), xN in Xf')
            # TODO: cost: (u_0 - u_D)^2 + EPS * sum_k u_k^2
            raise NotImplementedError('TODO: cost: (u_0 - u_D)^2 + EPS * sum_k u_k^2')
            lb, ub = (sc.const(-phi_bounds), sc.const(-km)), (sc.const(phi_bounds), sc.const(km))
            return sc.ProblemSpec(minimize=cost, eq=tuple(eq), ineq=tuple(ineq), lb=lb, ub=ub)

        self.solver = sc.solver(psf, "ipopt", options={"print_level": 0, "sb": "yes", "max_iter": 200})
        self.solver.function.compile()  # here rather than in the first solve
        self.reset()

    def reset(self) -> None:
        # (X (N+1, nx), U (N,)) of the last solve, in world coordinates
        self.guess: tuple[np.ndarray, np.ndarray] | None = None

    def _lqr_guess(self, xfull: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Exact kinematics under the LQR law: a stable guess, unlike open-loop reversing."""
        Xfull, U = [np.asarray(xfull, float)], []
        for _ in range(self.N):
            x = aligned(Xfull[-1], *align(Xfull[-1][2]))
            U.append(float(np.clip(self.K @ x, -self.p.u_max, self.p.u_max)[0]))
            Xfull.append(advance(Xfull[-1], U[-1], self.d, self.ds, self.p))
        return np.array(Xfull)[:, 1:], np.array(U)

    def solve(self, xfull: np.ndarray, u_D: float) -> Plan:
        t0 = time.perf_counter()
        if self.guess is None:
            X0, U0 = self._lqr_guess(xfull)
        else:
            X, U = self.guess
            X0, U0 = np.vstack([X[1:], X[-1]]), np.r_[U[1:], U[-1]]
        X0[0] = xfull[1:]
        theta_a, s = align(X0[-1, 1])
        (X, U), *_ = self.solver((xfull[1:], u_D, theta_a, s), x0=(X0, U0))
        stats = self.solver.stats()
        ok = stats.to_solver_status().ok
        self.guess = (X, U) if ok else None
        return Plan(ok, U, stats.status.name, time.perf_counter() - t0)


def make_filters(kind: str, p: Truck, width: float, ds: float = 0.25) -> dict[int, SafetyFilter] | None:
    """{+1: forward filter, -1: reverse filter} with the default tuning, or None for kind == "off"."""
    cls = {"off": None, "linear": LinearFilter, "tube": TubeFilter, "nonlinear": NonlinearFilter}[kind]
    return None if cls is None else {d: cls(p, width, d, ds) for d in (1, -1)}
