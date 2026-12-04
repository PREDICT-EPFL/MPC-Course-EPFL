"""Kinematic truck with n centre-axle trailers, written per metre travelled by the truck.

Full state xfull = (px, x), with the state x = (py, theta, phi_1, ..., phi_n) that the filters
use: position and heading of the last trailer's axle, and the hitch angles phi_i = heading of body i-1 - heading of trailer i (body 0 is the
truck). Input u = tan(delta) / L0, the curvature of the truck's rear axle path. d = +1
driving forward, -1 reversing. Differentiating with respect to distance instead of time
removes the speed from the model: the driver chooses the speed, the geometry of the motion
depends only on the steering.

The first hitch sits M behind the truck's rear axle (M = 0 is the on-axle hitch of the
textbooks); each further trailer hitches at the rear end of the box in front of it.
The model is written once with scaly: the simulator calls its compiled functions with numpy
arrays, and the filters call them with scaly expressions (with every input an expression:
wrap constants in `sc.const`).
"""

import functools
from collections.abc import Iterable
from dataclasses import dataclass
from typing import overload

import numpy as np
import scaly as sc
from scipy.linalg import expm
from scipy.optimize import brentq


@dataclass(frozen=True)
class Trailer:
    L: float = 4.5  # hitch to axle (m)
    front: float = 3.0  # box ahead of the axle (the drawbar covers the rest of L)
    rear: float = 3.0  # box behind the axle; the next trailer hitches at its end


@dataclass(frozen=True)
class Truck:
    L0: float = 5.5  # truck wheelbase (m)
    M: float = 1.5  # hitch behind the truck's rear axle (m)
    delta_max: float = np.deg2rad(35.0)  # steering limit
    phi_max: float = np.deg2rad(60.0)  # articulation limit of every hitch: reaching it is a jackknife crash
    width: float = 2.5
    truck_front: float = 1.4  # body ahead of the front axle
    truck_rear: float = 1.5  # body behind the rear axle (ends at the hitch)
    trailers: tuple[Trailer, ...] = (Trailer(),)

    @property
    def u_max(self) -> float:
        return float(np.tan(self.delta_max) / self.L0)

    @property
    def hitches(self) -> list[float]:
        """Distance from each body's axle back to the hitch of the trailer behind it."""
        return [self.M] + [t.rear for t in self.trailers[:-1]]


@dataclass(frozen=True)
class _Model:
    f: sc.Function
    rk4: sc.Function
    poses: sc.Function
    corners: sc.Function


@functools.cache
def _model(p: Truck) -> _Model:
    """The model's scaly functions for one truck, compiled on their first call. The input shapes
    are left open, so that each applies to one state or to a batch of states (one per column)."""

    @sc.function(sc.arg("xfull"), sc.arg("u"), sc.arg("d"))
    def f(xfull: sc.Expr, u: sc.Expr, d: sc.Expr) -> sc.Expr:
        v, w = d, d * u  # axle speed and yaw rate of the body in front, per unit truck speed
        dphi = []
        for i, (t, M) in enumerate(zip(p.trailers, p.hitches)):
            phi = xfull[3 + i]
            v, w_next = v * phi.cos() + M * w * phi.sin(), (v * phi.sin() - M * w * phi.cos()) / t.L
            dphi.append(w - w_next)
            w = w_next
        return sc.stack([v * xfull[2].cos(), v * xfull[2].sin(), w, *dphi])

    @sc.function(sc.arg("xfull"), sc.arg("u"), sc.arg("d"), sc.arg("h"))
    def rk4(xfull: sc.Expr, u: sc.Expr, d: sc.Expr, h: sc.Expr) -> sc.Expr:
        k1 = f(xfull, u, d)
        k2 = f(xfull + h / 2 * k1, u, d)
        k3 = f(xfull + h / 2 * k2, u, d)
        k4 = f(xfull + h * k3, u, d)
        return xfull + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)

    def body_poses(xfull: sc.Expr) -> list[tuple[sc.Expr, sc.Expr, sc.Expr]]:
        px, py, th = xfull[0], xfull[1], xfull[2]
        out = [(px, py, th)]
        for i in reversed(range(len(p.trailers))):
            th_front = th + xfull[3 + i]
            L, M = p.trailers[i].L, p.hitches[i]
            px, py, th = px + L * th.cos() + M * th_front.cos(), py + L * th.sin() + M * th_front.sin(), th_front
            out.append((px, py, th))
        return out[::-1]

    @sc.function(sc.arg("xfull"))
    def poses(xfull: sc.Expr) -> sc.Expr:
        return sc.stack([sc.stack(pose) for pose in body_poses(xfull)])

    @sc.function(sc.arg("xfull"))
    def corners(xfull: sc.Expr) -> sc.Expr:
        extents = [(p.L0 + p.truck_front, -p.truck_rear)] + [(t.front, -t.rear) for t in p.trailers]
        pts = []
        for (px, py, th), (front, rear) in zip(body_poses(xfull), extents):
            c, s = th.cos(), th.sin()
            for a, b in ((front, 1.0), (front, -1.0), (rear, -1.0), (rear, 1.0)):
                b *= p.width / 2
                pts.append(sc.stack([px + a * c - b * s, py + a * s + b * c]))
        return sc.stack(pts)

    return _Model(f=f, rk4=rk4, poses=poses, corners=corners)


@functools.cache
def _steps(p: Truck, n: int) -> sc.Function:
    """n RK4 steps at constant curvature, compiled as one function."""
    rk4 = _model(p).rk4

    @sc.function(sc.arg("xfull"), sc.arg("u"), sc.arg("d"), sc.arg("h"))
    def steps(xfull: sc.Expr, u: sc.Expr, d: sc.Expr, h: sc.Expr) -> sc.Expr:
        for _ in range(n):
            xfull = rk4(xfull, u, d, h)
        return xfull

    return steps


@overload
def f(xfull: sc.Expr, u: sc.Expr, d: sc.Expr, p: Truck) -> sc.Expr: ...


@overload
def f(xfull: np.ndarray, u: float | np.ndarray, d: int, p: Truck) -> np.ndarray: ...


def f(xfull: sc.Expr | np.ndarray, u: sc.Expr | float | np.ndarray, d: sc.Expr | int, p: Truck) -> sc.Expr | np.ndarray:
    """dx/ds, s = distance travelled by the truck's rear axle."""
    return _model(p).f(xfull, u, d)


@overload
def rk4(xfull: sc.Expr, u: sc.Expr, d: sc.Expr, h: sc.Expr, p: Truck) -> sc.Expr: ...


@overload
def rk4(xfull: np.ndarray, u: float | np.ndarray, d: int, h: float, p: Truck) -> np.ndarray: ...


def rk4(
    xfull: sc.Expr | np.ndarray,
    u: sc.Expr | float | np.ndarray,
    d: sc.Expr | int,
    h: sc.Expr | float,
    p: Truck,
) -> sc.Expr | np.ndarray:
    """One RK4 step of length h (m)."""
    return _model(p).rk4(xfull, u, d, h)


def advance(
    xfull: np.ndarray, u: float | np.ndarray, d: int, dist: float, p: Truck, max_step: float = 0.05
) -> np.ndarray:
    """Integrate the exact kinematics over `dist` metres at constant curvature (numerically)."""
    n = max(1, int(np.ceil(dist / max_step)))
    return _steps(p, n)(xfull, u, d, dist / n)


def rollout(xfull: np.ndarray, us: Iterable[float], d: int, ds: float, p: Truck) -> np.ndarray:
    """States after each step of length ds, starting with xfull itself."""
    out = [np.asarray(xfull, float)]
    for k in us:
        out.append(advance(out[-1], k, d, ds, p))
    return np.array(out)


@overload
def poses(xfull: sc.Expr, p: Truck) -> sc.Expr: ...


@overload
def poses(xfull: np.ndarray, p: Truck) -> np.ndarray: ...


def poses(xfull: sc.Expr | np.ndarray, p: Truck) -> sc.Expr | np.ndarray:
    """Axle position and heading (px, py, theta) of every body, one per row: the truck (rear
    axle) first, then the trailers."""
    return _model(p).poses(xfull)


@overload
def corners(xfull: sc.Expr, p: Truck) -> sc.Expr: ...


@overload
def corners(xfull: np.ndarray, p: Truck) -> np.ndarray: ...


def corners(xfull: sc.Expr | np.ndarray, p: Truck) -> sc.Expr | np.ndarray:
    """The 4 corners (px, py) of every body, one per row, truck first: front-left, front-right,
    rear-right, rear-left."""
    return _model(p).corners(xfull)


def jackknife_angle(p: Truck) -> float:
    """Largest first hitch angle from which full steering still reduces it while reversing.
    Beyond it, phi_1 grows whatever the steering does (the trailers behind do not affect
    phi_1). pi/2 if full steering recovers every angle below pi/2."""
    # TODO: the steady-state hitch angle at full lock, u = u_max (a root for brentq)
    raise NotImplementedError('TODO: the steady-state hitch angle at full lock, u = u_max (a root for brentq)')


def discrete_linear_model(p: Truck, d: int, ds: float) -> tuple[np.ndarray, np.ndarray]:
    """(A, B) of x_{k+1} = A x_k + B u_k for steps of ds metres, x = (y, theta, phi_1, ..., phi_n).

    The model is linearized around straight driving along +x, then discretized exactly for an
    input u held constant over each step.
    """
    nx = 2 + len(p.trailers)

    @sc.function(sc.arg("x", nx), sc.arg("u", 1))
    def dx(x: sc.Expr, u: sc.Expr) -> sc.Expr:
        return f(sc.concat([np.zeros(1), x]), u[0], sc.const(float(d)), p)[1:]

    Ac, Bc = sc.jacobian(dx, wrt="x")(np.zeros(nx), np.zeros(1)), sc.jacobian(dx, wrt="u")(np.zeros(nx), np.zeros(1))
    E = expm(np.block([[Ac, Bc], [np.zeros((1, nx + 1))]]) * ds)
    return E[:nx, :nx], E[:nx, nx:]


def linear_corners(p: Truck) -> tuple[np.ndarray, np.ndarray]:
    """(C, c0) such that the lateral position of each body corner is approximately C x + c0,
    linearized around straight driving along +x. One row per corner, in the order of `corners`."""
    nx = 2 + len(p.trailers)

    @sc.function(sc.arg("x", nx))
    def ys(x: sc.Expr) -> sc.Expr:
        return corners(sc.concat([np.zeros(1), x]), p)[:, 1]

    return sc.jacobian(ys, wrt="x")(np.zeros(nx)), ys(np.zeros(nx))


def linearization_error(
    p: Truck, d: int, ds: float, angle_lim: float, n: int = 21
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """What `discrete_linear_model` and `linear_corners` neglect over |theta|, |phi_i| <= angle_lim and |u| <= u_max, sampled
    on n points per axis (y enters the exact and the linear model in the same way).

    Returns w_max, the largest per-step state error |x+ - A x - B u| of each component,
    and (r_lo, r_hi), the range of each corner's error y_corner - (C x + c0).
    """
    (A, B), (C, c0) = discrete_linear_model(p, d, ds), linear_corners(p)
    # TODO: sample the angles and u on the grid, compare one exact step (advance) and the corners with the linear model
    raise NotImplementedError('TODO: sample the angles and u on the grid, compare one exact step (advance) and the corners with the linear model')
