"""Ecublens Truck Simulator: an optional game for after the project, not evaluated.

    tsf_play --map yard [--filter nonlinear]

A truck yard with four loading docks. Each job asks to park the trailer at one dock: drive
around the yard and reverse into the dock until the trailer touches its bumpers, at walking
pace. Your safety filter is the driving instructor. Each dock is a dead-end corridor, its
lane, with its own frame: origin at the centre of the bumpers, x axis along the lane out of
the dock. While you reverse with the trailer's axle in a lane, the trailer facing out of the
dock, the loop hands your filter the state in that dock's frame, so that the lane is its
corridor. The instructor engages once the filter finds a plan, and lets go when you drive
forward or leave the lane. It knows the lane's walls and lines, not the parked trailers, the
dock's back wall or the yard's walls.

On top of the corridor's topics (see viz.py), /game carries the job, its state and score, the
tracked dock and whether the instructor is engaged. `/reset` restarts the job, `/game/next`
starts the next one.
"""

from dataclasses import dataclass
from typing import Any, cast

import foxglove
import numpy as np
from foxglove.channels import SceneUpdateChannel
from foxglove.messages import (
    Color,
    CubePrimitive,
    CylinderPrimitive,
    Pose,
    Quaternion,
    SceneEntity,
    SceneUpdate,
    TextPrimitive,
    Timestamp,
    Vector3,
)

from tsf.filters import Plan, SafetyFilter, make_filters
from tsf.model import Truck, corners
from tsf.sim import ClosedLoop
from tsf.viz import ACTIVE, BLACK, PLAN, WALL, Viz, _box, _color, _hitch_color, _line, _pose, _stamp

PARK_SPEED = 0.5  # m/s: touching the bumpers faster is a crash
PROBE_EVERY = 0.25  # s between attempts to engage the instructor
FACING = np.deg2rad(45.0)  # the trailer is lined up with a lane within this angle
WALL_T = 0.5  # thickness of the dock walls (m)
WALL_H = 3.0  # height of the walls (m), as tall as the bodies


@dataclass(frozen=True)
class Box:
    """A rectangular obstacle: centre, heading (deg), length along the heading, width."""

    name: str
    x: float
    y: float
    heading: float
    length: float
    width: float
    height: float = 1.0
    dock: int | None = None  # the index of the dock whose bumpers this is


@dataclass(frozen=True)
class Dock:
    """A dead-end lane: origin at the centre of the bumpers, heading (deg) along the lane, out of the dock."""

    x: float
    y: float
    heading: float
    width: float
    depth: float = 10.0  # walls on both sides of the lane
    approach: float = 20.0  # painted lines beyond the walls


@dataclass(frozen=True)
class Job:
    dock: int  # index in Map.docks
    x: float  # start pose of the trailer's axle, all bodies aligned
    y: float
    heading: float  # deg
    hint: str


@dataclass(frozen=True)
class Map:
    size: tuple[float, float]  # the yard is [0, size[0]] x [0, size[1]]
    docks: tuple[Dock, ...]
    boxes: tuple[Box, ...]  # parked trailers
    jobs: tuple[Job, ...]


YARD = Map(
    size=(130.0, 80.0),
    docks=(
        Dock(40.0, 79.0, -90.0, 11.0),
        Dock(80.0, 79.0, -90.0, 11.0),
        Dock(1.0, 40.0, 0.0, 11.0),
        Dock(100.0, 1.0, 90.0, 7.0, depth=3.0),
    ),
    boxes=tuple(Box("parked trailer", 100.0 + s * 5.5, 4.5, 90.0, 6.0, 2.5, 2.8) for s in (-1, 1)),
    jobs=(
        Job(0, 40.0, 37.0, -90.0, "straight back"),
        Job(1, 90.0, 37.0, -90.0, "offset: an S-manoeuvre"),
        Job(2, 55.0, 15.0, -45.0, "a 45 deg approach"),
        Job(3, 60.0, 35.0, 0.0, "a narrow dock at 90 deg, between parked trailers"),
    ),
)


def _rot(heading: float) -> np.ndarray:
    c, s = np.cos(heading), np.sin(heading)
    return np.array([[c, -s], [s, c]])


def to_dock(xfull: np.ndarray, dock: Dock) -> np.ndarray:
    """State xfull in the dock's frame: (R(-psi) (p - o), theta - psi, phi_1, ..., phi_n)."""
    psi = np.deg2rad(dock.heading)
    p = _rot(psi).T @ (xfull[:2] - [dock.x, dock.y])
    return np.r_[p, (xfull[2] - psi + np.pi) % (2 * np.pi) - np.pi, xfull[3:]]


def dock_box(
    d: Dock, name: str, x: float, y: float, length: float, width: float, height: float, dock: int | None = None
) -> Box:
    """A box whose centre (x, y) is given in the dock's frame."""
    return Box(name, *_in(d, x, y), d.heading, length, width, height, dock)


def _in(d: Dock, x: float, y: float) -> tuple[float, float]:
    """World position of the point (x, y) of the dock's frame."""
    px, py = np.array([d.x, d.y]) + _rot(np.deg2rad(d.heading)) @ [x, y]
    return float(px), float(py)


def walls(yard: Map) -> list[Box]:
    """The yard's walls, then each dock's back wall (with the bumpers) and side walls."""
    X, Y = yard.size
    out = [
        Box("yard wall", X / 2, -0.5, 0.0, X + 2, 1.0, WALL_H),
        Box("yard wall", X / 2, Y + 0.5, 0.0, X + 2, 1.0, WALL_H),
        Box("yard wall", -0.5, Y / 2, 0.0, 1.0, Y, WALL_H),
        Box("yard wall", X + 0.5, Y / 2, 0.0, 1.0, Y, WALL_H),
    ]
    for k, d in enumerate(yard.docks):
        side = d.width / 2 + WALL_T / 2
        out.append(dock_box(d, f"dock {k + 1}'s bumpers", -0.5, 0.0, 1.0, d.width + 2 * WALL_T, 3.0, k))
        out += [dock_box(d, f"dock {k + 1}'s wall", d.depth / 2, s * side, d.depth, WALL_T, WALL_H) for s in (1, -1)]
    return out


def quad(b: Box) -> np.ndarray:
    """The box's 4 corners, (4, 2), in order around it."""
    half = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]) * [b.length / 2, b.width / 2]
    return [b.x, b.y] + half @ _rot(np.deg2rad(b.heading)).T


def gaps(A: np.ndarray, B: np.ndarray) -> np.ndarray:
    """Separation of each rectangle of A (n, 4, 2) from each of B (m, 4, 2), (n, m), along their
    edge normals: negative if and only if they overlap (separating axis theorem)."""

    def normals(P: np.ndarray) -> np.ndarray:
        e = P[:, 1:3] - P[:, :2]
        return np.stack([-e[..., 1], e[..., 0]], -1) / np.linalg.norm(e, axis=-1, keepdims=True)

    axes = np.concatenate(np.broadcast_arrays(normals(A)[:, None], normals(B)[None]), axis=2)  # (n, m, 4, 2)
    pa, pb = np.einsum("nkd,nmad->nmak", A, axes), np.einsum("mkd,nmad->nmak", B, axes)
    return np.maximum(pb.min(-1) - pa.max(-1), pa.min(-1) - pb.max(-1)).max(-1)


class DockFilter:
    """A safety filter for a dock's lane: the filter for its width, fed the state in the dock's frame."""

    def __init__(self, flt: SafetyFilter, dock: Dock) -> None:
        self.flt, self.dock = flt, dock

    def reset(self) -> None:
        self.flt.reset()

    def solve(self, xfull: np.ndarray, u_D: float) -> Plan:
        return self.flt.solve(to_dock(xfull, self.dock), u_D)


class Yard(ClosedLoop):
    """The closed loop in the yard, with the current job, its timer and its score.

    `filters` maps each filter kind to the filters built for each dock width:
    {kind: {width: {+1: forward, -1: reverse}}}; a missing width has no instructor."""

    def __init__(
        self, p: Truck, yard: Map, filters: dict[str, dict[float, dict[int, SafetyFilter]]], job: int = 0
    ) -> None:
        self.yard, self.all_filters, self.kind, self.job = yard, filters, "off", job
        self.boxes = walls(yard) + list(yard.boxes)
        self.quads = np.array([quad(b) for b in self.boxes])
        super().__init__(p, width=0.0)  # the docks have their own widths

    def reset(self, xfull0: np.ndarray | None = None) -> None:
        """Default: the current job's start pose."""
        if xfull0 is None:
            j = self.yard.jobs[self.job]
            xfull0 = np.r_[j.x, j.y, np.deg2rad(j.heading), np.zeros(len(self.p.trailers))]
        self.filters, self.engaged, self.tracked = None, False, None  # tracked: index of the dock
        self.parked: int | None = None
        self.time = self.instructor_m = self._probe_at = 0.0
        self.intervening = False  # whether the last solve changed the steering by more than 1 deg, or failed
        super().reset(xfull0)

    def next_job(self) -> None:
        self.job = (self.job + 1) % len(self.yard.jobs)
        self.reset()

    def use(self, kind: str) -> None:
        self.kind = kind
        self._release()

    def _release(self) -> None:
        if self.engaged:
            self.engaged = False
            self.set_filters(None)

    def _lane_filters(self, k: int) -> dict[int, SafetyFilter] | None:
        return self.all_filters.get(self.kind, {}).get(self.yard.docks[k].width)

    def lane_of(self, xfull: np.ndarray) -> int | None:
        """The dock whose lane holds the trailer's axle, the trailer facing out of the dock."""
        for k, d in enumerate(self.yard.docks):
            px, py, th = to_dock(xfull, d)[:3]
            if 0 <= px <= d.depth + d.approach and abs(py) <= d.width / 2 and abs(th) <= FACING:
                return k
        return None

    def step(self, t: float, dt: float, delta_driver: float, v_driver: float) -> None:
        if self.parked is not None:
            return
        forward = self.v > 0 or (self.v == 0 and v_driver > 0)
        k = self.lane_of(self.xfull)
        if self.engaged and (forward or k != self.tracked):
            self._release()
        self.tracked = k
        flts = None if k is None else self._lane_filters(k)
        if flts and not self.engaged and not forward and min(self.v, v_driver) < 0 and t >= self._probe_at:
            self._probe_at = t + PROBE_EVERY
            dock = self.yard.docks[cast(int, k)]
            u_D = np.tan(np.clip(delta_driver, -self.p.delta_max, self.p.delta_max)) / self.p.L0
            if flts[-1].solve(to_dock(self.xfull, dock), float(u_D)).ok:
                self.engaged = True
                self.set_filters({d: DockFilter(f, dock) for d, f in flts.items()})
        super().step(t, dt, delta_driver, v_driver)
        if (self.time or self.v) and not self.crash and self.parked is None:
            self.time += dt

    def _replan(self, d: int) -> bool:
        ok = super()._replan(d)
        change = np.arctan(self.p.L0 * self.u) - np.arctan(self.p.L0 * self.u_D)
        self.intervening = not ok or abs(change) > np.deg2rad(1)
        return ok

    def _advance(self, dist: float, d: int) -> None:
        if self.parked is not None:
            return
        if self.engaged and (self.intervening or self.hold):
            self.instructor_m += dist
        super()._advance(dist, d)
        if self.crash != "wall":
            return
        hits = np.argwhere(self._gaps(self.xfull) < 0)  # (body, box) pairs
        hit = [self.boxes[i] for i in hits[:, 1]]
        docks = {b.dock for b in hit}
        if len(docks) == 1 and None not in docks and (hits[:, 0] == len(self.p.trailers)).all():  # the last trailer
            if abs(self.v) <= PARK_SPEED:
                self.crash, self.parked, self.v = None, docks.pop(), 0.0
            else:
                self.crash = f"hit {hit[0].name} at {abs(self.v):.1f} m/s"
        else:
            self.crash = f"hit the {hit[0].name}"

    def _gaps(self, xfull: np.ndarray) -> np.ndarray:
        return gaps(corners(xfull, self.p).reshape(-1, 4, 2), self.quads)

    def wall_margin(self, xfull: np.ndarray | None = None) -> float:
        """Smallest separation of the bodies from the obstacles (< 0: collision)."""
        return float(self._gaps(self.xfull if xfull is None else xfull).min())

    def target(self) -> tuple[float, float]:
        """Lateral offset (m) and angle (rad) of the trailer's axle from the job's dock axis."""
        x = to_dock(self.xfull, self.yard.docks[self.yard.jobs[self.job].dock])
        return float(x[1]), float(x[2])

    def state(self) -> str:
        if self.crash:
            return "crashed"
        if self.parked is None:
            return "driving"
        return "parked" if self.parked == self.yard.jobs[self.job].dock else "wrong dock"

    def score(self) -> float:
        """1000 - 2 t[s] - 100 |offset|[m] - 10 |angle|[deg] - 10 instructor[m], at least 0,
        +200 for a clean park; 0 after a crash or at the wrong dock."""
        state = self.state()
        if state in ("crashed", "wrong dock"):
            return 0.0
        offset, angle = self.target()
        s = 1000 - 2 * self.time - 100 * abs(offset) - 10 * abs(np.rad2deg(angle)) - 10 * self.instructor_m
        return float(max(0.0, s) + (200.0 if state == "parked" and self.instructor_m == 0 else 0.0))

    def instructor(self) -> str:
        if self.kind == "off":
            return "off"
        if self.tracked is None:
            return "free"
        k = self.tracked
        if self._lane_filters(k) is None:
            return f"dock {k + 1}: no {self.kind} filter for {self.yard.docks[k].width:g} m docks"
        return f"dock {k + 1}: " + ("engaged" if self.engaged else "lined up, not engaged")

    def message(self) -> dict[str, str | float | bool]:
        job, (offset, angle) = self.yard.jobs[self.job], self.target()
        state, score = self.state(), self.score()
        done = {"parked": "parked", "wrong dock": "parked at the wrong dock", "crashed": self.crash}.get(state)
        return {
            "job": f"{self.job + 1}/{len(self.yard.jobs)}: park at dock {job.dock + 1}, {job.hint}",
            "state": state,
            "result": f"{done}: score {score:.0f}" if done else "",
            "time_s": round(self.time, 1),
            "score": round(score),
            "offset_m": round(offset, 2),
            "angle_deg": round(float(np.rad2deg(angle)), 1),
            "instructor_m": round(self.instructor_m, 1),
            "instructor": self.instructor(),
            "engaged": self.engaged,
            "dock": 0 if self.tracked is None else self.tracked + 1,
            "speed_kmh": round(3.6 * abs(self.v), 1),
            "hitch_deg": round(float(np.rad2deg(np.abs(self.xfull[3:]).max())), 1),
        }


GROUND, LINE = (0.2, 0.2, 0.22, 1), (0.85, 0.85, 0.85, 1)
CARGO, CHASSIS, TYRE, GLASS = (0.92, 0.92, 0.9, 1), (0.25, 0.25, 0.27, 1), (0.08, 0.08, 0.08, 1), (0.1, 0.2, 0.3, 0.3)
Rgba = tuple[float, float, float, float]


def _wheel(x: float, y: float, r: float, w: float, steer: float = 0.0) -> CylinderPrimitive:
    """A wheel at (x, y) of a body's frame: a cylinder turned onto its side, then steered."""
    c, s, h = np.cos(steer / 2), np.sin(steer / 2), np.sqrt(0.5)
    pose = Pose(position=Vector3(x=x, y=y, z=r), orientation=Quaternion(x=c * h, y=s * h, z=s * h, w=c * h))
    return CylinderPrimitive(
        pose=pose, size=Vector3(x=2 * r, y=2 * r, z=w), bottom_scale=1.0, top_scale=1.0, color=_color(TYRE)
    )


def _cube(x0: float, x1: float, y: float, z0: float, z1: float, color: Rgba, width: float) -> CubePrimitive:
    """A box from x0 to x1 and z0 to z1, centred at y."""
    return _box(((x0 + x1) / 2, y, (z0 + z1) / 2), (x1 - x0, width, z1 - z0), color)


class YardViz(Viz):
    """Viz with the yard instead of the corridor, a truck that looks like one, the game on /game,
    and a head-up display for the driver's view on /hud."""

    path_z = 0.06  # on the ground, like parking guide lines

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self.json["/game"] = foxglove.Channel("/game", context=self.ctx)
        self.hud = SceneUpdateChannel("/hud", context=self.ctx)

    def _from_plan(self, cl: ClosedLoop, points: np.ndarray) -> np.ndarray:
        yard = cast(Yard, cl)
        dock = yard.yard.docks[cast(int, yard.tracked)]  # the instructor plans in its lane's frame
        return points @ _rot(np.deg2rad(dock.heading)).T + [dock.x, dock.y]

    def publish(self, t: float, cl: ClosedLoop, mode: str) -> None:
        super().publish(t, cl, mode)
        msg = cast(Yard, cl).message()
        self.json["/game"].log(msg, log_time=int(t * 1e9))
        lines = [f"Job {msg['job']}", msg["result"] or f"{msg['time_s']:.0f} s   score {msg['score']}   "
                 f"instructor {msg['instructor_m']} m   {msg['speed_kmh']} km/h"]  # fmt: skip
        texts = [
            TextPrimitive(pose=_pose(30.0, 0.0, z), billboard=True, font_size=size, scale_invariant=True,
                          color=_color(LINE), text=text)
            for text, z, size in zip(lines, (8.0, 6.5), (18.0, 22.0))
        ]  # fmt: skip
        hud = SceneEntity(timestamp=_stamp(t), frame_id="truck", id="hud", texts=texts)
        self.hud.log(SceneUpdate(entities=[hud]), log_time=int(t * 1e9))

    def _bodies(
        self, stamp: Timestamp, cl: ClosedLoop, frames: list[str], truck_color: Rgba, trailer_color: Rgba,
        jk: float | None,
    ) -> list[SceneEntity]:  # fmt: skip
        """A rigid truck (cab, cargo box, steered front wheels) and drawbar trailers on tandem axles."""
        p, w = cl.p, cl.p.width
        nose, tail, side = p.L0 + p.truck_front, -p.truck_rear, w / 2 - 0.25
        cargo = trailer_color if cl.crash else CARGO
        truck = [
            _cube(tail, nose, 0, 0.6, 0.95, CHASSIS, 1.0),
            _cube(nose - 2.2, nose, 0, 1.0, 3.4, truck_color, w),  # the cab
            _cube(nose - 0.02, nose + 0.02, 0, 2.1, 3.2, GLASS, w - 0.2),  # the windscreen
            *[_cube(nose - 1.0, nose - 0.2, s * w / 2, 2.2, 3.1, GLASS, 0.04) for s in (1, -1)],
            _cube(nose - 0.12, nose, 0, 0.45, 0.9, TYRE, w),  # the bumper
            *[_cube(nose - 0.35, nose - 0.25, s * (w / 2 + 0.15), 2.2, 2.9, TYRE, 0.25) for s in (1, -1)],  # mirrors
            _cube(tail, nose - 2.3, 0, 1.0, 3.6, cargo, w),
        ]
        wheels = [_wheel(a, s * side, 0.5, 0.5, steer) for a, steer in ((0.0, 0.0), (p.L0, np.arctan(p.L0 * cl.u)))
                  for s in (1, -1)]  # fmt: skip
        out = [SceneEntity(timestamp=stamp, frame_id="truck", id="truck", cubes=truck, cylinders=wheels)]
        for i, (tr, fr) in enumerate(zip(p.trailers, frames[1:])):
            hitch = _hitch_color(cl.xfull[3 + i], jk)
            cubes = [
                _cube(-tr.rear, tr.front, 0, 0.6, 0.95, CHASSIS, 1.0),
                _cube(-tr.rear, tr.front, 0, 1.0, 3.6, cargo, w),
                _cube(tr.front, tr.L, 0, 0.55, 0.75, hitch, 0.2),  # the drawbar, coloured by its hitch angle
            ]
            wheels = [_wheel(a, s * side, 0.5, 0.5) for a in (-0.65, 0.65) for s in (1, -1)]
            out.append(SceneEntity(timestamp=stamp, frame_id=fr, id=fr, cubes=cubes, cylinders=wheels))
        return out

    def _world(self, stamp: Timestamp, cl: ClosedLoop) -> SceneEntity:
        yard = cast(Yard, cl)
        X, Y = yard.yard.size
        cubes, lines, texts, wheels = [_box((X / 2, Y / 2, -0.03), (X, Y, 0.02), GROUND)], [], [], []
        for b in yard.boxes:
            yaw = np.deg2rad(b.heading)
            if b.name == "parked trailer":  # a cargo box on tandem wheels, as the truck's trailer
                cubes.append(_box((b.x, b.y, 2.3), (b.length, b.width, 2.6), CARGO, yaw))
                for a, s in ((-0.65, 1), (-0.65, -1), (0.65, 1), (0.65, -1)):
                    wx, wy = np.array([b.x, b.y]) + _rot(yaw) @ [a, s * (b.width / 2 - 0.25)]
                    wheels.append(_wheel(float(wx), float(wy), 0.5, 0.5, yaw))
            else:
                cubes.append(_box((b.x, b.y, b.height / 2), (b.length, b.width, b.height), WALL, yaw))
        target = yard.yard.jobs[yard.job].dock
        for k, d in enumerate(yard.yard.docks):
            color = ACTIVE if yard.engaged and k == yard.tracked else PLAN if k == target else LINE
            cubes.append(_box((*_in(d, -0.09, 0.0), 0.5), (0.2, d.width, 0.6), BLACK, np.deg2rad(d.heading)))
            ends = (d.depth, d.depth + d.approach)
            lines += [_line([_in(d, a, s * d.width / 2) for a in ends], color, 2.0) for s in (1, -1)]
            lines.append(_line([_in(d, ends[1], s * d.width / 2) for s in (1, -1)], color, 2.0))
            px, py = _in(d, ends[1] + 3, 0)
            texts.append(TextPrimitive(
                pose=Pose(position=Vector3(x=px, y=py, z=1.0), orientation=Quaternion(x=0, y=0, z=0, w=1)),
                billboard=True, font_size=3.0, color=Color(r=color[0], g=color[1], b=color[2], a=1), text=str(k + 1),
            ))  # fmt: skip
        return SceneEntity(
            timestamp=stamp, frame_id="world", id="corridor", cubes=cubes, cylinders=wheels, lines=lines, texts=texts
        )


def lane_filters(p: Truck, yard: Map) -> dict[str, dict[float, dict[int, SafetyFilter]]]:
    """{kind: {width: filters}} for every dock width, without the kinds not implemented yet and
    the widths whose sets cannot be built."""
    out: dict[str, dict[float, dict[int, SafetyFilter]]] = {}
    for kind in ("linear", "tube", "nonlinear"):
        for w in sorted({d.width for d in yard.docks}):
            try:
                out.setdefault(kind, {})[w] = cast(dict[int, SafetyFilter], make_filters(kind, p, w))
            except NotImplementedError:
                print(f"skipping {kind}: not implemented")
                out.pop(kind, None)
                break
            except ValueError as e:
                print(f"no {kind} filter for the {w:g} m docks: {e}")
    return out
