"""Foxglove output: an MCAP recording and, when live, a WebSocket server that receives the
Joystick Controller panel's messages and the Call Service Button panels' calls.

Topics (see foxglove/truck-safety-filter.json):
    /tf       FrameTransforms  world -> truck (rear axle), world -> trailer1 ... trailerN (axles)
    /scene    SceneUpdate      corridor, bodies with their wheels and axles, the hitches coloured
                               green to red with their angle towards the jackknife angle, the
                               filter's plan (green, purple on the backup), the driver's steering
                               held over the horizon (grey), and for the
                               tube filter the nominal path of the last trailer's axle and the
                               band its tube allows around it (blue)
    /state    JSON             last trailer's axle pose, hitch angles, speed, odometer
    /input    JSON             driver and applied steering
    /filter   JSON             mode, status, loop state, solve time, intervention
    /margins  JSON             wall clearance and hitch margin, and the jackknife angle -+phi_J
    /tube     JSON             tube filter only: nominal state z_0 of the last solve and z_0 +- the
                               largest error in E, for the lateral position and the first hitch
"""

import json
from collections.abc import Callable, Iterable, Mapping
from pathlib import Path
from typing import Any, cast

import foxglove
import numpy as np
from foxglove import MessageSchema, Schema, Service, ServiceRequest, ServiceSchema
from foxglove.channels import FrameTransformsChannel, SceneUpdateChannel
from foxglove.messages import (
    Color,
    CubePrimitive,
    CylinderPrimitive,
    FrameTransform,
    FrameTransforms,
    LinePrimitive,
    LinePrimitiveLineType,
    Point3,
    Pose,
    Quaternion,
    SceneEntity,
    SceneEntityDeletion,
    SceneEntityDeletionType,
    SceneUpdate,
    Timestamp,
    Vector3,
)
from foxglove.websocket import Capability, Client, ClientChannel, ServerListener

from tsf.model import advance, jackknife_angle, poses
from tsf.sim import ClosedLoop

TRUCK, TRAILER, ACTIVE, CRASH = (0.25, 0.55, 0.95, 1), (0.75, 0.75, 0.78, 1), (1.0, 0.55, 0.1, 1), (0.9, 0.15, 0.15, 1)
BACKUP, NO_PLAN = (0.6, 0.35, 0.95, 1), (0.95, 0.85, 0.1, 1)
PLAN, DRIVER, WALL = (0.2, 0.85, 0.35, 1), (0.6, 0.6, 0.6, 1), (0.45, 0.45, 0.5, 1)
TUBE = (0.3, 0.75, 1.0, 1)
BLACK = (0.1, 0.1, 0.1, 1)
PATH_Z = 3.1  # height of the drawn paths: above the 3 m tall bodies, so that they stay visible
MARK_Z = 3.02  # wheels, axles and hitches: flat on the bodies' roof, below the paths, as in the figures
HITCH_RAMP_T = np.array([0.0, 0.5, 1.0])  # the hitch angle's colour: green, yellow, red at the jackknife angle
HITCH_RAMP_C = np.array([PLAN[:3], (0.95, 0.8, 0.15), CRASH[:3]])
EMPTY = Schema(name="Empty", encoding="jsonschema", data=b'{"type": "object"}')


def _color(c: tuple[float, float, float, float]) -> Color:
    return Color(r=c[0], g=c[1], b=c[2], a=c[3])


def _service(name: str, fn: Callable[[], None]) -> Service:
    def handler(_request: ServiceRequest) -> bytes:
        fn()
        return b"{}"

    return Service(
        name, schema=ServiceSchema(name, request=MessageSchema(encoding="json", schema=EMPTY)), handler=handler
    )


def _stamp(t: float) -> Timestamp:
    sec = int(np.floor(t))
    return Timestamp(sec, round((t - sec) * 1e9) % 1_000_000_000)


def _pose(x: float = 0.0, y: float = 0.0, z: float = 0.0, yaw: float = 0.0) -> Pose:
    return Pose(position=Vector3(x=x, y=y, z=z), orientation=Quaternion(x=0, y=0, z=np.sin(yaw / 2), w=np.cos(yaw / 2)))


def _box(
    center: tuple[float, float, float],
    size: tuple[float, float, float],
    color: tuple[float, float, float, float],
    yaw: float = 0.0,
) -> CubePrimitive:
    return CubePrimitive(pose=_pose(*center, yaw), size=Vector3(x=size[0], y=size[1], z=size[2]), color=_color(color))


def _line(
    points: Iterable[Iterable[float]],
    color: tuple[float, float, float, float],
    thickness: float = 3.0,
    z: float = 0.05,
) -> LinePrimitive:
    return LinePrimitive(
        type=LinePrimitiveLineType.LineStrip, pose=_pose(), thickness=thickness, scale_invariant=True,
        points=[Point3(x=float(x), y=float(y), z=z) for x, y in points], color=_color(color),
    )  # fmt: skip


def _dot(center: tuple[float, float], radius: float, color: tuple[float, float, float, float]) -> CylinderPrimitive:
    """A flat disc on the body (an axle or a hitch), which a top view shows as a circle."""
    return CylinderPrimitive(
        pose=_pose(*center, MARK_Z), size=Vector3(x=2 * radius, y=2 * radius, z=0.02),
        bottom_scale=1.0, top_scale=1.0, color=_color(color),
    )  # fmt: skip


def _hitch_color(phi: float, limit: float | None) -> tuple[float, float, float, float]:
    """Green far from the jackknife angle, yellow halfway, red at it, grey with no angle to compare."""
    if not limit:
        return TRAILER
    t = float(np.clip(abs(phi) / limit, 0.0, 1.0))
    r, g, b = (float(np.interp(t, HITCH_RAMP_T, HITCH_RAMP_C[:, k])) for k in range(3))
    return r, g, b, 1.0


class _Listener(ServerListener):
    def __init__(self, on_message: Callable[[str, dict[str, Any]], None]) -> None:
        self.topics: dict[tuple[int, int], str] = {}
        self.on_message = on_message

    def on_client_advertise(self, client: Client, channel: ClientChannel) -> None:
        self.topics[(client.id, channel.id)] = channel.topic

    def on_message_data(self, client: Client, client_channel_id: int, data: bytes) -> None:
        topic = self.topics.get((client.id, client_channel_id))
        if topic is not None:
            self.on_message(topic, json.loads(data))


class Viz:
    """`services` maps service names to callbacks without arguments."""

    path_z = PATH_Z

    def __init__(
        self,
        path: str | Path,
        live: bool = False,
        port: int = 8765,
        on_message: Callable[[str, dict[str, Any]], None] | None = None,
        services: Mapping[str, Callable[[], None]] | None = None,
    ) -> None:
        self.ctx = foxglove.Context()
        self.server = None
        if live:  # before opening the recording, so that a busy port does not truncate another run's file
            self.server = foxglove.start_server(
                name="truck-safety-filter", port=port, context=self.ctx,
                capabilities=[Capability.ClientPublish, Capability.Services], supported_encodings=["json"],
                server_listener=_Listener(on_message or (lambda topic, msg: None)),
                services=[_service(n, fn) for n, fn in (services or {}).items()],
            )  # fmt: skip
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        self.writer = foxglove.open_mcap(path, allow_overwrite=True, context=self.ctx)
        self.tf = FrameTransformsChannel("/tf", context=self.ctx)
        self.scene = SceneUpdateChannel("/scene", context=self.ctx)
        self.json = {
            t: foxglove.Channel(t, context=self.ctx) for t in ("/state", "/input", "/filter", "/margins", "/tube")
        }

    def close(self) -> None:
        if self.server is not None:
            self.server.stop()
        self.writer.close()

    def publish(self, t: float, cl: ClosedLoop, mode: str) -> None:
        p, xfull, ns = cl.p, cl.xfull, int(t * 1e9)
        frames = ["truck"] + [f"trailer{i + 1}" for i in range(len(p.trailers))]
        delta, delta_driver = np.arctan(p.L0 * cl.u), np.arctan(p.L0 * cl.u_D)
        active = cl.filters is not None and abs(delta - delta_driver) > np.deg2rad(1)
        loop = "crash" if cl.crash else cl.status.split(" (")[0]
        try:
            jk = jackknife_angle(p)
        except NotImplementedError:  # the student template, before the last todo of part 1
            jk = None
        stamp = _stamp(t)
        self.tf.log(FrameTransforms(transforms=[
            FrameTransform(timestamp=stamp, parent_frame_id="world", child_frame_id=child,
                           translation=Vector3(x=float(px), y=float(py), z=0.0),
                           rotation=Quaternion(x=0, y=0, z=float(np.sin(yaw / 2)), w=float(np.cos(yaw / 2))))
            for child, (px, py, yaw) in zip(frames, poses(xfull, p))
        ]), log_time=ns)  # fmt: skip

        truck_color = {"crash": CRASH, "no safe plan": NO_PLAN, "backup": BACKUP}.get(loop, ACTIVE if active else TRUCK)
        trailer_color = CRASH if cl.crash else TRAILER
        entities = [self._world(stamp, cl), *self._bodies(stamp, cl, frames, truck_color, trailer_color, jk)]
        d = int(np.sign(cl.v)) or cl.dir
        deletions = []
        if d and not cl.crash:
            n = len(cast(np.ndarray, cl.plan.u)) if cl.plan is not None else 60
            driver = self._rollout(cl, xfull, [cl.u_D] * n, d, cl.ds)
            lines = [_line(driver[:, :2], DRIVER, 2.0, self.path_z)]
            if cl.filters is not None and cl.plan is not None and d == cl.dir:
                first = advance(xfull, cl.u, d, cl.to_grid, p)
                plan = np.vstack([xfull, self._rollout(cl, first, cl.backup, d, cl.ds)])
                color = BACKUP if loop == "backup" else PLAN
                lines += [
                    _line(plan[:, :2], color, z=self.path_z),
                    _line([poses(row, p)[0][:2] for row in plan], (*color[:3], 0.4), 2.0, self.path_z),
                ]
                if loop == "ok" and cl.plan.nominal is not None and cl.plan.spread is not None:
                    z, half = cl.plan.nominal[:, :2], cl.plan.spread[0]
                    lines += [
                        _line(self._from_plan(cl, z + [0.0, s * half]), color, 1.5, self.path_z)
                        for s, color in ((0, (*TUBE[:3], 0.6)), (1, TUBE), (-1, TUBE))
                    ]
            entities.append(SceneEntity(timestamp=stamp, frame_id="world", id="paths", lines=lines))
        else:  # nothing to drive on (after a reset or a crash): clear the paths of the previous run
            deletions = [SceneEntityDeletion(timestamp=stamp, type=SceneEntityDeletionType.MatchingId, id="paths")]
        self.scene.log(SceneUpdate(entities=entities, deletions=deletions), log_time=ns)

        msgs = {
            "/state": {"px": xfull[0], "py": xfull[1], "theta_deg": np.rad2deg(xfull[2]),
                       **{f"phi{i + 1}_deg": np.rad2deg(phi) for i, phi in enumerate(xfull[3:])},
                       "v": cl.v, "odometer": cl.odometer},
            "/input": {"delta_driver_deg": np.rad2deg(delta_driver), "delta_deg": np.rad2deg(delta)},
            "/filter": {"mode": mode, "status": cl.status, "loop": loop, "solve_time_ms": 1e3 * cl.solve_time,
                        "intervention_deg": np.rad2deg(abs(delta - delta_driver)), "backup_left": len(cl.backup),
                        "braking": cl.hold, "crash": cl.crash or ""},
            "/margins": {"wall_m": cl.wall_margin(), "hitch_deg": np.rad2deg(p.phi_max - np.abs(xfull[3:]).max())},
        }  # fmt: skip
        if jk is not None:
            msgs["/margins"] |= {"jackknife_lo_deg": -np.rad2deg(jk), "jackknife_hi_deg": np.rad2deg(jk)}
        if (
            cl.filters is not None
            and cl.plan is not None
            and cl.plan.nominal is not None
            and cl.plan.spread is not None
        ):
            (py, phi), (e_py, e_phi) = cl.plan.nominal[0, [1, 3]], cl.plan.spread[[0, 2]]
            msgs["/tube"] = {"py_nominal": py, "py_lo": py - e_py, "py_hi": py + e_py,
                             **{k: np.rad2deg(v) for k, v in (("phi1_nominal_deg", phi), ("phi1_lo_deg", phi - e_phi),
                                                                 ("phi1_hi_deg", phi + e_phi))}}  # fmt: skip
        for topic, msg in msgs.items():
            msg = {k: v if isinstance(v, (str, bool, int)) else float(v) for k, v in msg.items()}
            self.json[topic].log(msg, log_time=ns)

    def _bodies(
        self,
        stamp: Timestamp,
        cl: ClosedLoop,
        frames: list[str],
        truck_color: tuple[float, float, float, float],
        trailer_color: tuple[float, float, float, float],
        jk: float | None,
    ) -> list[SceneEntity]:
        """The truck and each trailer in its own frame, with the wheels and axles on the roof for a top view."""
        p, xfull, delta = cl.p, cl.xfull, np.arctan(cl.p.L0 * cl.u)
        L = p.L0 + p.truck_front + p.truck_rear
        wheel, side = (1.0, 0.4, 0.02), p.width / 2 - 0.3  # a wheel: a plate, so that a top view shows it
        truck = [
            _box(((L / 2 - p.truck_rear), 0, 1.6), (L, p.width, 2.8), truck_color),
            *[_box((0, s * side, MARK_Z), wheel, BLACK) for s in (1, -1)],
            *[_box((p.L0, s * side, MARK_Z), wheel, BLACK, delta) for s in (1, -1)],
        ]
        truck_axles = [_dot((a, 0), 0.12, BLACK) for a in (0.0, p.L0)]
        trailers = []  # per trailer: its cubes and its discs
        for i, tr in enumerate(p.trailers):
            hitch = _hitch_color(xfull[3 + i], jk)
            trailers.append((
                [
                    _box(((tr.front - tr.rear) / 2, 0, 1.6), (tr.front + tr.rear, p.width, 2.8), trailer_color),
                    _box(((tr.front + tr.L) / 2, 0, 0.6), (tr.L - tr.front, 0.15, 0.15), hitch),
                    *[_box((0, s * side, MARK_Z), wheel, BLACK) for s in (1, -1)],
                ],
                [_dot((0, 0), 0.12, BLACK), _dot((tr.L, 0), 0.28, hitch)],
            ))  # fmt: skip
        return [
            SceneEntity(timestamp=stamp, frame_id="truck", id="truck", cubes=truck, cylinders=truck_axles),
            *[
                SceneEntity(timestamp=stamp, frame_id=fr, id=fr, cubes=cubes, cylinders=discs)
                for fr, (cubes, discs) in zip(frames[1:], trailers)
            ],
        ]

    def _world(self, stamp: Timestamp, cl: ClosedLoop) -> SceneEntity:
        """The corridor's walls and a marking every 10 m, around the truck."""
        xfull, w = cl.xfull, cl.width / 2
        corridor = [_box((xfull[0], s * (w + 0.1), 1.5), (400, 0.2, 3.0), WALL) for s in (1, -1)]
        markings = [
            _line([(m, -w), (m, w)], (0.3, 0.3, 0.33, 1), 1.0)
            for m in 10 * np.round(xfull[0] / 10) + np.arange(-60, 70, 10)
        ]
        return SceneEntity(timestamp=stamp, frame_id="world", id="corridor", cubes=corridor, lines=markings)

    def _from_plan(self, cl: ClosedLoop, points: np.ndarray) -> np.ndarray:
        """Points (n, 2) of the frame the filter plans in, in the world frame."""
        return points

    @staticmethod
    def _rollout(cl: ClosedLoop, xfull: np.ndarray, us: Iterable[float], d: int, ds: float) -> np.ndarray:
        """States along the plan, up to the hitch limit: beyond it the model no longer describes a
        real truck (past 90°, the trailer axle turns back)."""
        out = [np.asarray(xfull, float)]
        for k in us:
            out.append(advance(out[-1], k, d, ds, cl.p))
            if np.abs(out[-1][3:]).max() > cl.p.phi_max:
                break
        return np.array(out)
