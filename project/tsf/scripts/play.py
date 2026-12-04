"""Drive the truck live from Foxglove.

    tsf_play [--filter off|linear|tube|nonlinear] [--trailers 1|2] [--width 12] [--map corridor|yard]

Then in Foxglove: Open connection -> Foxglove WebSocket -> ws://localhost:8765 (or
ws://127.0.0.1:8765 if that does not connect), and import
foxglove/truck-safety-filter.json. The joystick's x axis steers, its y axis sets the speed (down is
reverse). The buttons reset the truck and switch filters. The run is also recorded to
runs/live.mcap. `--map yard` plays the Ecublens Truck Simulator (tsf/game.py) instead of the corridor.
"""

import argparse
import math
import time
from collections.abc import Callable
from functools import partial
from typing import Any, TypedDict

from tsf.filters import SafetyFilter, make_filters
from tsf.game import YARD, Yard, YardViz, lane_filters
from tsf.model import Trailer, Truck
from tsf.sim import ClosedLoop
from tsf.viz import Viz

DT, PUBLISH_EVERY, STALE = 0.02, 2, 0.5  # s, steps, s (joystick messages older than STALE count as released)


class _Requests(TypedDict):
    mode: str
    reset: bool
    next: bool
    cmd: tuple[float, float, float]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--filter", choices=["off", "linear", "tube", "nonlinear"], default="off")
    ap.add_argument("--trailers", type=int, choices=[1, 2], default=1)
    ap.add_argument("--width", type=float, default=12.0, help="corridor width (m)")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--map", choices=["corridor", "yard"], default="corridor", help="yard: the optional game")
    args = ap.parse_args()

    p = Truck(trailers=(Trailer(),) * args.trailers)
    print("starting: the first run compiles the model, which can take about a minute", flush=True)
    filters: dict[str, dict[int, SafetyFilter] | None] = {}
    if args.map == "yard":
        lanes = lane_filters(p, YARD)
        kinds = {"off", *lanes}
        cl: ClosedLoop = Yard(p, YARD, lanes)
    else:
        for kind in ("off", "linear", "tube", "nonlinear"):
            print(f"building filter: {kind}", flush=True)
            try:
                filters[kind] = make_filters(kind, p, args.width)
            except NotImplementedError:
                print(f"skipping {kind}: not implemented")
            except ValueError as e:  # the sets cannot be built with this tuning
                print(f"skipping {kind}: {e}")
        kinds = set(filters)
        cl = ClosedLoop(p, args.width)
    # written by the server thread
    req: _Requests = {"mode": "off", "reset": False, "next": False, "cmd": (0.0, 0.0, -1.0)}

    def set_mode(kind: str) -> None:
        if kind in kinds:
            req["mode"] = kind
        else:
            print(f"cannot switch to {kind}: not implemented")

    set_mode(args.filter)

    def on_message(topic: str, msg: dict[str, Any]) -> None:
        if topic == "/joystick":
            steering, speed = float(msg.get("steering", 0.0)), float(msg.get("speed", 0.0))
            if math.isfinite(steering) and math.isfinite(speed):
                req["cmd"] = (steering, speed, time.monotonic())

    services: dict[str, Callable[[], None]] = {"/reset": lambda: req.update({"reset": True})}
    services |= {f"/filter/{kind}": partial(set_mode, kind) for kind in ("off", "linear", "tube", "nonlinear")}
    if isinstance(cl, Yard):
        services["/game/next"] = lambda: req.update({"next": True})
    viz_cls = YardViz if isinstance(cl, Yard) else Viz
    viz = viz_cls("runs/live.mcap", live=True, port=args.port, on_message=on_message, services=services)
    print(f"serving on ws://localhost:{args.port}, or ws://127.0.0.1:{args.port} (Ctrl-C to stop)")

    mode, t, k, tick = "", 0.0, 0, time.monotonic()
    try:
        while True:
            if req["reset"]:
                req["reset"] = False
                cl.reset()
            if req["next"] and isinstance(cl, Yard):
                req["next"] = False
                cl.next_job()
            if req["mode"] != mode:
                mode = req["mode"]
                if isinstance(cl, Yard):
                    cl.use(mode)
                else:
                    cl.set_filters(filters[mode])
                print(f"filter: {mode}")
            delta, v, stamp = req["cmd"]
            if time.monotonic() - stamp > STALE:
                delta = v = 0.0
            cl.step(t, DT, delta, v)
            t, k = t + DT, k + 1
            if k % PUBLISH_EVERY == 0:
                viz.publish(t, cl, mode)
            tick = max(tick + DT, time.monotonic() - DT)  # do not try to catch up after a slow solve
            time.sleep(max(0.0, tick - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        viz.close()


if __name__ == "__main__":
    main()
