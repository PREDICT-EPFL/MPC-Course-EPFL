"""Compare scripted drivers and safety filters; write plots/ and runs/benchmark[2]_*.mcap.

    tsf_benchmark [--trailers 2] [--drivers constant weaving switching] [--filters linear tube]

All runs reverse at 1.5 m/s for 80 m unless --distance is given. The constant driver
requests 0.2 rad steering, weaving is 20 deg sin(2 pi s / 15 m), and switching alternates
full lock every 10 m. Mean intervention is weighted by distance; timings count each solve once.
"""

import argparse
from collections.abc import Callable
from pathlib import Path

import matplotlib
import numpy as np

from tsf.filters import SafetyFilter, make_filters
from tsf.model import Trailer, Truck
from tsf.sim import ClosedLoop
from tsf.viz import Viz

matplotlib.use("Agg")
import matplotlib.pyplot as plt

DT = 0.02
KINDS = ("off", "linear", "tube", "nonlinear")
COLORS: dict[str, str] = dict(zip(KINDS, ("#666666", "#0072B2", "#009E73", "#D55E00")))
DRIVERS: dict[str, Callable[[float, Truck], float]] = {
    "constant": lambda s, p: 0.2,
    "weaving": lambda s, p: np.deg2rad(20.0) * np.sin(2 * np.pi * s / 15.0),
    "switching": lambda s, p: p.delta_max * (1 if int(s / 10) % 2 == 0 else -1),
}


class Run(ClosedLoop):
    """Record states after each integration segment, timings at each solve and the first failed solve."""

    def __init__(self, p: Truck, width: float) -> None:
        super().__init__(p, width)
        self.samples: list[np.ndarray] = [np.r_[0.0, self.xfull[3:], 0.0, 0.0, self.wall_margin()]]
        self.solves: list[tuple[float, float, bool]] = []
        self.first_failure: tuple[float, np.ndarray] | None = None
        self.on_backup = 0.0

    def _advance(self, dist: float, d: int) -> None:
        self.on_backup += dist * self.status.startswith("backup")
        super()._advance(dist, d)
        self.samples.append(np.r_[self.odometer, self.xfull[3:], self.u, self.u_D, self.wall_margin()])

    def _replan(self, d: int) -> bool:
        ok = super()._replan(d)
        self.solves.append((self.odometer, self.solve_time, ok))
        if not ok and self.first_failure is None:
            self.first_failure = (self.odometer, self.xfull[3:].copy())
        return ok


def run(kind: str, driver: str, p: Truck, filters: dict[int, SafetyFilter] | None, distance: float, viz: Viz) -> Run:
    cl = Run(p, 12.0)
    cl.set_filters(filters)
    t, k = 0.0, 0
    viz.publish(t, cl, kind)
    while cl.odometer < distance and not cl.crash and not (cl.hold and cl.v == 0.0):
        cl.step(t, DT, DRIVERS[driver](cl.odometer, p), -1.5)
        t, k = t + DT, k + 1
        if k % 2 == 0:
            viz.publish(t, cl, kind)
    if k % 2:
        viz.publish(t, cl, kind)
    return cl


def table_row(driver: str, kind: str, cl: Run) -> str:
    data = np.array(cl.samples)
    intervention = np.abs(data[1:, -3] - data[1:, -2]) / cl.p.u_max
    mean = np.average(intervention, weights=np.diff(data[:, 0]))
    times = np.array([s[1] for s in cl.solves]) * 1e3
    timing = f"{np.median(times):.2f} | {times.max():.2f}" if len(times) else "- | -"
    outcome = f"crash ({cl.crash})" if cl.crash else "stopped, no safe plan" if cl.hold else "safe"
    failed = sum(not ok for *_, ok in cl.solves)
    first = "-"
    if cl.first_failure:
        s, phi = cl.first_failure
        first = f"{s:.2f} / " + ", ".join(f"{v:.1f}" for v in np.rad2deg(phi))
    return (
        f"| {driver} | {kind} | {outcome} | {cl.odometer:.2f} | {cl.on_backup:.2f} | {failed} | {first} | "
        f"{mean:.3f} | {intervention.max():.3f} | {np.rad2deg(np.abs(data[:, 1:-3]).max()):.2f} | "
        f"{data[:, -1].min():.3f} | {timing} |"
    )


def plot(driver: str, runs: dict[str, Run], prefix: str) -> None:
    n = len(next(iter(runs.values())).p.trailers)
    fig, axes = plt.subplots(n + 1, 1, figsize=(7.2, 2.2 * (n + 1)), sharex=True, layout="constrained")
    fig.suptitle(f"{driver.capitalize()} driver, {n} trailer{'s' if n == 2 else ''}")
    for kind, cl in runs.items():
        data = np.array(cl.samples)
        for i in range(n):
            axes[i].plot(data[:, 0], np.rad2deg(data[:, i + 1]), color=COLORS[kind], label=kind)
            axes[i].set_ylabel(rf"Hitch $\phi_{i + 1}$ (deg)")
        axes[-1].stairs(
            np.rad2deg(np.arctan(cl.p.L0 * data[1:, -3])), data[:, 0],
            baseline=None, color=COLORS[kind], label=kind,
        )  # fmt: skip
    s = np.linspace(0, max(cl.odometer for cl in runs.values()), 2001)
    p = next(iter(runs.values())).p
    axes[-1].plot(s, np.rad2deg([DRIVERS[driver](x, p) for x in s]), "k--", label="driver", linewidth=1)
    axes[-1].set_ylabel(r"Steering $\delta$ (deg)")
    axes[-1].set_xlabel("Distance travelled (m)")
    for ax in axes:
        ax.grid(alpha=0.25)
    axes[0].legend(*axes[-1].get_legend_handles_labels(), loc="lower left", bbox_to_anchor=(0, 1.02),
                   ncol=5, fontsize=9, frameon=False)  # fmt: skip
    fig.savefig(f"plots/{prefix}_{driver}_states.pdf")
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trailers", type=int, choices=[1, 2], default=1)
    ap.add_argument("--drivers", nargs="+", choices=DRIVERS, default=list(DRIVERS))
    ap.add_argument("--filters", nargs="+", choices=KINDS, default=list(KINDS))
    ap.add_argument("--distance", type=float, default=80.0, help="distance per run (m)")
    args = ap.parse_args()
    if not np.isfinite(args.distance) or args.distance <= 0:
        ap.error("--distance must be positive and finite")
    p = Truck(trailers=(Trailer(),) * args.trailers)
    prefix = f"benchmark{2 if args.trailers == 2 else ''}"
    Path("plots").mkdir(exist_ok=True)
    filters: dict[str, dict[int, SafetyFilter] | None] = {}
    for kind in args.filters:
        try:
            filters[kind] = make_filters(kind, p, 12.0)
        except NotImplementedError:
            print(f"skipping {kind}: not implemented")
        except ValueError as e:  # the sets cannot be built with this tuning
            print(f"skipping {kind}: {e}")
    if not filters:
        return
    print("| Driver | Filter | Outcome | Distance (m) | Backup (m) | Failed solves | "
          "First failure: distance (m) / phi_i (deg) | Mean intervention / u_max | "
          "Max intervention / u_max | Max abs phi_i (deg) | Min wall margin (m) | Median solve (ms) | Max solve (ms) |",
          flush=True)  # fmt: skip
    print("|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|", flush=True)
    for driver in args.drivers:
        runs: dict[str, Run] = {}
        for kind, flt in filters.items():
            viz = Viz(f"runs/{prefix}_{driver}_{kind}.mcap")
            try:
                cl = run(kind, driver, p, flt, args.distance, viz)
            finally:
                viz.close()
            print(table_row(driver, kind, cl), flush=True)
            runs[kind] = cl
        plot(driver, runs, prefix)


if __name__ == "__main__":
    main()
