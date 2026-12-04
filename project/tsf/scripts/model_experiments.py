"""Measure hitch-angle growth and constant-steering equilibria in free-space kinematics.

    tsf_model_experiments growth [--angle 1] [--distance 10] [--trailers 2]
    tsf_model_experiments equilibria [--distance 120] [--samples 21] [--trailers 2]

Plots go to plots/, tables to the terminal. Growth perturbs only the last hitch, with the bodies ahead aligned;
it stops at the articulation limit. Equilibria use the unconstrained forward model.
"""

import argparse
from pathlib import Path

import matplotlib
import numpy as np

from tsf.model import Trailer, Truck, advance, f

matplotlib.use("Agg")
import matplotlib.pyplot as plt

DS = 0.05


def growth(p: Truck, angle: float, distance: float) -> dict[int, tuple[np.ndarray, np.ndarray]]:
    """{d: (distance travelled s, last hitch angle phi_n)} for d = 1 (forward) and -1 (reverse)."""
    results: dict[int, tuple[np.ndarray, np.ndarray]] = {}
    for d in (1, -1):
        xfull = np.zeros(3 + len(p.trailers))
        xfull[-1] = np.deg2rad(angle)
        s, phi = [0.0], [xfull[-1]]
        while s[-1] < distance and abs(xfull[-1]) < p.phi_max:
            ds = min(DS, distance - s[-1])
            xfull = advance(xfull, 0.0, d, ds, p)
            s.append(s[-1] + ds)
            phi.append(xfull[-1])
        results[d] = (np.array(s), np.array(phi))
    return results


def equilibria(p: Truck, distance: float, samples: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    u = np.linspace(0, p.u_max, samples)
    xfull = np.zeros((3 + len(p.trailers), samples))
    for ds in np.diff(np.linspace(0, distance, int(np.ceil(distance / DS)) + 1)):
        xfull = advance(xfull, u, 1, ds, p)
    return u, xfull[3:], np.array(f(xfull, u, 1, p)[3:])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="experiment", required=True)
    grow = sub.add_parser("growth")
    grow.add_argument("--angle", type=float, default=1.0, help="initial last-hitch angle (deg)")
    eq = sub.add_parser("equilibria")
    eq.add_argument("--samples", type=int, default=21, help="number of constant curvatures, including both ends")
    for parser, distance in ((grow, 10.0), (eq, 120.0)):
        parser.add_argument("--distance", type=float, default=distance, help="travel distance (m)")
        parser.add_argument("--trailers", type=int, choices=[1, 2], default=1)
    args = ap.parse_args()
    if not np.isfinite(args.distance) or args.distance <= 0:
        ap.error("--distance must be positive and finite")
    p = Truck(trailers=(Trailer(),) * args.trailers)
    prefix = f"model{2 if args.trailers == 2 else ''}"
    Path("plots").mkdir(exist_ok=True)
    fig, ax = plt.subplots(figsize=(6.4, 3.8), layout="constrained")
    if args.experiment == "growth":
        if not np.isfinite(args.angle) or not 0 < abs(args.angle) < np.rad2deg(p.phi_max):
            ap.error("--angle must be nonzero, finite, and below the articulation limit in magnitude")
        print("| Direction | Measured rate of the hitch angle (1/m) |")
        print("|---|---:|")
        for d, (s, phi) in growth(p, args.angle, args.distance).items():
            name = "forward" if d == 1 else "reverse"
            ax.plot(s, np.rad2deg(np.abs(phi)), label=name)
            print(f"| {name} | {np.polyfit(s, np.log(np.abs(phi)), 1)[0]:+.4f} |")
        hitch = r"\phi" if args.trailers == 1 else rf"\phi_{args.trailers}"
        ax.set(xlabel="Distance travelled $s$ (m)", ylabel=rf"Hitch angle $|{hitch}|$ (deg)", yscale="log")
    else:
        if args.samples < 2:
            ap.error("--samples must be at least 2")
        u, phi, rates = equilibria(p, args.distance, args.samples)
        delta = np.rad2deg(np.arctan(p.L0 * u))
        print("| Hitch | Hitch angle phi at full lock (deg) | Largest abs(phi') left at the end of the runs (deg/m) |")
        print("|---|---:|---:|")
        for i in range(args.trailers):
            ax.plot(delta, np.rad2deg(phi[i]), ".-", label=r"$\phi$" if args.trailers == 1 else rf"$\phi_{i + 1}$")
            print(f"| {i + 1} | {np.rad2deg(phi[i, -1]):.6f} | {np.rad2deg(np.abs(rates[i]).max()):.3g} |")
        ax.set(xlabel=r"Steering $\delta$ (deg)", ylabel=r"Hitch angle $\phi$ at the end of the run (deg)")
    ax.grid(alpha=0.25, which="both")
    ax.legend()
    fig.savefig(f"plots/{prefix}_{args.experiment}.pdf")
    plt.close(fig)


if __name__ == "__main__":
    main()
