from __future__ import annotations

from collections.abc import Callable
from types import ModuleType
from typing import TYPE_CHECKING

import numpy as np
import pytest

from tsf.model import Trailer, Truck, advance, jackknife_angle

if TYPE_CHECKING:
    from conftest import Reverse

P = Truck()
P2 = Truck(trailers=(Trailer(), Trailer()))


@pytest.mark.parametrize("offset, grows", [(-0.03, False), (0.03, True)])
def test_jackknife_angle(offset: float, grows: bool) -> None:
    """Reversing with full counter-steer reduces the hitch angle below the jackknife angle only."""
    phi0 = jackknife_angle(P) + offset
    phi1 = advance(np.array([0, 0, 0, phi0]), P.u_max, -1, 1.0, P)[3]
    assert (phi1 > phi0) == grows


@pytest.mark.parametrize("n", [1, 2])
def test_model_experiments_measure_hitch_mode_and_full_lock(n: int, script: Callable[[str], ModuleType]) -> None:
    experiments = script("model_experiments")
    p = Truck(trailers=(Trailer(),) * n)
    for d, (s, phi) in experiments.growth(p, 1.0, 10.0).items():
        assert phi[-1] / phi[0] == pytest.approx(np.exp(-d * s[-1] / p.trailers[-1].L), rel=0.01)
    _, phi, rates = experiments.equilibria(p, 120, 5)
    assert phi[0, -1] == pytest.approx(jackknife_angle(p), abs=1e-8)
    assert np.abs(rates).max() < 1e-8


@pytest.mark.parametrize("p", [P, P2], ids=["1 trailer", "2 trailers"])
def test_weaving_driver_crashes_without_filter(p: Truck, reverse: Reverse, weaving: Callable[[float], float]) -> None:
    cl, _, _ = reverse("off", weaving, p=p)
    assert cl.crash is not None
