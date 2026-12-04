from __future__ import annotations

from collections.abc import Callable
from typing import TYPE_CHECKING, cast

import numpy as np
import pytest

from tsf.filters import default_tuning, tube_setup
from tsf.model import Truck, advance
from tsf.sets import is_invariant

if TYPE_CHECKING:
    from conftest import Reverse

P, WIDTH = Truck(), 12.0


@pytest.mark.parametrize("d", [1, -1])
def test_tube_sets_are_invariant(d: int) -> None:
    """E is robustly invariant for the error e+ = (A + B K_e) e + w, w in W, and Xf_tilde for the nominal state under K."""
    tube = tube_setup(P, WIDTH, d, 0.25)
    # minHrep drops rows that are redundant up to about 1e-6
    assert is_invariant(tube.E, tube.A + tube.B @ tube.K_e, tube.W, tol=1e-6)
    assert is_invariant(tube.Xf_tilde, tube.A + tube.B @ tube.K)


@pytest.mark.parametrize("d", [1, -1])
def test_linearization_error_bound_holds_between_grid_points(d: int) -> None:
    """W is sampled on a grid; the error at random states and inputs of the box is in W too."""
    tube, lim = tube_setup(P, WIDTH, d, 0.25), cast(float, default_tuning("tube", P).angle_lim)
    rng = np.random.default_rng(0)
    x = np.vstack([np.zeros(10_000), rng.uniform(-lim, lim, (2, 10_000))])
    u = rng.uniform(-P.u_max, P.u_max, 10_000)
    w = advance(np.vstack([np.zeros(10_000), x]), u, d, 0.25, P)[1:] - tube.A @ x - tube.B @ u[None]
    assert np.all(tube.W.A @ w <= tube.W.b[:, None] + 1e-12)


@pytest.mark.parametrize("theta0", [0.0, np.pi], ids=["along +x", "along -x"])
def test_tube_filter_keeps_weaving_driver_safe(
    theta0: float, reverse: Reverse, weaving: Callable[[float], float]
) -> None:
    cl, intervention, _ = reverse("tube", weaving, theta0)
    assert cl.crash is None and cl.odometer >= 60.0
    assert intervention > 0.5 * P.u_max  # the filter had to act


def test_tube_filter_never_needs_backup_on_constant_driver(reverse: Reverse) -> None:
    cl, _, statuses = reverse("tube", lambda s: 0.2)
    assert cl.crash is None and cl.odometer >= 60.0 and statuses == {"ok"}
