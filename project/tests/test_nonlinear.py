from __future__ import annotations

from collections.abc import Callable
from typing import TYPE_CHECKING, cast

import numpy as np
import pytest

from tsf.filters import default_tuning, invariance_violation, nonlinear_setup, robust_constraints
from tsf.model import Truck
from tsf.sets import is_invariant

if TYPE_CHECKING:
    from conftest import Reverse

P, WIDTH = Truck(), 12.0


def check_terminal_set(p: Truck, d: int) -> None:
    """Xf is robustly invariant for the linear model with errors in W, and passes the check of the exact kinematics."""
    terminal = nonlinear_setup(p, WIDTH, d, 0.25)
    _, _, _, W = robust_constraints(p, WIDTH, d, 0.25, 0.1, cast(float, default_tuning("nonlinear", p).angle_lim))
    assert is_invariant(terminal.Xf, terminal.A + terminal.B @ terminal.K, W)
    assert invariance_violation(terminal.Xf, terminal.K, p, d, 0.25, WIDTH) <= 1e-7


@pytest.mark.parametrize("d", [1, -1])
def test_nonlinear_terminal_set_is_invariant(d: int) -> None:
    check_terminal_set(P, d)


@pytest.mark.parametrize("theta0", [0.0, np.pi], ids=["along +x", "along -x"])
def test_nonlinear_filter_keeps_weaving_driver_safe(
    theta0: float, reverse: Reverse, weaving: Callable[[float], float]
) -> None:
    cl, intervention, _ = reverse("nonlinear", weaving, theta0)
    assert cl.crash is None and cl.odometer >= 60.0
    assert intervention > 0.5 * cl.p.u_max  # the filter had to act
