from __future__ import annotations

from collections.abc import Callable
from types import ModuleType, SimpleNamespace
from typing import TYPE_CHECKING, cast

import numpy as np
import pytest

from tsf.filters import Plan, SafetyFilter, linear_setup
from tsf.model import Truck
from tsf.sets import is_invariant
from tsf.sim import ClosedLoop

if TYPE_CHECKING:
    from conftest import Reverse

P, WIDTH = Truck(), 12.0


@pytest.mark.parametrize("d", [1, -1])
def test_terminal_set_is_invariant(d: int) -> None:
    lin = linear_setup(P, WIDTH, d, 0.25)
    assert is_invariant(lin.Xf, lin.A + lin.B @ lin.K)


def test_linear_filter_keeps_constant_driver_safe(reverse: Reverse) -> None:
    cl, _, _ = reverse("linear", lambda s: 0.2)
    assert cl.crash is None


def test_failed_solve_applies_backup_then_brakes() -> None:
    plans = iter([Plan(True, np.array([0.0, 0.01, 0.02]), "ok", 0.001)])
    failed = Plan(False, None, "infeasible", 0.001)
    flt = cast(SafetyFilter, SimpleNamespace(reset=lambda: None, solve=lambda xfull, u: next(plans, failed)))
    cl = ClosedLoop(P, WIDTH)
    cl.a_max = 150
    cl.set_filters({-1: flt})
    seen = []
    for k in range(40):
        cl.step(0.02 * k, 0.02, 0.2, -1.5)
        seen.append((cl.status, cl.u))
    assert list(dict.fromkeys(seen)) == [
        ("ok", 0.0),
        ("backup (infeasible)", 0.01),
        ("backup (infeasible)", 0.02),
        ("no safe plan (infeasible)", 0.02),
    ]
    assert cl.hold


def test_benchmark_measures_backup_at_grid_crossing_and_counts_solves_once(script: Callable[[str], ModuleType]) -> None:
    benchmark = script("benchmark")
    plans = iter([Plan(True, np.zeros(3), "ok", 0.001), Plan(False, np.zeros(3), "failed", 0.01)])
    flt = cast(SafetyFilter, SimpleNamespace(reset=lambda: None, solve=lambda xfull, u: next(plans)))
    cl = benchmark.Run(P, WIDTH)
    cl.a_max = 150
    cl.set_filters({-1: flt})
    cl.step(0, 0.2, 0.2, -1.5)
    cl.step(0.2, 0.2, 0.2, -1.5)
    assert cl.odometer == pytest.approx(0.45)
    assert cl.on_backup == pytest.approx(0.20)
    assert np.array(cl.solves) == pytest.approx(np.array([[0, 0.001, 1], [0.25, 0.01, 0]]))
    assert cl.first_failure is not None and cl.first_failure[0] == pytest.approx(0.25)
