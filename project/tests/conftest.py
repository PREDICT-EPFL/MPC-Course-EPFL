import importlib
from collections.abc import Callable
from types import ModuleType
from typing import Protocol

import numpy as np
import pytest

from tsf.filters import make_filters
from tsf.model import Truck
from tsf.sim import ClosedLoop

P = Truck()


def pytest_report_header() -> str:
    return "tsf: the first run compiles the model, which can take about a minute"


class Reverse(Protocol):
    def __call__(
        self,
        kind: str,
        steering: Callable[[float], float],
        theta0: float = 0.0,
        distance: float = 60.0,
        p: Truck = P,
    ) -> tuple[ClosedLoop, float, set[str]]: ...


@pytest.fixture
def reverse() -> Reverse:
    def run(
        kind: str, steering: Callable[[float], float], theta0: float = 0.0, distance: float = 60.0, p: Truck = P
    ) -> tuple[ClosedLoop, float, set[str]]:
        """Reverse at 1.5 m/s with steering(odometer) until the distance, a crash, or a stop with
        no safe plan. Returns the loop, the largest intervention and the filter statuses seen."""
        cl = ClosedLoop(p, 12.0)
        cl.reset(np.r_[0.0, 0.0, theta0, np.zeros(len(p.trailers))])
        cl.set_filters(make_filters(kind, p, 12.0))
        t, intervention, statuses = 0.0, 0.0, set()
        while cl.odometer < distance and not cl.crash and not (cl.hold and cl.v == 0.0):
            cl.step(t, 0.02, steering(cl.odometer), -1.5)
            intervention = max(intervention, abs(cl.u - cl.u_D))
            statuses.add(cl.status.split(" ")[0])
            t += 0.02
        return cl, intervention, statuses

    return run


@pytest.fixture
def weaving() -> Callable[[float], float]:
    return lambda s: np.deg2rad(20) * np.sin(2 * np.pi * s / 15.0)


@pytest.fixture
def script() -> Callable[[str], ModuleType]:
    return lambda name: importlib.import_module(f"tsf.scripts.{name}")
