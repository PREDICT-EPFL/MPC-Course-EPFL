from __future__ import annotations

from collections.abc import Callable
from typing import TYPE_CHECKING

import pytest
from test_nonlinear import check_terminal_set

from tsf.model import Trailer, Truck

if TYPE_CHECKING:
    from conftest import Reverse

P2 = Truck(trailers=(Trailer(), Trailer()))


@pytest.mark.parametrize("d", [1, -1])
def test_nonlinear_terminal_set_is_invariant_with_two_trailers(d: int) -> None:
    check_terminal_set(P2, d)


def test_nonlinear_filter_keeps_weaving_driver_safe_with_two_trailers(
    reverse: Reverse, weaving: Callable[[float], float]
) -> None:
    cl, intervention, _ = reverse("nonlinear", weaving, p=P2)
    assert cl.crash is None and cl.odometer >= 60.0
    assert intervention > 0.5 * P2.u_max  # the filter had to act
