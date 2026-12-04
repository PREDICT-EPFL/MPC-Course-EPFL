from pathlib import Path
from types import SimpleNamespace
from typing import cast

import numpy as np
from mcap.reader import make_reader

from tsf.filters import Plan, SafetyFilter
from tsf.model import Truck
from tsf.sim import ClosedLoop
from tsf.viz import Viz

P, WIDTH = Truck(), 12.0


def test_recording_has_all_topics(tmp_path: Path) -> None:
    """With a stand-in filter that always succeeds, so that the plan is drawn too."""
    cl = ClosedLoop(P, WIDTH)
    flt = cast(
        SafetyFilter,
        SimpleNamespace(reset=lambda: None, solve=lambda xfull, u: Plan(True, np.zeros(60), "ok", 0.001)),
    )
    cl.set_filters({-1: flt})
    viz = Viz(tmp_path / "run.mcap")
    for k in range(20):
        cl.step(0.02 * k, 0.02, 0.1, -1.5)
        viz.publish(0.02 * k, cl, "stand-in")
    viz.close()
    with open(tmp_path / "run.mcap", "rb") as f:
        summary = make_reader(f).get_summary()
        assert summary is not None
        topics = {ch.topic for ch in summary.channels.values()}
    assert topics == {"/tf", "/scene", "/state", "/input", "/filter", "/margins"}
