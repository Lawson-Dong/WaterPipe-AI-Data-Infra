"""Compare prepared replay values. The caller owns the simulator and recording."""

from collections.abc import Mapping

import numpy as np

from configs.backend import Clock
from configs.dataset import REPLAY_ATOL


def check_clock(recorded: Clock, simulation_hz: int, control_hz: int) -> None:
    if simulation_hz != recorded.simulation_hz or control_hz != recorded.control_hz:
        raise ValueError("Backend cannot reproduce the recorded clock")


def compare_state(recorded: Mapping, actual: Mapping, index: int) -> None:
    """Compare exactly the state channels available for this recording's schema."""
    if recorded.keys() != actual.keys():
        raise ValueError(f"Replay fields differ at state {index}")
    for key, value in actual.items():
        np.testing.assert_allclose(value, recorded[key], atol=REPLAY_ATOL,
                                   err_msg=f"{key} at state {index}")


def compare_transition(recorded: tuple[float, bool, bool], actual: tuple[float, bool, bool],
                       index: int) -> None:
    """Allow the original reward tolerance while comparing both boundary flags exactly."""
    np.testing.assert_allclose(actual[0], recorded[0], atol=REPLAY_ATOL, err_msg=f"reward at step {index}")
    np.testing.assert_equal(actual[1], recorded[1], err_msg=f"terminated at step {index}")
    np.testing.assert_equal(actual[2], recorded[2], err_msg=f"truncated at step {index}")
