"""Cross-field checks on recorded arrays and externally reconstructed labels."""

from collections.abc import Mapping

import numpy as np

from configs import dataset
from configs.sensors import TIMESTAMP_ATOL_S


def check_alignment(lengths: Mapping[str, int]) -> None:
    """Exactly T transitions and T+1 synchronized state samples."""
    n = lengths["actions"]
    for name, count in lengths.items():
        expected = n if name in ("actions", "rewards", "terminated", "truncated") else n + 1
        if count != expected:
            raise ValueError(f"Invalid dataset: {name} has {count} samples, expected {expected}")


def check_actions(actions: np.ndarray) -> None:
    if (actions < -1).any() or (actions > 1).any():
        raise ValueError("Action outside normalized bounds")


def check_states(states: Mapping[str, np.ndarray], schema: int,
                 goal_xy: tuple[float, float] | None) -> None:
    if "arm_grasped" in states and not np.array_equal(
            states["arm_grasped"].any(axis=1), states["is_grasped"]):
        raise ValueError("Inconsistent per-arm grasp flags")
    if schema >= 2:
        if goal_xy is not None and not np.allclose(
                states["goal_pos"][:, :2], goal_xy,
                rtol=dataset.GOAL_OVERRIDE_RTOL, atol=dataset.GOAL_OVERRIDE_ATOL_M):
            raise ValueError("Inconsistent goal_override")
        for key in ("tcp_pose", "cube_pose"):
            quats = states[key].reshape(-1, 7)[:, 3:]
            if not np.allclose(np.linalg.norm(quats, axis=1), 1., atol=dataset.QUATERNION_NORM_ATOL):
                raise ValueError(f"Non-unit quaternion in {key}")


def check_transitions(success: np.ndarray, rewards: np.ndarray, terminated: np.ndarray,
                      truncated: np.ndarray, *, limit: int, stop_on_success: bool,
                      control_hz: int, timestamps: np.ndarray | None) -> None:
    n = len(rewards)
    # Only v1 lacks timestamps and uses native Gym rewards and terminations.
    if timestamps is not None:
        if not np.allclose(timestamps, np.arange(n + 1) / control_hz, atol=TIMESTAMP_ATOL_S, rtol=0):
            raise ValueError("Timestamps out of alignment")
        if not np.array_equal(rewards, success[1:]):
            raise ValueError("Reward is not aligned with next-state success")
        if not np.array_equal(terminated, success[1:] & stop_on_success):
            raise ValueError("Inconsistent termination")
    done = terminated | truncated
    if done[:-1].any() or not done[-1]:
        raise ValueError("Expected exactly one final episode boundary")
    if n > limit or bool(truncated[-1]) != (n == limit):
        raise ValueError("Time limit does not match the recording")
    if not stop_on_success and (n != limit or terminated[-1]):
        raise ValueError("Expected a fixed-length episode")


def check_labels(task: str, index: int, *, recorded_stage: int, reconstructed_stage: int,
                 recorded_success: bool, reconstructed_success: bool, failure_observable: bool) -> None:
    """Compare one reconstructed state without defining or advancing any task rule."""
    if reconstructed_stage != recorded_stage:
        raise ValueError(f"Invalid {task} stage at state {index}")
    if reconstructed_success != recorded_success and (failure_observable or recorded_success):
        raise ValueError(f"Invalid {task} success at state {index}")


def check_final_error(recorded_m: float, measured_m: float) -> None:
    if not np.isclose(recorded_m, measured_m, rtol=0., atol=dataset.FINAL_ERROR_ATOL_M):
        raise ValueError("Incorrect final_position_error")
