"""Preserve the draw order for procedural tabletop scenes."""

from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np

from configs.task import (DUAL_CENTER_Y_M, DUAL_XY_RANGE_M, HOLD_MAX_HEIGHT_M,
                          SINGLE_XY_RANGE_M)
from . import HALF_SIZE

if TYPE_CHECKING:
    from tasks.task_interface import TaskSpec


def sample_tabletop(spec: TaskSpec, seed: int) -> tuple[np.ndarray, np.ndarray]:
    rng = np.random.default_rng(seed)
    if spec.num_arms == 1:
        start, goal = rng.uniform(-SINGLE_XY_RANGE_M, SINGLE_XY_RANGE_M, (2, 2))
        if spec.min_transfer_m and np.linalg.norm(start-goal) < spec.min_transfer_m:
            goal[1] = -SINGLE_XY_RANGE_M if start[1] >= 0 else SINGLE_XY_RANGE_M
    else:
        start, goal = rng.uniform(-DUAL_XY_RANGE_M, DUAL_XY_RANGE_M, (2, 2))
        start[1] -= DUAL_CENTER_Y_M
        goal[1] += DUAL_CENTER_Y_M
    half_yaw = rng.uniform(-np.pi/2, np.pi/2)
    height = HALF_SIZE + (0. if spec.requires_release else rng.uniform(0, HOLD_MAX_HEIGHT_M))
    return np.r_[start, HALF_SIZE, np.cos(half_yaw), 0., 0., np.sin(half_yaw)], np.r_[goal, height]
