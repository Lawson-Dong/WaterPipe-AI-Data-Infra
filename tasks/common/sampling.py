"""Preserve the draw order for procedural tabletop scenes."""

from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np

from . import HALF_SIZE

if TYPE_CHECKING:
    from tasks.task_interface import TaskSpec


def sample_tabletop(spec: TaskSpec, seed: int) -> tuple[np.ndarray, np.ndarray]:
    rng = np.random.default_rng(seed)
    if spec.num_arms == 1:
        start, goal = rng.uniform(-.1, .1, (2, 2))
        if spec.min_transfer_m and np.linalg.norm(start-goal) < spec.min_transfer_m:
            goal[1] = -.1 if start[1] >= 0 else .1
    else:
        start, goal = rng.uniform(-.05, .05, (2, 2))
        start[1] -= .15
        goal[1] += .15
    half_yaw = rng.uniform(-np.pi/2, np.pi/2)
    height = HALF_SIZE + (0. if spec.requires_release else rng.uniform(0, .3))
    return np.r_[start, HALF_SIZE, np.cos(half_yaw), 0., 0., np.sin(half_yaw)], np.r_[goal, height]
