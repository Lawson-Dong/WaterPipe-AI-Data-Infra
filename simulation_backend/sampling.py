"""Seeded tabletop distribution for procedural scenes."""

import numpy as np

from .types import HALF_SIZE


def sample_scene(task: str, seed: int) -> tuple[np.ndarray, np.ndarray]:
    rng = np.random.default_rng(seed)
    if task in ("pick", "pick_place"):
        start, goal = rng.uniform(-.1, .1, (2, 2))
        if task == "pick_place" and np.linalg.norm(start-goal) < .1:
            goal[1] = -.1 if start[1] >= 0 else .1
    else:
        start, goal = rng.uniform(-.05, .05, (2, 2))
        start[1] -= .15
        goal[1] += .15
    half_yaw = rng.uniform(-np.pi/2, np.pi/2)
    height = HALF_SIZE + (rng.uniform(0, .3) if task in ("pick", "table") else 0.)
    return np.r_[start, HALF_SIZE, np.cos(half_yaw), 0., 0., np.sin(half_yaw)], np.r_[goal, height]
