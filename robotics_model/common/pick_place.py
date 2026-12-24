"""Lift, transfer, lower, release and retreat using measured cube position."""

import numpy as np

from configs import robots as motion
from configs.robots import franka_panda as defaults
from configs.runtime import DEFAULT_STEPS
from .policy import PickPolicy, smooth_progress


def landing_target(approach, goal, offset, progress, finish):
    """Take out lateral tracking error before crossing the last few millimetres."""
    hover = goal + offset + [0., 0., defaults.LANDING_HOVER_M]
    target = approach + progress * (hover - approach)
    target[2] -= defaults.LANDING_DROP_M * finish
    return target


class PickPlacePolicy(PickPolicy):
    """Follow a smooth path, releasing only once the cube reaches the table."""

    lift_height = defaults.LIFT_M
    release_after = defaults.RELEASE_AFTER
    opening = defaults.OPENING

    def __init__(self, task, steps=DEFAULT_STEPS, *, arm=0, goal=None):
        super().__init__(task, steps, arm=arm, goal=goal)
        # Short runs need time for the fingers to open and the arm to settle.
        self.motion_steps = steps if steps >= motion.SHORT_PLACE_STEPS else 0.85 * steps
        self.grip_steps = min(motion.GRIP_STEPS, max(2, steps // 20))
        clearance = self.lift_height if steps >= motion.SHORT_PLACE_STEPS else motion.SHORT_LIFT_M
        self.above_start = self.start + [0, 0, clearance]
        self.above_goal = self.goal + [0, 0, clearance]
        self.release_step = None
        self.phase = "Approach"

    def landing(self, t: float, offset: np.ndarray) -> tuple[np.ndarray, float]:
        u = smooth_progress((t - .66) / .105)
        finish = smooth_progress((t - .78) / .048)
        grip = -1 + smooth_progress((t - .72) / .05)
        return landing_target(self.above_goal, self.goal, offset, u, finish), grip

    def plan(self, step, pos):
        t = (step + 1) / self.motion_steps
        if self.close_step is None:
            if t < 0.14:
                u = smooth_progress(t / 0.14)
                return self.initial_tcp + u * (self.above_start - self.initial_tcp), 1
            if t < 0.27 or np.linalg.norm(pos - self.start) > motion.GRASP_DISTANCE_M:
                self.phase = "Descend"
                u = smooth_progress((t - 0.14) / 0.12)
                return self.above_start + u * (self.start - self.above_start), 1
            self.close_step = step

        if step - self.close_step < self.grip_steps:
            self.phase = "Grip"
            return self.start, -1

        # Keep the fingers closed throughout lift, transfer and descent.
        lift = (self.close_step + self.grip_steps) / self.motion_steps
        if t < 0.49:
            self.phase = "Lift"
            u = smooth_progress((t - lift) / (0.49 - lift))
            return self.start + u * (self.above_start - self.start), -1
        if t < 0.66:
            self.phase = "Transfer"
            u = smooth_progress((t - 0.49) / 0.17)
            return self.above_start + u * (self.above_goal - self.above_start), -1

        if self.release_step is None:
            self.phase = "Lower"
            cube = self.task.get_object_state()
            offset = pos - cube.pose[:3]
            target, grip = self.landing(t, offset)
            if t < self.release_after or not cube.on_table or np.linalg.norm(cube.pose[:2]-self.goal[:2]) > motion.RELEASE_XY_M:
                return target, grip
            if self.arm == 1 and self.task.get_state().stage == 3:
                return target, grip
            self.release_pose = pos.copy()
            self.release_step = step

        if step - self.release_step < 3 or t < 0.85:
            self.phase = "Release"
            i = step - self.release_step
            return self.release_pose, self.opening[i] if i < len(self.opening) else 1
        self.phase = "Retreat"
        u = smooth_progress((t - 0.85) / 0.12)
        return self.release_pose + u * (self.above_goal - self.release_pose), 1
