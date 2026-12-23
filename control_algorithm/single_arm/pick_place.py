"""Lift, transfer, lower, release and retreat using measured cube position."""

import numpy as np

from control_algorithm.common.policy import PickPolicy, smooth_progress


class PickPlacePolicy(PickPolicy):
    """Follow a smooth path, releasing only once the cube reaches the table."""

    def __init__(self, task, steps=200, *, arm=0, goal=None):
        super().__init__(task, steps, arm=arm, goal=goal)
        # Short runs need time for the fingers to open and the arm to settle.
        self.motion_steps = steps if steps >= 80 else 0.85 * steps
        self.grip_steps = min(5, max(2, steps // 20))
        clearance = 0.12 if steps >= 80 else 0.09
        self.above_start = self.start + [0, 0, clearance]
        self.above_goal = self.goal + [0, 0, clearance]
        self.release_step = None
        self.phase = "Approach"

    def plan(self, step, pos):
        t = (step + 1) / self.motion_steps
        if self.close_step is None:
            if t < 0.14:
                u = smooth_progress(t / 0.14)
                return self.initial_tcp + u * (self.above_start - self.initial_tcp), 1
            if t < 0.27 or np.linalg.norm(pos - self.start) > 0.006:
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
            u = smooth_progress((t - 0.66) / 0.14)
            offset = self.task.get_object_state().pose[:3] - self.goal
            if self.arm == 1 and t >= 0.80 and self.task.get_state().stage == 3:
                # Keep the grip until contact supports the load at the destination.
                return pos - offset - [0, 0, 0.0005], -1
            if t < 0.80 or offset[2] > 0.003 or np.linalg.norm(offset[:2]) > 0.02:
                return self.above_goal + u * (self.goal - self.above_goal), -1
            self.release_step = step

        if step - self.release_step < 3 or t < 0.85:
            self.phase = "Release"
            return self.goal, 1
        self.phase = "Retreat"
        u = smooth_progress((t - 0.85) / 0.12)
        return self.goal + u * (self.above_goal - self.goal), 1
