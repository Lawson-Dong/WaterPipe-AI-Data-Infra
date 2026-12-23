"""Panda motion primitives shared by the single-arm and dual-arm policies."""

import numpy as np
from scipy.spatial.transform import Rotation

from simulation_backend import BaseSimulationBackend


def smooth_progress(t):
    t = np.clip(t, 0.0, 1.0)
    return t * t * (3 - 2 * t)


class PickPolicy:
    def __init__(self, task: BaseSimulationBackend, steps: int = 50, *, arm: int = 0, goal=None):
        self.task, self.arm, self.steps = task, arm, steps
        self.initial_tcp = self.tcp[:3].copy()
        cube = task.get_object_state()
        self.start = cube.pose[:3].copy()
        self.goal = cube.goal.copy() if goal is None else goal.copy()
        self.down = Rotation.from_quat(self.tcp[[4, 5, 6, 3]])
        self.close_step = None
        self.grip_steps = 5

    @property
    def tcp(self) -> np.ndarray:
        return self.task.get_robot_state(self.arm).tcp_pose

    def target_position(self, step, pos):
        # Spread the approach and descent over longer episodes.
        if self.steps > 50 and step < self.steps * 0.4:
            phase = step / (self.steps * 0.2)
            hover = self.start + [0, 0, 0.075]
            if phase < 1:
                return self.initial_tcp + smooth_progress(phase) * (hover - self.initial_tcp)
            return hover + smooth_progress(phase - 1) * (self.start - hover)

        if self.close_step is None and np.linalg.norm(pos - self.start) < 0.006:
            self.close_step = step
        if self.close_step is None:
            target = self.start.copy()
            if np.linalg.norm(pos[:2] - target[:2]) > 0.012:
                target[2] += 0.075
            return target
        lift_step = self.close_step + self.grip_steps
        if step < lift_step:
            return self.start
        if self.steps <= 50:
            return self.goal
        # Lift clear of the table even for a low goal, then allow time to settle.
        progress = smooth_progress((step - lift_step) / max(1, self.steps * 0.93 - lift_step))
        target = self.start + progress * (self.goal - self.start)
        target[2] += 0.06 * 4 * progress * (1 - progress)
        return target

    def plan(self, step, pos):
        target = self.target_position(step, pos)
        return target, 1 if self.close_step is None else -1

    def __call__(self, step: int) -> np.ndarray:
        target, gripper = self.plan(step, self.tcp[:3])
        return self.track(target, gripper)

    def track(self, target: np.ndarray, gripper: float, orientation=None) -> np.ndarray:
        """Convert a world-space target and finger command to one Panda action."""
        robot = self.task.get_robot_state(self.arm)
        pos = robot.tcp_pose[:3]
        jacobian = robot.jacobian
        rotation = Rotation.from_quat(robot.tcp_pose[[4, 5, 6, 3]])
        desired = self.down if orientation is None else orientation
        error = np.r_[target - pos, (desired * rotation.inv()).as_rotvec()]
        # Damped least squares limits the update near singular configurations.
        delta = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 0.001 * np.eye(6), error)
        delta /= max(0.1, np.abs(delta).max())
        return np.r_[delta, gripper].astype(np.float32)
