"""Success criteria evaluated from contacts sampled at the control rate."""

import numpy as np

from .types import GOAL_RADIUS, HALF_SIZE, ObjectState, RobotState


class TaskProgress:
    def __init__(self, task: str):
        self.task = task
        self.stage = 0
        self.shared_frames = 0

    def evaluate(self, arms: tuple[RobotState, ...], cube: ObjectState) -> bool:
        height = cube.pose[2] - HALF_SIZE
        near = np.linalg.norm(cube.pose[:3] - cube.goal) <= GOAL_RADIUS
        held = [arm.grasped for arm in arms]
        still = [np.max(np.abs(arm.qvel[:7])) <= 0.2 for arm in arms]
        if self.task in ("pick", "table"):
            return bool(near and held[-1] and still[-1])

        resting = cube.on_table and abs(height) < 0.002
        if self.task == "pick_place":
            if held[0] and height >= 0.06:
                self.stage = 4
        elif self.task == "dual_arm":
            a, b = held
            if self.stage == 0 and a and height >= 0.06:
                self.stage = 1
            elif self.stage == 1 and resting and not any(held) and abs(cube.pose[1]) < 0.04:
                self.stage = 2
            elif self.stage == 2 and b and height >= 0.06:
                self.stage = 3
            elif self.stage == 3 and b and resting and near:
                self.stage = 4
        else:
            self._handoff(*held, height > 0.08, resting, near)
        clear = all(not arm.grasped and np.min(arm.qpos[7:]) > 0.035
                    and arm.tcp_pose[2] > HALF_SIZE + 0.08 for arm in arms)
        return bool(self.stage == 4 and clear and near and resting and cube.stationary and all(still))

    def _handoff(self, a: bool, b: bool, high: bool, resting: bool, near: bool) -> None:
        if self.stage == 0:
            if a and not b and high:
                self.shared_frames = 0
                self.stage = 1
        elif self.stage == 1:
            self.shared_frames = self.shared_frames + 1 if a and b and high else 0
            if not a or resting:
                self.stage = 0
            elif self.shared_frames >= 2:
                self.stage = 2
        elif self.stage == 2:
            if not b or not high:
                self.stage = 0
            elif not a:
                self.stage = 3
        elif self.stage == 3:
            if b and resting and near:
                self.stage = 4
            elif not b or resting:
                self.stage = 0
