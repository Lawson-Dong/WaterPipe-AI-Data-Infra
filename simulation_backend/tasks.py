"""Success criteria evaluated from contacts sampled at the control rate."""

import numpy as np

from robotics_model.common.spec import RobotSpec
from .types import (FINAL_PLACEMENT_TOLERANCE_M, HALF_SIZE, STAGE_TOLERANCE_M,
                    ObjectState, RobotState)


class TaskProgress:
    def __init__(self, task: str, spec: RobotSpec, schema: int = 3):
        self.spec, self.schema = spec, schema
        self.task = task
        self.stage = 0
        self.shared_frames = 0

    def evaluate(self, arms: tuple[RobotState, ...], cube: ObjectState) -> bool:
        height = cube.pose[2] - HALF_SIZE
        distance = np.linalg.norm(cube.pose[:3] - cube.goal)
        near = distance <= STAGE_TOLERANCE_M
        if self.schema >= 3:
            distance = np.linalg.norm(cube.pose[:3].astype(np.float64) - cube.goal)
        held = [arm.grasped for arm in arms]
        still = [np.max(np.abs(arm.qvel[:self.spec.dof])) <= 0.2 for arm in arms]
        if self.task == "pick" or (self.task == "table" and self.schema < 3):
            return bool(near and held[-1] and still[-1])

        resting = cube.on_table and abs(height) < 0.002
        if self.task == "pick_place":
            if held[0] and height >= 0.06:
                self.stage = 4
        elif self.task in ("dual_arm", "table"):
            a, b = held
            if self.stage == 0 and a and height >= 0.06:
                self.stage = 1
            elif self.stage == 1 and resting and not any(held) and abs(cube.pose[1]) < 0.04:
                self.stage = 2
            elif self.stage == 2 and b and (height >= 0.06 or self.task == "table"):
                self.stage = 3
            elif self.stage == 3 and b and resting and near:
                self.stage = 4
            if self.task == "table":
                return bool(self.stage >= 3 and near and b and still[-1])
        else:
            self._handoff(*held, height > 0.08, resting, near)
        clear = all(not arm.grasped and np.min(arm.qpos[self.spec.dof:]) > self.spec.open_slide - .005
                    and arm.tcp_pose[2] > HALF_SIZE + 0.08 for arm in arms)
        precise = distance <= FINAL_PLACEMENT_TOLERANCE_M if self.schema >= 3 else near
        return bool(self.stage == 4 and clear and precise and resting and cube.stationary and all(still))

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
