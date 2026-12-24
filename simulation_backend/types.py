"""World frame, Z up. SI units. Poses are xyz followed by wxyz."""

from dataclasses import dataclass

import numpy as np

from robotics_model.common.registry import DEFAULT_ROBOT, ROBOTS
from tasks import (DEFAULT_TASK, ENV_IDS, FINAL_PLACEMENT_TOLERANCE_M, PLACEMENT_TASKS,
                   STAGE_TOLERANCE_M, TASKS, TaskSpec, get_task_spec)
from configs.backend import CONTROL
from configs.object import GOAL_MARKER_RADIUS, HALF_SIZE
from configs.runtime import Config


@dataclass(frozen=True)
class RobotState:
    qpos: np.ndarray  # Arm joints, then two finger slides
    qvel: np.ndarray
    tcp_pose: np.ndarray
    grasped: bool
    jacobian: np.ndarray  # World linear and angular velocities, 6 x arm DOF


@dataclass(frozen=True)
class ObjectState:
    pose: np.ndarray
    goal: np.ndarray
    on_table: bool
    stationary: bool


@dataclass(frozen=True)
class SimulationState:
    robots: tuple[RobotState, ...]
    cube: ObjectState
    time: float
    stage: int
    success: bool
    raw_state: np.ndarray

    @property
    def grasped(self) -> bool:
        return any(robot.grasped for robot in self.robots)

    @property
    def position_error(self) -> float:
        return float(np.linalg.norm(self.cube.pose[:3].astype(np.float64) - self.cube.goal))

    def observation(self) -> np.ndarray:
        """Keep the legacy field order with model-specific joint widths."""
        fields = [v for arm in self.robots for v in (arm.qpos, arm.qvel)]
        if len(self.robots) == 1:
            fields.extend(([self.grasped], self.robots[0].tcp_pose, self.cube.goal))
        else:
            fields.extend(arm.tcp_pose for arm in self.robots)
        fields.append(self.cube.pose)
        fields.extend(self.cube.pose[:3] - arm.tcp_pose[:3] for arm in self.robots)
        fields.append(self.cube.goal - self.cube.pose[:3])
        return np.concatenate(fields).astype(np.float32)


@dataclass(frozen=True)
class Transition:
    state: SimulationState
    reward: float
    terminated: bool
    truncated: bool
