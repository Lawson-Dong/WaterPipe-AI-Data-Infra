"""World frame, Z up. SI units. Poses are xyz followed by wxyz."""

from dataclasses import dataclass

import numpy as np

from robotics_model.common.registry import DEFAULT_ROBOT, ROBOTS

CONTROL = "pd_joint_delta_pos"
HALF_SIZE = 0.02
GOAL_MARKER_RADIUS = 0.025
STAGE_TOLERANCE_M = 0.025
FINAL_PLACEMENT_TOLERANCE_M = 0.001
PLACEMENT_TASKS = ("pick_place", "dual_arm", "air_handoff")
TASKS = ("pick", "pick_place", "dual_arm", "air_handoff", "table")
ENV_IDS = {"pick": "PickCube-v1", "pick_place": "PandaPickPlace-v1",
           **dict.fromkeys(TASKS[2:], "TwoRobotPickCube-v1")}


@dataclass(frozen=True)
class Config:
    task: str = "pick_place"
    steps: int = 200
    stop_on_success: bool = False
    viewer: bool = False
    rgb: bool = False
    renderer: str = "opengl"
    legacy: bool = False
    goal_xy: tuple[float, float] | None = None

    robot_id: str = DEFAULT_ROBOT
    schema: int = 3

    def __post_init__(self):
        if self.robot_id not in ROBOTS or self.schema not in (1, 2, 3):
            raise ValueError("Unknown robot or schema")
        if (self.schema < 3 or self.legacy) and self.robot_id != DEFAULT_ROBOT:
            raise ValueError("Historical data requires the original robot")
        if self.task not in TASKS or self.steps < 1:
            raise ValueError("Unknown task or invalid horizon")

        if self.goal_xy is not None:
            if self.task in ("pick", "table") or self.legacy:
                raise ValueError("Explicit XY requires a tabletop placement task")
            if len(self.goal_xy) != 2 or not np.isfinite(self.goal_xy).all():
                raise ValueError("Expected finite goal X and Y in metres")

    @property
    def arms(self) -> int:
        return 1 if self.task in ("pick", "pick_place") else 2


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
