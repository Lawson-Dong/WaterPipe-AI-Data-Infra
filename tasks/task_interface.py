"""Task definitions are immutable. Progress belongs to one episode."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import TYPE_CHECKING, Mapping

import numpy as np

from configs.dataset import LEGACY_GOAL_RADIUS_M, SCHEMA_VERSION
from .common import (CLEARANCE_M, FINAL_PLACEMENT_TOLERANCE_M, HALF_SIZE, MAX_ARM_SPEED,
                     OPEN_MARGIN_M, STAGE_TOLERANCE_M, TABLE_HEIGHT_TOLERANCE_M)
from .common.sampling import sample_tabletop

if TYPE_CHECKING:
    from robotics_model.common.spec import RobotSpec
    from simulation_backend.types import ObjectState, RobotState


@dataclass(frozen=True)
class TaskSpec:
    task_id: str
    description: str
    num_arms: int
    env_id: str
    prefix: str
    requires_release: bool
    aliases: tuple[str, ...] = ()
    handoff: str = "none"
    via_env: bool = True
    random_seed: bool = False
    min_transfer_m: float = 0.
    required_gripper: str = "parallel_two_finger"

    @property
    def goal_type(self) -> str:
        return "tabletop" if self.requires_release else "hold"

    @property
    def supports_goal_xy(self) -> bool:
        return self.requires_release

    def tolerance(self, schema: int) -> float:
        if self.requires_release and schema >= 3:
            return FINAL_PLACEMENT_TOLERANCE_M
        return LEGACY_GOAL_RADIUS_M if schema < 3 else STAGE_TOLERANCE_M

    def check_robot(self, robot: RobotSpec) -> None:
        if robot.gripper_type != self.required_gripper:
            raise ValueError(f"{self.task_id} requires {self.required_gripper}, "
                             f"but {robot.robot_id} has {robot.gripper_type}")


@dataclass(frozen=True)
class TaskFrame:
    """Physical evidence at one control tick, independent of the controller phase."""

    xyz: np.ndarray
    goal: np.ndarray
    held: tuple[bool, ...]
    speeds: tuple[float, ...]
    min_opening: float
    min_tcp_z: float
    supported: bool
    stationary: bool | None  # Not recorded before schema v3
    stage_tolerance_m: float = STAGE_TOLERANCE_M

    @property
    def height(self) -> float:
        return self.xyz[2] - HALF_SIZE

    @property
    def resting(self) -> bool:
        return self.supported and abs(self.height) < TABLE_HEIGHT_TOLERANCE_M

    @property
    def near(self) -> bool:
        # Intermediate gates retain the native precision of the original state.
        return np.linalg.norm(self.xyz - self.goal) <= self.stage_tolerance_m

    @property
    def error_m(self) -> float:
        return float(np.linalg.norm(self.xyz.astype(np.float64) - self.goal))


@dataclass(frozen=True)
class TaskAssessment:
    success: bool
    error_m: float
    reason: str = ""
    detail: str = ""


class BaseTask(ABC):
    spec: TaskSpec

    def __init__(self, robot: RobotSpec, schema: int = SCHEMA_VERSION):
        if schema not in (1, 2, 3):
            raise ValueError(f"Unknown task schema {schema}")
        self.spec.check_robot(robot)
        self.robot, self.schema = robot, schema
        self.tolerance_m = self.spec.tolerance(schema)
        self.stage_tolerance_m = LEGACY_GOAL_RADIUS_M if schema < 3 else STAGE_TOLERANCE_M
        self.reset()

    def reset(self) -> None:
        self.stage = 0
        self.shared_frames = 0
        self.success = self.failed = False
        self.goal: np.ndarray | None = None
        self.error_m: float | None = None

    @classmethod
    def sample(cls, seed: int) -> tuple[np.ndarray, np.ndarray]:
        return sample_tabletop(cls.spec, seed)

    def evaluate(self, arms: tuple[RobotState, ...], cube: ObjectState, *,
                 final: bool = False, native_success: bool | None = None) -> bool:
        """Consume the initial state or one new step, never a read of a cached state."""
        if len(arms) != self.spec.num_arms:
            raise ValueError(f"{self.spec.task_id} expects {self.spec.num_arms} arms, got {len(arms)}")
        k = self.robot.dof
        frame = TaskFrame(
            cube.pose[:3], cube.goal, tuple(a.grasped for a in arms),
            tuple(np.max(np.abs(a.qvel[:k])) for a in arms),
            min(np.min(a.qpos[k:]) for a in arms), min(a.tcp_pose[2] for a in arms),
            cube.on_table, cube.stationary, self.stage_tolerance_m,
        )
        return self.update(frame, final=final, native_success=native_success)

    def update(self, frame: TaskFrame, *, final: bool = False,
               native_success: bool | None = None) -> bool:
        if self.goal is None:
            self.goal = frame.goal.copy()
        self.error_m = frame.error_m
        self.success = bool(self._advance(frame))
        if self.schema == 1 and native_success is not None:
            self.success = bool(native_success)
        self.failed = final and not self.success
        return self.success

    @abstractmethod
    def _advance(self, frame: TaskFrame) -> bool:
        """Advance objective progress and return the current success flag."""

    def _holding(self, frame: TaskFrame) -> bool:
        return frame.near and frame.held[-1] and frame.speeds[-1] <= MAX_ARM_SPEED

    def _placed(self, frame: TaskFrame) -> bool:
        return self.stage == 4 and not self.placement_issues(frame)

    def placement_issues(self, frame: TaskFrame) -> list[str]:
        reasons = []
        if self.schema >= 3 and frame.error_m > self.tolerance_m:
            reasons.append(f"placement error > {self.tolerance_m * 1000:g} mm")
        if self.schema < 3 and not frame.near:
            reasons.append("outside historical goal radius")
        if self.stage != 4:
            reasons.append(f"incomplete transfer (stage {self.stage})")
        if not frame.resting:
            reasons.append("no table support")
        if frame.stationary is not None and not frame.stationary:
            reasons.append("object moving")
        if any(frame.held) or frame.min_opening <= self.robot.open_slide - OPEN_MARGIN_M:
            reasons.append("gripper not released")
        if frame.min_tcp_z <= HALF_SIZE + CLEARANCE_M:
            reasons.append("incomplete retreat")
        if max(frame.speeds) > MAX_ARM_SPEED:
            reasons.append("arm moving")
        return reasons

    def metrics(self) -> dict:
        return dict(stage=self.stage, success=self.success, failed=self.failed,
                    error_m=self.error_m, shared_frames=self.shared_frames)

    def check_history(self, states: Mapping[str, np.ndarray]) -> str:
        """Optional additional evidence across the whole trajectory."""
        return ""

    def validate_trajectory(self, states: Mapping[str, np.ndarray]) -> TaskAssessment:
        """Reconstruct progress in isolation without modifying this live episode."""
        from .common.validation import validate_trajectory

        check = type(self)(self.robot, self.schema)
        check.tolerance_m = self.tolerance_m
        return validate_trajectory(check, states)
