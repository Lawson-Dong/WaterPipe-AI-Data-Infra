"""Immutable per-run choices. Registry lookups are delayed until construction."""

from __future__ import annotations

from dataclasses import dataclass, field
from math import isfinite
from numbers import Real
from typing import TYPE_CHECKING

from .acceptance import FINAL_PLACEMENT_TOLERANCE_M, validate_tolerance
from .backend import Clock
from .dataset import LEGACY_ROBOT, SCHEMA_VERSION
from .sensors import DEFAULT_RGB

if TYPE_CHECKING:
    from tasks import TaskSpec

DEFAULT_BACKEND = "maniskill"
DEFAULT_ROBOT = "franka_panda"
DEFAULT_TASK = "pick_place"
DEFAULT_HANDOFF = "air"
DEFAULT_STEPS = 200
DEFAULT_EPISODES = 1
DEFAULT_VIEWER = False
DEFAULT_STOP_ON_SUCCESS = False
DEFAULT_RENDERER = "opengl"
DEFAULT_LOG_EVERY = 20
DEFAULT_SEED = 0
RANDOMIZE_AIR_SEED = True
RANDOM_SEED_LIMIT = 2**31  # Exclusive. Air handoff randomizes unless --seed is supplied.


@dataclass(frozen=True)
class Config:
    task: str = DEFAULT_TASK
    steps: int = DEFAULT_STEPS
    stop_on_success: bool = DEFAULT_STOP_ON_SUCCESS
    viewer: bool = DEFAULT_VIEWER
    rgb: bool = DEFAULT_RGB
    renderer: str = DEFAULT_RENDERER
    legacy: bool = False
    goal_xy: tuple[float, float] | None = None
    robot_id: str = DEFAULT_ROBOT
    schema: int = SCHEMA_VERSION

    # Keyword-only overrides preserve the original positional API during replay.
    clock: Clock | None = field(default=None, kw_only=True)
    placement_tolerance_m: float = field(default=FINAL_PLACEMENT_TOLERANCE_M, kw_only=True)

    def __post_init__(self):
        from robotics_model.common.registry import ROBOTS
        from tasks import get_task_spec

        if self.robot_id not in ROBOTS:
            raise ValueError(f"Unknown robot {self.robot_id!r}. Choose from {tuple(ROBOTS)}")
        if type(self.schema) is not int or self.schema not in (1, 2, 3):
            raise ValueError(f"Unknown schema {self.schema}")
        if self.renderer not in ("opengl", "sapien"):
            raise ValueError(f"Unknown renderer {self.renderer!r}")
        if (self.schema < 3 or self.legacy) and self.robot_id != LEGACY_ROBOT:
            raise ValueError("Historical data requires the original robot")
        spec = get_task_spec(self.task)
        object.__setattr__(self, "task", spec.task_id)
        spec.check_robot(ROBOTS[self.robot_id])
        if type(self.steps) is not int or self.steps < 1:
            raise ValueError("Invalid horizon")
        if any(type(flag) is not bool for flag in (self.stop_on_success, self.viewer, self.rgb, self.legacy)):
            raise ValueError("Runtime switches must be booleans")
        if self.clock is not None and not isinstance(self.clock, Clock):
            raise ValueError("Expected a Clock")
        validate_tolerance(self.placement_tolerance_m)
        if self.goal_xy is not None:
            if not spec.supports_goal_xy or self.legacy:
                raise ValueError("Explicit XY requires a tabletop placement task")
            if len(self.goal_xy) != 2 or not all(
                    isinstance(x, Real) and not isinstance(x, bool) and isfinite(x) for x in self.goal_xy):
                raise ValueError("Expected finite goal X and Y in metres")
            object.__setattr__(self, "goal_xy", tuple(map(float, self.goal_xy)))

    @property
    def task_spec(self) -> TaskSpec:
        from tasks import get_task_spec

        return get_task_spec(self.task)

    @property
    def arms(self) -> int:
        return self.task_spec.num_arms
