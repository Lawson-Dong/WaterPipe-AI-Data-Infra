"""Robot dimensions, joint order, bases and control semantics."""

from dataclasses import dataclass
from math import isfinite, pi

from configs.robots import CLOSED_TARGET_M, OPEN_SLIDE_M


@dataclass(frozen=True)
class RobotSpec:
    robot_id: str
    model: str
    arm_joints: tuple[str, ...]
    fingers: tuple[str, str]
    limits: tuple[tuple[float, float], ...]
    home: tuple[float, ...]
    single_base: float
    dual_base: float
    tcp_offset: float
    ik_damping: float
    delta_limit: float
    handoff_offset: float
    handoff_height: float
    open_slide: float = OPEN_SLIDE_M
    closed_target: float = CLOSED_TARGET_M
    gripper_type: str = "parallel_two_finger"

    def __post_init__(self):
        if (len(self.home) != self.state_dim or len(self.limits) != self.state_dim
                or any(not low <= q <= high for q, (low, high) in zip(self.home, self.limits))):
            raise ValueError(f"Invalid home joint positions for {self.robot_id}")
        if not all(isfinite(x) and x > 0 for x in (self.delta_limit, self.ik_damping, self.open_slide)):
            raise ValueError("Invalid joint, IK or finger settings")
        if not self.closed_target < self.open_slide:
            raise ValueError("Closed target must be below the open slide")

    @property
    def dof(self) -> int:
        return len(self.arm_joints)

    @property
    def joint_names(self) -> tuple[str, ...]:
        return self.arm_joints + self.fingers

    @property
    def action_dim(self) -> int:
        return self.dof + 1

    @property
    def state_dim(self) -> int:
        return len(self.joint_names)

    def observation_dim(self, arms: int) -> int:
        # qpos, qvel, TCP pose and object displacement per arm, then shared fields.
        return arms * (2 * self.state_dim + 7 + 3) + 7 + 3 + (4 if arms == 1 else 0)

    def base(self, index: int, dual: bool) -> tuple[tuple[float, float, float], float]:
        if not dual:
            return (-self.single_base, 0, 0), 0.
        side = 1 - 2 * index
        return (0, -side * self.dual_base, 0), side * pi / 2

    def slide_target(self, command: float) -> float:
        return (self.open_slide + self.closed_target) / 2 + command * (
            (self.open_slide - self.closed_target) / 2)
