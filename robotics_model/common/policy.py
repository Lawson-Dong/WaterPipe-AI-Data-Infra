"""Cartesian motion primitives shared by the single-arm and dual-arm policies."""

import numpy as np
from scipy.spatial.transform import Rotation

from configs import robots as motion
from configs.robots import franka_panda as defaults
from simulation_backend import BaseSimulationBackend


def smooth_progress(t):
    t = min(1., max(0., t))
    return t * t * (3 - 2 * t)


def face_yaw(pose: np.ndarray) -> float:
    yaw = Rotation.from_quat(pose[[4, 5, 6, 3]]).as_euler("xyz")[2]
    return (yaw + np.pi/4) % (np.pi/2) - np.pi/4


def joint_action(jacobian: np.ndarray, error: np.ndarray, spec) -> np.ndarray:
    """Damped least squares in world coordinates, scaled to the model's action range."""
    system = jacobian @ jacobian.T + spec.ik_damping * np.eye(6)
    delta = jacobian.T @ np.linalg.solve(system, error)
    return delta / max(spec.delta_limit, np.abs(delta).max())


class PickPolicy:
    clearance = defaults.PICK_CLEARANCE_M
    align_fraction = defaults.ALIGN_FRACTION

    def __init__(self, task: BaseSimulationBackend, steps: int = motion.SHORT_PICK_STEPS, *, arm: int = 0, goal=None):
        self.task, self.arm, self.steps = task, arm, steps
        self.initial_tcp = self.tcp[:3].copy()
        cube = task.get_object_state()
        self.start = cube.pose[:3].copy()
        self.goal = cube.goal.copy() if goal is None else goal.copy()
        self.down = Rotation.from_quat(self.tcp[[4, 5, 6, 3]])
        self.yaw = face_yaw(cube.pose)
        self.close_step = None
        self.grip_steps = motion.GRIP_STEPS

    @property
    def tcp(self) -> np.ndarray:
        return self.task.get_robot_state(self.arm).tcp_pose

    def target_position(self, step, pos):
        # Spread the approach and descent over longer episodes.
        if self.steps > motion.SHORT_PICK_STEPS and step < self.steps * 0.4:
            phase = step / (self.steps * 0.2)
            hover = self.start + [0, 0, self.clearance]
            if phase < 1:
                return self.initial_tcp + smooth_progress(phase) * (hover - self.initial_tcp)
            return hover + smooth_progress(phase - 1) * (self.start - hover)

        if self.close_step is None and np.linalg.norm(pos - self.start) < motion.GRASP_DISTANCE_M:
            self.close_step = step
        if self.close_step is None:
            target = self.start.copy()
            if np.linalg.norm(pos[:2] - target[:2]) > motion.APPROACH_XY_M:
                target[2] += self.clearance
            return target
        lift_step = self.close_step + self.grip_steps
        if step < lift_step:
            return self.start
        if self.steps <= motion.SHORT_PICK_STEPS:
            return self.goal
        # Lift clear of the table even for a low goal, then allow time to settle.
        progress = smooth_progress((step - lift_step) / max(1, self.steps * 0.93 - lift_step))
        target = self.start + progress * (self.goal - self.start)
        target[2] += motion.PICK_ARC_M * 4 * progress * (1 - progress)
        return target

    def plan(self, step, pos):
        target = self.target_position(step, pos)
        return target, 1 if self.close_step is None else -1

    def __call__(self, step: int) -> np.ndarray:
        target, gripper = self.plan(step, self.tcp[:3])
        # Square faces are equivalent under quarter turns. Rotate before closing.
        yaw = self.yaw * smooth_progress((step+1) / max(1, self.steps*self.align_fraction))
        return self.track(target, gripper, Rotation.from_euler("z", yaw) * self.down)

    def track(self, target: np.ndarray, gripper: float, orientation=None) -> np.ndarray:
        """Convert a world-space target and finger command to one normalized action."""
        robot = self.task.get_robot_state(self.arm)
        pos = robot.tcp_pose[:3]
        jacobian = robot.jacobian
        rotation = Rotation.from_quat(robot.tcp_pose[[4, 5, 6, 3]])
        desired = self.down if orientation is None else orientation
        error = np.r_[target - pos, (desired * rotation.inv()).as_rotvec()]
        delta = joint_action(jacobian, error, self.task.spec)
        return np.r_[delta, gripper].astype(np.float32)
