"""Panda motion primitives shared by the single-arm and dual-arm policies."""

import numpy as np
from scipy.spatial.transform import Rotation


def smooth_progress(t):
    t = np.clip(t, 0.0, 1.0)
    return t * t * (3 - 2 * t)


class PickPolicy:
    def __init__(self, task, steps=50, *, agent=None, goal=None):
        self.agent = task.agent if agent is None else agent
        self.steps = steps
        self.initial_tcp = self.agent.tcp.pose.p[0].numpy().copy()
        self.joints = self.agent.robot.get_active_joints()[:7]
        self.start = task.cube.pose.p[0].numpy().copy()
        self.goal = task.goal_site.pose.p[0].numpy().copy() if goal is None else goal.copy()
        self.down = Rotation.from_matrix(self.agent.tcp.pose.sp.to_transformation_matrix()[:3, :3])
        self.close_step = None
        self.grip_steps = 5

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

    def __call__(self, step):
        target, gripper = self.plan(step, self.agent.tcp.pose.p[0].numpy())
        return self.track(target, gripper)

    def track(self, target, gripper, orientation=None):
        """Convert a world-space target and finger command to one Panda action."""
        tcp = self.agent.tcp.pose.sp.to_transformation_matrix()
        pos = tcp[:3, 3]

        # A revolute joint rotates about the local x-axis in PhysX.
        frames = np.stack([joint.global_pose.sp.to_transformation_matrix() for joint in self.joints])
        axes = frames[:, :3, 0]
        linear = np.cross(axes, pos - frames[:, :3, 3])
        jacobian = np.column_stack((linear, axes)).T
        rotation = Rotation.from_matrix(tcp[:3, :3])
        desired = self.down if orientation is None else orientation
        error = np.r_[target - pos, (desired * rotation.inv()).as_rotvec()]
        # Damped least squares limits the update near singular configurations.
        delta = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 0.001 * np.eye(6), error)
        delta /= max(0.1, np.abs(delta).max())
        return np.r_[delta, gripper].astype(np.float32)


class PickPlacePolicy(PickPolicy):
    """Follow a smooth path, releasing only once the cube reaches the table."""

    def __init__(self, task, steps=200, *, agent=None, goal=None):
        super().__init__(task, steps, agent=agent, goal=goal)
        self.cube = task.cube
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
            offset = self.cube.pose.p[0].numpy() - self.goal
            if t < 0.80 or offset[2] > 0.003 or np.linalg.norm(offset[:2]) > 0.02:
                return self.above_goal + u * (self.goal - self.above_goal), -1
            self.release_step = step

        if step - self.release_step < 3 or t < 0.85:
            self.phase = "Release"
            return self.goal, 1
        self.phase = "Retreat"
        u = smooth_progress((t - 0.85) / 0.12)
        return self.goal + u * (self.above_goal - self.goal), 1
