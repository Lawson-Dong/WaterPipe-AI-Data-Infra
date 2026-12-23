"""Airborne handoff and legacy tabletop relay for two Panda arms."""

import gymnasium as gym
import numpy as np
from scipy.spatial.transform import Rotation

from control_algorithm.common.policy import PickPlacePolicy, PickPolicy, smooth_progress


class TwoRobotWrapper(gym.Wrapper):
    """Expose left then right joint actions and contact flags on the CPU."""

    def __init__(self, env):
        super().__init__(env)
        self.action_space = gym.spaces.utils.flatten_space(env.action_space)
        if tuple(env.action_space.keys()) != tuple(self.unwrapped.agent.agents_dict):
            raise ValueError("Unexpected multi-agent action order")

    def _contacts(self, info):
        if "arm_grasped" in info:
            return info
        task = self.unwrapped
        held = [bool(arm.is_grasping(task.cube)[0]) for arm in task.agent.agents]
        info["arm_grasped"] = np.array(held)
        info["is_grasped"] = any(held)
        return info

    def reset(self, **kwargs):
        obs, info = self.env.reset(**kwargs)
        return obs, self._contacts(info)

    def step(self, action):
        commands = gym.spaces.utils.unflatten(self.env.action_space, action)
        obs, reward, terminated, truncated, info = self.env.step(commands)
        return obs, reward, terminated, truncated, self._contacts(info)


class AirHandoffPolicy:
    """Grip opposite edges of the cube, with both wrists tilted inward."""

    def __init__(self, task, steps):
        self.task = task
        self.a = PickPolicy(task, steps, agent=task.left_agent)
        self.b = PickPolicy(task, steps, agent=task.right_agent)
        self.start, self.goal = self.a.start, self.a.goal
        self.time = 0.
        # Leave time for feedback pauses in shorter runs. Cap the wrist speed.
        duration = max(1, steps - 0.22 * max(0, 200 - steps))
        self.rate = min(2.55, 200 / duration)
        self.phase = "A: approach"
        # Align with the closest face of the randomly rotated square.
        quat = task.cube.pose.q[0].numpy()[[1, 2, 3, 0]]
        yaw = Rotation.from_quat(quat).as_euler("xyz", degrees=True)[2]
        self.yaw = (yaw + 45) % 90 - 45
        # Each finger pad grips one half, leaving clearance for the other arm.
        offset = 0.0106
        height = 0.145 if steps < 160 else 0.20
        self.grab = self.start + Rotation.from_euler("z", self.yaw, degrees=True).apply(
            [0, -offset, offset]
        )
        self.high = np.array([*self.grab[:2], height])
        self.pass_a = np.array([0., -offset * np.sqrt(2), height])
        self.pass_b = np.array([0., offset * np.sqrt(2), height])
        self.wait_b = np.array([0., 0.085, height])
        self.rest_a = np.array([0., -0.16, height])
        self.above = np.array([self.goal[0], self.goal[1] + offset, height])
        self.place = self.goal + [0., offset, offset]

    def __call__(self, step):
        task = self.task
        a, b = self.a, self.b
        stage = int(task.stage[0])
        pos_a = a.agent.tcp.pose.p[0].numpy()
        pos_b = b.agent.tcp.pose.p[0].numpy()
        cube = task.cube.pose.p[0].numpy()
        t = self.time + self.rate
        # Pause the motion clock at contact gates instead of opening on a timer.
        if self.time < 34 <= t and np.linalg.norm(pos_a - self.grab) > 0.004:
            t = 33
        elif self.time < 39 <= t and not task.held[0, 0]:
            t = 38
        elif self.time < 104 <= t and (
            stage != 1 or np.linalg.norm(pos_a - self.pass_a) > 0.004
            or np.linalg.norm(pos_b - self.pass_b) > 0.004
        ):
            t = 103
        elif self.time < 111 <= t and stage != 2:
            t = 110
        elif self.time < 117 <= t and stage != 3:
            t = 116
        elif self.time < 176 <= t and stage != 4:
            t = 175
        self.time = t

        def ramp(start, end):
            return smooth_progress((t - start) / (end - start))

        def move(start, end, source, target):
            return source + ramp(start, end) * (target - source)

        if t < 14:
            pa = move(0, 14, a.initial_tcp, self.high)
            self.phase = "A: approach"
        elif t < 39:
            pa = move(14, 32, self.high, self.grab)
            self.phase = "A: descend" if t < 34 else "A: grip"
        elif t < 60:
            pa = move(39, 60, self.grab, self.high)
            self.phase = "A: lift"
        elif t < 111:
            pa = move(60, 87, self.high, self.pass_a)
            self.phase = "A: present" if t < 104 else "A + B: handoff"
        else:
            pa = move(114, 138, self.pass_a, self.rest_a)
            self.phase = "A: release"

        if t < 84:
            pb = move(0, 40, b.initial_tcp, self.wait_b)
        elif t < 120:
            pb = move(84, 102, self.wait_b, self.pass_b)
        elif t < 153:
            pb = move(120, 152, self.pass_b, self.above)
            self.phase = "B: carry"
        elif t < 176:
            # Compensate for the actual grasp offset before touching the table.
            if stage == 3 and t >= 160:
                self.place = self.goal + (pos_b - cube) - [0., 0., 0.0005]
            pb = move(153, 172, self.above, self.place)
            self.phase = "B: lower"
        else:
            pb = move(180, 196, self.place, self.above)
            self.phase = "B: release" if t < 180 else "B: retreat"

        tilt_a = 45 * (ramp(44, 88) - ramp(124, 166))
        tilt_b = -45 * (ramp(16, 62) - ramp(117, 156))
        yaw = self.yaw * (ramp(0, 27) - ramp(40, 73))
        rot_a = Rotation.from_euler("zx", [yaw, tilt_a], degrees=True) * a.down
        rot_b = Rotation.from_euler("x", tilt_b, degrees=True) * b.down
        return np.concatenate((
            a.track(pa, -1 if 34 <= t < 111 else 1, rot_a),
            b.track(pb, -1 if 104 <= t < 176 else 1, rot_b),
        ))


class TwoRobotPolicy:
    """Left places the cube at the center. Right picks it up from its measured pose."""

    def __init__(self, task, steps):
        self.task = task
        self.start = task.cube.pose.p[0].numpy().copy()
        self.goal = task.goal_site.pose.p[0].numpy().copy()
        self.compact = steps < 140
        self.left_steps = max(1, int(steps * 0.49))
        self.clear_steps = max(1, int(steps * 0.06))
        self.right_start = self.left_steps + (0 if self.compact else self.clear_steps)
        self.right_steps = max(1, steps - self.right_start)
        self.wait_steps = max(1, int(steps * 0.15))
        self.phase = "Left: approach"
        center = np.array([self.start[0], 0., task.cube_half_size])
        self.left = PickPlacePolicy(task, self.left_steps, agent=task.left_agent, goal=center)
        self.right = PickPolicy(task, self.right_steps, agent=task.right_agent)
        self.wait_pose = np.array([self.start[0], .14, .10] if self.compact else [0., .23, .19])

    def __call__(self, step):
        if step < self.left_steps:
            left_action = self.left(step)
            self.phase = "Left: " + self.left.phase
        else:
            # Move away from the shared workspace before the right gripper descends.
            u = smooth_progress((step - self.left_steps + 1) / self.clear_steps)
            target = (1 - u) * self.left.above_goal + u * np.array([0., -.22, .185])
            left_action = self.left.track(target, 1)
            self.phase = "Clear center"

        if step < self.right_start:
            u = smooth_progress((step + 1) / self.wait_steps)
            right_action = self.right.track((1 - u) * self.right.initial_tcp + u * self.wait_pose, 1)
        else:
            if step == self.right_start:
                # Re-read the actual cube position after release; never teleport it.
                duration = 50 if self.compact else self.right_steps
                self.right = PickPolicy(self.task, duration, agent=self.task.right_agent)
                if self.compact:
                    self.right.grip_steps = 2
            right_action = self.right(step - self.right_start)
            self.phase = "Right: approach" if self.right.close_step is None else "Right: lift"
        return np.concatenate((left_action, right_action))
