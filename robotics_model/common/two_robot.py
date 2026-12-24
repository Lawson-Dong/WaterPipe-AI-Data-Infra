"""Airborne handoff and tabletop relay for two arms."""

import numpy as np
from scipy.spatial.transform import Rotation

from .policy import PickPolicy, smooth_progress
from .pick_place import PickPlacePolicy, landing_target
from simulation_backend import BaseSimulationBackend
from configs import robots as motion
from configs.robots import franka_panda as defaults
from configs.object import HALF_SIZE


class AirHandoffPolicy:
    """Grip opposite edges of the cube, with both wrists tilted inward."""

    wait_y = defaults.WAIT_Y_M
    clear_y = defaults.CLEAR_Y_M

    def __init__(self, task: BaseSimulationBackend, steps: int):
        self.task = task
        self.a = PickPolicy(task, steps, arm=0)
        self.b = PickPolicy(task, steps, arm=1)
        self.start, self.goal = self.a.start, self.a.goal
        self.time = 0.
        # Leave time for feedback pauses in shorter runs. Cap the wrist speed.
        reference = motion.HANDOFF_REFERENCE_TICKS
        duration = max(1, steps - 0.22 * max(0, reference - steps))
        self.rate = min(motion.HANDOFF_MAX_RATE, reference / duration)
        self.phase = "A: approach"
        # Align with the closest face of the randomly rotated square.
        self.yaw = np.rad2deg(self.a.yaw)
        # Each finger pad grips one half, leaving clearance for the other arm.
        offset = task.spec.handoff_offset
        height = motion.SHORT_HANDOFF_HEIGHT_M if steps < motion.SHORT_HANDOFF_STEPS else task.spec.handoff_height
        self.grab = self.start + Rotation.from_euler("z", self.yaw, degrees=True).apply(
            [0, -offset, offset]
        )
        self.high = np.array([*self.grab[:2], height])
        self.pass_a = np.array([0., -offset * np.sqrt(2), height])
        self.pass_b = np.array([0., offset * np.sqrt(2), height])
        self.wait_b = np.array([0., self.wait_y, height])
        self.rest_a = np.array([0., -self.clear_y, height])
        self.above = np.array([self.goal[0], self.goal[1] + offset, height])
        self.place = self.goal + [0., offset, offset]

    def landing(self, t: float, offset: np.ndarray) -> tuple[np.ndarray, float]:
        approach = smooth_progress((t - 153) / 14)
        finish = smooth_progress((t - 169) / 6)
        grip = -1 + smooth_progress((t - 163) / 6)
        return landing_target(self.above, self.goal, offset, approach, finish), grip

    def opening(self, t: float) -> float:
        return .16 + .84 * smooth_progress((t - 176) / 3)

    def __call__(self, step: int) -> np.ndarray:
        task = self.task
        a, b = self.a, self.b
        stage = task.get_state().stage
        pos_a = a.tcp[:3]
        pos_b = b.tcp[:3]
        cube = task.get_object_state().pose[:3]
        t = self.time + self.rate
        # Pause the motion clock at contact gates instead of opening on a timer.
        if self.time < 34 <= t and np.linalg.norm(pos_a - self.grab) > motion.HANDOFF_DISTANCE_M:
            t = 33
        elif self.time < 39 <= t and not task.get_robot_state(0).grasped:
            t = 38
        elif self.time < 104 <= t and (
            stage != 1 or np.linalg.norm(pos_a - self.pass_a) > motion.HANDOFF_DISTANCE_M
            or np.linalg.norm(pos_b - self.pass_b) > motion.HANDOFF_DISTANCE_M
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

        grip_b = -1 if 104 <= t < 176 else 1
        if t < 84:
            pb = move(0, 40, b.initial_tcp, self.wait_b)
        elif t < 120:
            pb = move(84, 102, self.wait_b, self.pass_b)
        elif t < 153:
            pb = move(120, 152, self.pass_b, self.above)
            self.phase = "B: carry"
        elif t < 176:
            # Compensate for the actual grasp offset before touching the table.
            pb, grip_b = self.landing(t, pos_b - cube)
            if stage == 4:
                pb = pos_b.copy()
            self.place = pb
            self.phase = "B: lower"
        else:
            grip_b = self.opening(t)
            pb = move(180, 196, self.place, self.above)
            self.phase = "B: release" if t < 180 else "B: retreat"

        tilt_a = 45 * (ramp(44, 88) - ramp(124, 166))
        tilt_b = -45 * (ramp(16, 62) - ramp(117, 156))
        yaw = self.yaw * (ramp(0, 27) - ramp(40, 73))
        rot_a = Rotation.from_euler("zx", [yaw, tilt_a], degrees=True) * a.down
        rot_b = Rotation.from_euler("x", tilt_b, degrees=True) * b.down
        return np.concatenate((
            a.track(pa, -1 if 34 <= t < 111 else 1, rot_a),
            b.track(pb, grip_b, rot_b),
        ))


class TwoRobotPolicy:
    """Left places the cube at the center. Right picks it up from its measured pose."""

    pick = PickPolicy
    place = PickPlacePolicy
    parking_y = defaults.PARKING_Y_M

    def __init__(self, task: BaseSimulationBackend, steps: int):
        self.task = task
        self.start = task.get_object_state().pose[:3].copy()
        self.goal = task.get_object_state().goal.copy()
        self.compact = steps < motion.RELAY_COMPACT_STEPS
        self.left_steps = max(1, int(steps * 0.49))
        self.clear_steps = max(1, int(steps * 0.06))
        self.right_start = self.left_steps + (0 if self.compact else self.clear_steps)
        self.right_steps = max(1, steps - self.right_start)
        self.wait_steps = max(1, int(steps * 0.15))
        self.phase = "Left: approach"
        center = np.array([self.start[0], 0., HALF_SIZE])
        self.left = self.place(task, self.left_steps, arm=0, goal=center)
        self.right = self.pick(task, self.right_steps, arm=1)
        self.wait_pose = np.array([self.start[0], .14, .10] if self.compact else
                                  [0., self.parking_y, motion.RELAY_WAIT_HEIGHT_M])

    def __call__(self, step: int) -> np.ndarray:
        if step < self.left_steps:
            left_action = self.left(step)
            self.phase = "Left: " + self.left.phase
        else:
            # Move away from the shared workspace before the right gripper descends.
            u = smooth_progress((step - self.left_steps + 1) / self.clear_steps)
            target = (1 - u) * self.left.above_goal + u * np.array([0., -self.parking_y, motion.RELAY_RETREAT_HEIGHT_M])
            left_action = self.left.track(target, 1)
            self.phase = "Clear center"

        if step < self.right_start:
            u = smooth_progress((step + 1) / self.wait_steps)
            right_action = self.right.track((1 - u) * self.right.initial_tcp + u * self.wait_pose, 1)
        else:
            if step == self.right_start:
                # Re-read the actual cube position after release; never teleport it.
                duration = motion.SHORT_PICK_STEPS if self.compact else self.right_steps
                controller = self.place if self.task.config.task_spec.requires_release else self.pick
                self.right = controller(self.task, duration, arm=1)
                if self.compact:
                    self.right.grip_steps = 2
            right_action = self.right(step - self.right_start)
            label = "approach" if self.right.close_step is None else "lift"
            self.phase = "Right: " + getattr(self.right, "phase", label)
        return np.concatenate((left_action, right_action))
