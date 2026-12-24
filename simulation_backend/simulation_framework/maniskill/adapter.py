"""Adapt SAPIEN world frames, batched tensors and multi-agent actions on CPU."""

import os

import gymnasium as gym
import numpy as np

from simulation_backend.backend_interface import BaseSimulationBackend
from configs import backend as physics
from configs.camera import RGB_SIZE, SAPIEN_VIEWER_SIZE
from configs.paths import CACHE, MPL_CACHE, MS_ASSET_DIR
from simulation_backend.types import (
    CONTROL, HALF_SIZE, Config, ObjectState, RobotState, SimulationState, Transition,
)

os.environ.setdefault("MPLCONFIGDIR", str(MPL_CACHE))
os.environ.setdefault("MS_ASSET_DIR", str(MS_ASSET_DIR))

import mani_skill
import mani_skill.envs
import sapien
import torch
from mani_skill.utils.wrappers.gymnasium import CPUGymWrapper
from mani_skill.utils.structs.pose import Pose

from .scenes import air_handoff, pick_place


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


def _array(tensor) -> np.ndarray:
    return tensor[0].detach().cpu().numpy().copy()


def _robot(arm, held: bool, dof: int) -> RobotState:
    tcp = _array(arm.tcp.pose.raw_pose)
    # PhysX describes revolute axes as the X columns of joint world frames.
    frames = np.stack([j.global_pose.sp.to_transformation_matrix()
                       for j in arm.robot.get_active_joints()[:dof]])
    axes = frames[:, :3, 0]
    linear = np.cross(axes, tcp[:3] - frames[:, :3, 3])
    return RobotState(_array(arm.robot.get_qpos()), _array(arm.robot.get_qvel()),
                      tcp, held, np.column_stack((linear, axes)).T)


class ManiSkillBackend(BaseSimulationBackend):
    name = "maniskill"
    version = mani_skill.__version__
    raw_format = "ManiSkill BaseEnv.get_state"

    def __init__(self, config: Config):
        super().__init__(config)
        torch.set_num_threads(physics.MS_THREADS)
        self._open()

    def _open(self) -> None:
        config = self.config
        self.preview = None
        self.native = config.renderer == "sapien"
        if self.native:
            CACHE.mkdir(exist_ok=True, parents=True)
            sapien.render.set_imgui_ini_filename(str(CACHE / "imgui.ini"))
        task_id = config.task_spec.env_id
        if config.arms == 2 and config.task_spec.requires_release:
            task_id = air_handoff.AIR_ID if config.legacy else "PandaDualPlace-v1"
        elif not config.task_spec.requires_release:
            task_id = pick_place.PICK_ID if config.arms == 1 else air_handoff.TABLE_ID
        options = dict(robot_init_qpos_noise=physics.MS_QPOS_NOISE_RAD)
        if config.robot_id == "ur5":
            from .scenes.ur5 import SCENE_ID
            task_id = SCENE_ID
            options = dict(task_name=config.task, arm_count=config.arms)
        elif config.robot_id != "franka_panda":
            raise ValueError(f"No ManiSkill scene for {config.robot_id} / {config.task}")
        clock = config.clock or physics.MANISKILL_CLOCK
        scene = dict(gravity=list(physics.MS_GRAVITY_M_S2),
                     solver_position_iterations=physics.MS_POSITION_ITERATIONS,
                     solver_velocity_iterations=physics.MS_VELOCITY_ITERATIONS)
        env = gym.make(
            task_id, num_envs=1, **options,
            max_episode_steps=config.steps, obs_mode="state", control_mode=CONTROL,
            sim_config=dict(sim_freq=clock.simulation_hz, control_freq=clock.control_hz, scene_config=scene),
            sim_backend="cpu", render_backend="cpu" if self.native else "none",
            render_mode=("human" if config.viewer else "rgb_array") if self.native else None,
            human_render_camera_configs=dict(width=RGB_SIZE[0], height=RGB_SIZE[1], shader_pack="default"),
            viewer_camera_configs=dict(width=SAPIEN_VIEWER_SIZE[0], height=SAPIEN_VIEWER_SIZE[1]),
        )
        env = CPUGymWrapper(env, ignore_terminations=not (config.legacy and config.stop_on_success))
        self.env = TwoRobotWrapper(env) if config.schema < 3 and config.arms == 2 else env
        self.task = env.unwrapped
        self.simulation_frequency = self.task.sim_freq
        self.control_frequency = self.task.control_freq
        self.arms = getattr(self.task.agent, "agents", [self.task.agent])

    def _reset(self, seed: int) -> None:
        if self._state is not None:
            # PhysX can retain the previous step's contacts after a soft reset.
            # A fresh scene makes a batch episode reproducible in isolation.
            self._close()
            self._open()
        self.obs, self.info = self.env.reset(seed=seed)
        if self.config.schema >= 3:
            from .cpu import CPUScene
            if self.config.robot_id == "franka_panda":
                self._configure_panda()
            self.cpu = CPUScene(self.task, self.arms, self.spec)
        if self.config.goal_xy is not None:
            # Only the visual goal marker is repositioned.
            goal = self.task.goal_site.pose.p.new_tensor([[*self.config.goal_xy, HALF_SIZE]])
            self.task.goal_site.set_pose(Pose.create_from_pq(goal))

    def _configure_panda(self) -> None:
        # Use SDK defaults unchanged when they already match the configured pose.
        for i, arm in enumerate(self.arms):
            robot = arm.robot
            home = robot.get_qpos().new_tensor([self.spec.home])
            if not physics.MS_QPOS_NOISE_RAD and not torch.equal(robot.get_qpos(), home):
                arm.reset(home)
            xyz, yaw = self.spec.base(i, self.config.arms == 2)
            if not np.allclose(_array(robot.pose.p), xyz):
                robot.set_pose(sapien.Pose(xyz, [np.cos(yaw/2), 0, 0, np.sin(yaw/2)]))
            if self.spec.open_slide > float(robot.get_qlimits()[0, -1, 1]) + 1e-7:
                raise ValueError("Configured finger travel exceeds the native Panda joint limit")

    def _advance(self, action: np.ndarray) -> None:
        if self.config.schema >= 3:
            self.cpu.advance(action)
            return
        self.obs, self.reward, self.terminated, self.truncated, self.info = self.env.step(action)

    def _read(self):
        if self.config.schema >= 3:
            return self.cpu.read()
        task = self.task
        held = self.info.get("arm_grasped", [self.info["is_grasped"]])
        arms = tuple(_robot(arm, bool(grip), self.spec.dof) for arm, grip in zip(self.arms, held))
        force = task.scene.get_pairwise_contact_forces(task.cube, task.table_scene.table)
        cube = ObjectState(_array(task.cube.pose.raw_pose), _array(task.goal_site.pose.p),
                           bool(force[0, 2].abs() > physics.MS_TABLE_FORCE_N), bool(task.cube.is_static()[0]))
        return arms, cube, _array(task.get_state())

    def _snapshot(self) -> SimulationState:
        native = bool(self.info["success"]) if self.config.legacy else None
        return super()._snapshot(native_success=native)

    def _transition(self, state: SimulationState) -> Transition:
        if self.config.legacy:
            return Transition(state, float(self.reward), bool(self.terminated), bool(self.truncated))
        return super()._transition(state)

    def get_observation(self) -> np.ndarray:
        return self.obs.copy() if self.config.legacy else super().get_observation()

    def _image(self) -> np.ndarray:
        if self.native:
            return _array(self.task.render_rgb_array())
        if self.preview is None:
            from .preview import Preview
            self.preview = Preview(self.task, viewer=self.config.viewer, rgb=self.config.rgb)
        return self.preview.render()

    def render(self, phase: str = "") -> np.ndarray | None:
        if not self.native:
            return super().render(phase)
        if self.visible:
            self.visible = not self.task.render_human().closed
        return self.get_camera_data() if self.config.rgb else None

    def metadata(self) -> dict:
        return {**super().metadata(), "mani_skill_version": self.version,
                "robot_init_qpos_noise": getattr(self.task, "robot_init_qpos_noise", 0.0),
                "sapien_version": sapien.__version__, "sim_backend": self.task.backend.sim_backend,
                "robot": ",".join(arm.uid for arm in self.arms)}

    def _close(self) -> None:
        try:
            if self.preview:
                self.preview.close()
        finally:
            self.env.close()
