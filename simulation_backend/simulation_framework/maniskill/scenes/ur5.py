"""ManiSkill CPU agent and procedural one- or two-arm classic UR5 scene."""

import numpy as np
import sapien
import torch
from mani_skill.agents.base_agent import BaseAgent
from mani_skill.agents.controllers import PDJointPosControllerConfig, PDJointPosMimicControllerConfig
from mani_skill.agents.registration import register_agent
from mani_skill.envs.sapien_env import BaseEnv
from mani_skill.utils.registration import register_env
from mani_skill.utils.structs.pose import Pose
from mani_skill.utils.structs.types import SimConfig

from configs.backend import CONTROL, MANISKILL_CLOCK, MS_UR5_SCENE_STEPS
from configs.object import HALF_SIZE
from configs.paths import MODEL_CACHE
from configs.robots import FINGER_FORCE_N, ur5 as cfg
from configs.task import STAGE_TOLERANCE_M
from robotics_model.ur5.assets.geometry import FINGERS
from robotics_model.ur5.assets.urdf import urdf_path
from robotics_model.ur5.robot_config import SPEC, TORQUE
from .tabletop import build_objects
from tasks import sample_scene

SCENE_ID = "WaterPipeUR5-v1"


@register_agent()
class UR5Agent(BaseAgent):
    uid = "waterpipe_ur5"
    urdf_path = urdf_path(MODEL_CACHE)
    disable_self_collisions = True
    urdf_config = dict(
        _materials=dict(rubber=dict(static_friction=cfg.MS_PAD_FRICTION,
                                    dynamic_friction=cfg.MS_PAD_FRICTION, restitution=0.)),
        link={name: dict(material="rubber", patch_radius=cfg.MS_PATCH_RADIUS_M,
                         min_patch_radius=cfg.MS_PATCH_RADIUS_M)
              for name in FINGERS},
    )

    @property
    def _controller_configs(self):
        arm = PDJointPosControllerConfig(
            list(SPEC.arm_joints), lower=-SPEC.delta_limit, upper=SPEC.delta_limit,
            stiffness=cfg.MS_ARM_KP, damping=cfg.MS_ARM_KV, force_limit=list(TORQUE), use_delta=True,
        )
        fingers = PDJointPosMimicControllerConfig(
            list(SPEC.fingers), lower=SPEC.closed_target, upper=SPEC.open_slide,
            stiffness=cfg.MS_FINGER_KP, damping=cfg.MS_FINGER_KV, force_limit=float(FINGER_FORCE_N),
            mimic={SPEC.fingers[1]: {"joint": SPEC.fingers[0]}},
        )
        return {CONTROL: dict(arm=arm, gripper=fingers)}

    def _after_init(self):
        links = {link.name: link for link in self.robot.get_links()}
        self.tcp = links["tcp"]
        self.finger1_link, self.finger2_link = [links[name] for name in FINGERS]


@register_env(SCENE_ID, max_episode_steps=MS_UR5_SCENE_STEPS)
class UR5Tabletop(BaseEnv):
    cube_half_size = HALF_SIZE
    goal_thresh = STAGE_TOLERANCE_M

    def __init__(self, *args, task_name, arm_count, **kwargs):
        self.task_name = task_name
        self.arm_count = arm_count
        uids = UR5Agent.uid if arm_count == 1 else (UR5Agent.uid,) * 2
        super().__init__(*args, robot_uids=uids, reward_mode="none", **kwargs)

    @property
    def _default_sim_config(self):
        return SimConfig(sim_freq=MANISKILL_CLOCK.simulation_hz, control_freq=MANISKILL_CLOCK.control_hz)

    def _load_agent(self, options):
        self.bases = []
        for i in range(self.arm_count):
            xyz, yaw = SPEC.base(i, self.arm_count == 2)
            self.bases.append(sapien.Pose(xyz, [np.cos(yaw/2), 0, 0, np.sin(yaw/2)]))
        super()._load_agent(options, self.bases)

    def _load_scene(self, options):
        builder = self.scene.create_actor_builder()
        builder.add_box_collision(half_size=[1.2, 1.21, .025])
        builder.add_box_visual(half_size=[1.2, 1.21, .025], material=[.5, .6, .7])
        builder.initial_pose = sapien.Pose([-.12, 0, -.025])
        self.table = builder.build_kinematic(name="table")
        build_objects(self)

    def _initialize_episode(self, env_idx, options):
        agents = getattr(self.agent, "agents", [self.agent])
        for arm, pose in zip(agents, self.bases):
            arm.reset(torch.tensor([SPEC.home], dtype=torch.float32))
            arm.robot.set_pose(pose)
        # Reset only. No actor pose is written while the policy runs.
        initial, goal = sample_scene(self.task_name, int(self._episode_seed[0]))
        self.cube.set_pose(Pose.create_from_pq(initial[:3], initial[3:]))
        self.goal_site.set_pose(Pose.create_from_pq(goal))
