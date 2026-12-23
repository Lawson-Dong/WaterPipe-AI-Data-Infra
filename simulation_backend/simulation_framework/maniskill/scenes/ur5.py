"""ManiSkill CPU agent and procedural one- or two-arm classic UR5 scene."""

import numpy as np
import sapien
import torch
from mani_skill.agents.base_agent import BaseAgent
from mani_skill.agents.controllers import PDJointPosControllerConfig, PDJointPosMimicControllerConfig
from mani_skill.agents.registration import register_agent
from mani_skill.envs.sapien_env import BaseEnv
from mani_skill.utils.building import actors
from mani_skill.utils.registration import register_env
from mani_skill.utils.structs.pose import Pose
from mani_skill.utils.structs.types import SimConfig

from robotics_model.ur5.assets.geometry import FINGERS
from robotics_model.ur5.assets.urdf import urdf_path
from robotics_model.ur5.robot_config import SPEC, TORQUE
from simulation_backend.paths import CACHE
from simulation_backend.sampling import sample_scene
from simulation_backend.types import HALF_SIZE, GOAL_MARKER_RADIUS

SCENE_ID = "WaterPipeUR5-v1"


@register_agent()
class UR5Agent(BaseAgent):
    uid = "waterpipe_ur5"
    urdf_path = urdf_path(CACHE / "models")
    disable_self_collisions = True
    urdf_config = dict(
        _materials=dict(rubber=dict(static_friction=2., dynamic_friction=2., restitution=0.)),
        link={name: dict(material="rubber", patch_radius=.1, min_patch_radius=.1)
              for name in FINGERS},
    )

    @property
    def _controller_configs(self):
        arm = PDJointPosControllerConfig(
            list(SPEC.arm_joints), lower=-SPEC.delta_limit, upper=SPEC.delta_limit,
            stiffness=1300., damping=100., force_limit=list(TORQUE), use_delta=True,
        )
        fingers = PDJointPosMimicControllerConfig(
            list(SPEC.fingers), lower=SPEC.closed_target, upper=SPEC.open_slide,
            stiffness=1000., damping=100., force_limit=30.,
            mimic={SPEC.fingers[1]: {"joint": SPEC.fingers[0]}},
        )
        return dict(pd_joint_delta_pos=dict(arm=arm, gripper=fingers))

    def _after_init(self):
        links = {link.name: link for link in self.robot.get_links()}
        self.tcp = links["tcp"]
        self.finger1_link, self.finger2_link = [links[name] for name in FINGERS]


@register_env(SCENE_ID, max_episode_steps=500)
class UR5Tabletop(BaseEnv):
    cube_half_size = HALF_SIZE
    goal_thresh = GOAL_MARKER_RADIUS

    def __init__(self, *args, task_name, arm_count, **kwargs):
        self.task_name = task_name
        self.arm_count = arm_count
        uids = UR5Agent.uid if arm_count == 1 else (UR5Agent.uid,) * 2
        super().__init__(*args, robot_uids=uids, reward_mode="none", **kwargs)

    @property
    def _default_sim_config(self):
        return SimConfig(sim_freq=100, control_freq=20)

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
        self.cube = actors.build_cube(self.scene, half_size=HALF_SIZE, color=[1, 0, 0, 1],
                                      name="cube", initial_pose=sapien.Pose([0, 0, HALF_SIZE]))
        self.goal_site = actors.build_sphere(
            self.scene, radius=self.goal_thresh, color=[0, 1, 0, 1], name="goal_site",
            body_type="kinematic", add_collision=False, initial_pose=sapien.Pose())
        self._hidden_objects.append(self.goal_site)

    def _initialize_episode(self, env_idx, options):
        agents = getattr(self.agent, "agents", [self.agent])
        for arm, pose in zip(agents, self.bases):
            arm.reset(torch.tensor([SPEC.home], dtype=torch.float32))
            arm.robot.set_pose(pose)
        # Reset only. No actor pose is written while the policy runs.
        initial, goal = sample_scene(self.task_name, int(self._episode_seed[0]))
        self.cube.set_pose(Pose.create_from_pq(initial[:3], initial[3:]))
        self.goal_site.set_pose(Pose.create_from_pq(goal))
